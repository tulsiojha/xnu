/*
 * MSM8916 liveness probe and one-shot task sampler.
 *
 * Why this exists: after "Early boot complete. Continuing system boot." the
 * console goes quiet and stays quiet. Three different things produce that
 * symptom and they are indistinguishable from the log alone:
 *
 *   - the boot is working through hundreds of files and just not printing
 *   - it is blocked on something that will never arrive
 *   - the CPU is wedged
 *
 * The vtimer tick cannot tell them apart: arm64 XNU is tickless when idle, so
 * B42 logged 10 ticks across a 300 s boot. A kernel thread sleeping on its own
 * timer is the only reliable heartbeat, which is what this is.
 *
 *   OP2 PROBE: t=<s> reads=<n> (+<delta>)   every op2_probe seconds (def 5)
 *   OP2 TASKDUMP: ...                        once, op2_dump_at seconds in
 *
 * A frozen read counter with the probe still printing means blocked, not
 * wedged. The task dump then shows what every user thread is waiting on:
 * wait_event, waitq and reason. Threads sharing a waitq are waiting for the
 * same object, which is the signature of a deadlock.
 *
 * Neither print counts as forward progress (op2_progress_suppress), or the
 * op2_deadline silence detector could never fire. op2_maxboot bounds the run.
 */

#include <mach/mach_types.h>
#include <kern/processor.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <mach/arm/thread_status.h>
#include <pexpert/pexpert.h>
#include <arm/pmap.h>
#include <vm/vm_map.h>

extern void IOSleep(unsigned int);
extern void proc_name_kdp(task_t t, char *buf, int size);
extern int proc_pid_kdp(task_t t);

extern uint64_t op2_emmc_blocks_read(void);
extern volatile int op2_progress_suppress;
extern int op2_bsd_root_mounted;

void op2_probe_start(void);

#define OP2_DUMP_MAX_TASKS   64
#define OP2_DUMP_MAX_THREADS 4

/*
 * Resident-only read of a userland mach_msg_header_t. Returns FALSE when the
 * address is unmapped, crosses a page boundary, or the size field is implausible.
 *
 * Layout is the userspace one (LP64): bits, size, remote, local, voucher, id.
 * The kernel's mach_msg_header_t uses pointers and different offsets, which is
 * why this is spelled out rather than reusing it.
 */
static boolean_t
op2_read_msg_hdr(vm_map_t map, uint64_t uaddr, uint32_t *bits,
    uint32_t *size, int32_t *id)
{
	vm_offset_t pa;
	struct uhdr {
		uint32_t bits;
		uint32_t size;
		uint32_t remote;
		uint32_t local;
		uint32_t voucher;
		int32_t id;
	} *h;

	if (map == VM_MAP_NULL || uaddr == 0 ||
	    ((uaddr & 0xFFF) + 24 > 0x1000)) {
		return FALSE;
	}
	pa = pmap_extract(map->pmap, (vm_map_offset_t)uaddr);
	if (pa == 0) {
		return FALSE;
	}
	h = (struct uhdr *)phystokv(pa);
	if (h->size < 24 || h->size > 8192) {
		return FALSE;
	}
	*bits = h->bits;
	*size = h->size;
	*id = h->id;
	return TRUE;
}

static void
op2_dump_one_task(task_t task)
{
	char comm[32];
	thread_t grabbed[OP2_DUMP_MAX_THREADS];
	uint64_t ids[OP2_DUMP_MAX_THREADS];
	uint64_t evs[OP2_DUMP_MAX_THREADS];
	uint64_t wqs[OP2_DUMP_MAX_THREADS];
	ast_t whys[OP2_DUMP_MAX_THREADS];
	int n = 0;
	int total;
	thread_t th;
	int pid;

	proc_name_kdp(task, comm, sizeof(comm));
	pid = proc_pid_kdp(task);

	/*
	 * kernel_task has no user thread state; asking for it faults inside
	 * machine_thread_get_state (B44: NULL data abort at +0x1cc). Its
	 * threads are not what this dump is for.
	 */
	if (pid == 0) {
		return;
	}

	task_lock(task);
	total = task->thread_count;
	queue_iterate(&task->threads, th, thread_t, task_threads) {
		if (n >= OP2_DUMP_MAX_THREADS) {
			break;
		}
		thread_reference(th);
		grabbed[n] = th;
		ids[n] = th->thread_id;
		evs[n] = (uint64_t)th->wait_event;
		wqs[n] = (uint64_t)(uintptr_t)th->waitq;
		whys[n] = th->reason;
		n++;
	}
	task_unlock(task);

	if (n == 0) {
		kprintf("OP2 TASK: pid=%d %s n=%d (no threads)\n", pid, comm, total);
		return;
	}

	/*
	 * wait_event / waitq / reason, not the saved PC.
	 *
	 * machine_thread_get_state() faults on a thread whose task is being
	 * torn down (B44: NULL data abort at machine_thread_get_state+0x1cc),
	 * and for a deadlock the interesting question is not where a thread
	 * is but what it is waiting on. Threads blocked on the same waitq are
	 * waiting for the same object, which is the signature worth reading.
	 */
	for (int i = 0; i < n; i++) {
		arm_thread_state64_t st;
		mach_msg_type_number_t cnt = ARM_THREAD_STATE64_COUNT;
		uint64_t pc = 0, x0 = 0;
		long long x16 = 0;

		if (machine_thread_get_state(grabbed[i], ARM_THREAD_STATE64,
		    (thread_state_t)&st, &cnt) == KERN_SUCCESS &&
		    !(st.pc == 0 && st.sp == 0 && st.lr == 0)) {
			pc = st.pc;
			x0 = st.x[0];
			x16 = (long long)st.x[16];
		}

		char msgbuf[48];
		msgbuf[0] = '\0';
		if (x16 == -31) {       /* mach_msg_trap: x0 is the message */
			uint32_t mb = 0, ms = 0;
			int32_t mid = 0;

			if (op2_read_msg_hdr(task->map, x0, &mb, &ms, &mid)) {
				snprintf(msgbuf, sizeof(msgbuf),
				    " msg{id=%d sz=%u b=0x%x}", mid, ms, mb);
			}
		}

		kprintf("OP2 TASK: pid=%d %s n=%d T%d pc=0x%llx x16=%lld x0=0x%llx ev=0x%llx wq=0x%llx why=%d%s\n",
		    pid, comm, total, i,
		    (unsigned long long)pc, x16,
		    (unsigned long long)x0,
		    (unsigned long long)evs[i],
		    (unsigned long long)wqs[i],
		    (int)whys[i], msgbuf);
		thread_deallocate(grabbed[i]);
	}
}

/*
 * One pass over every task. References are taken under tasks_threads_lock and
 * the inspection happens outside it -- proc_name_kdp() takes its own locks.
 */
static void
op2_dump_tasks(void)
{
	task_t t;
	task_t refs[OP2_DUMP_MAX_TASKS];
	int nrefs = 0;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (nrefs >= OP2_DUMP_MAX_TASKS) {
			break;
		}
		if (!t->active || t->bsd_info == NULL || task_is_a_corpse(t)) {
			continue;
		}
		task_reference(t);
		refs[nrefs++] = t;
	}
	lck_mtx_unlock(&tasks_threads_lock);

	op2_progress_suppress++;
	kprintf("OP2 TASKDUMP: begin, %d task(s)\n", nrefs);
	for (int i = 0; i < nrefs; i++) {
		op2_dump_one_task(refs[i]);
		task_deallocate(refs[i]);
	}
	kprintf("OP2 TASKDUMP: end\n");
	op2_progress_suppress--;
}

static void
op2_probe_thread(void *param __unused, wait_result_t wr __unused)
{
	uint32_t interval = 5;
	uint32_t dump_at = 25;
	uint64_t last_reads = 0;
	int32_t elapsed = 0;
	boolean_t dumped = FALSE;

	PE_parse_boot_argn("op2_probe", &interval, sizeof(interval));
	PE_parse_boot_argn("op2_dump_at", &dump_at, sizeof(dump_at));
	if (interval == 0) {
		return;                 /* op2_probe=0 disables the probe */
	}

	for (;;) {
		uint64_t reads;

		IOSleep(interval * 1000);
		elapsed += (int32_t)interval;
		reads = op2_emmc_blocks_read();

		op2_progress_suppress++;
		kprintf("OP2 PROBE: t=%ds reads=%llu (+%llu)\n", elapsed,
		    (unsigned long long)reads,
		    (unsigned long long)(reads - last_reads));
		op2_progress_suppress--;
		last_reads = reads;

		if (!dumped && dump_at > 0 && elapsed >= (int32_t)dump_at) {
			dumped = TRUE;
			op2_dump_tasks();
		}
	}
}

void
op2_probe_start(void)
{
	thread_t th;

	if (kernel_thread_start(op2_probe_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
