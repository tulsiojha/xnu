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
#include <kern/ledger.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <mach/arm/thread_status.h>
#include <pexpert/pexpert.h>
#include <arm/pmap.h>
#include <vm/vm_map.h>
#include <ipc/ipc_entry.h>
#include <ipc/ipc_kmsg.h>
#include <ipc/ipc_port.h>
#include <ipc/ipc_space.h>

extern void IOSleep(unsigned int);
extern void proc_name_kdp(task_t t, char *buf, int size);
extern int proc_pid_kdp(task_t t);

extern uint64_t op2_emmc_blocks_read(void);
extern volatile int op2_progress_suppress;
extern int op2_bsd_root_mounted;

void op2_probe_start(void);

#define OP2_DUMP_MAX_TASKS   64
#define OP2_DUMP_MAX_THREADS 8

/*
 * Is this a kernel virtual address we may dereference?
 *
 * This exists because the first version of op2_dump_port_owner() used
 * 0xffffffe000000000 .. 0xfffffff000000000 as its "kernel heap" window and
 * therefore rejected its own correct answer. Kernel VAs on this build start at
 * 0xfffffff0_00000000 (VirtBase is 0xFFFFFFF007000000, the port heap lands
 * around 0xfffffff04c...), which is *above* that upper bound, so every real
 * port was reported as "implausible" and the owner name -- the entire point of
 * the diagnostic -- was never printed.
 *
 * The window is one-sided on purpose: the whole 0xfffffff0_00000000.. space is
 * kernel, and any value below it is a user address or garbage. Reading a
 * wrong-but-in-window address cannot fault (the kernel map is fully populated),
 * so this is a guard against wild pointers, not a precise type check. The
 * caller follows it with a structural test on the ipc_object.
 */
#define OP2_KVA_MIN 0xFFFFFFF000000000ULL

static inline boolean_t
op2_kva_ok(uintptr_t p)
{
	return p >= (uintptr_t)OP2_KVA_MIN;
}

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
    uint32_t *size, int32_t *id, uint32_t *remote, uint32_t *local)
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
	*remote = h->remote;
	*local = h->local;
	return TRUE;
}

/*
 * Print the printable runs inside a userland mach message body.
 *
 * The job label xpcproxy is asking launchd about travels in the message
 * payload, so the body names the daemon that never started. Read a page at a
 * time through pmap_extract for the same reason op2_read_msg_hdr does: a plain
 * dereference of a user address can fault in the kernel.
 */
static void
op2_dump_msg_strings(vm_map_t map, uint64_t uaddr, uint32_t len)
{
	char buf[56];
	int shown = 0, n = 0;
	uint64_t end = uaddr + len;

	buf[0] = '\0';
	while (uaddr < end && shown < 6) {
		uint64_t off = uaddr & 0xFFF;
		uint64_t chunk = 0x1000 - off;
		vm_offset_t pa;
		char *p;

		if (chunk > (end - uaddr)) {
			chunk = end - uaddr;
		}
		pa = pmap_extract(map->pmap, (vm_map_offset_t)uaddr);
		if (pa == 0) {
			uaddr += chunk;
			continue;
		}
		p = (char *)phystokv(pa);
		for (uint64_t i = 0; i < chunk && shown < 6; i++) {
			char c = p[i];

			if (c >= 0x20 && c < 0x7f) {
				if (n < (int)sizeof(buf) - 1) {
					buf[n++] = c;
				}
			} else {
				if (n >= 4) {
					buf[n] = '\0';
					kprintf("  msgstr '%s'\n", buf);
					shown++;
				}
				n = 0;
			}
		}
		uaddr += chunk;
	}
	if (n >= 4 && shown < 6) {
		buf[n] = '\0';
		kprintf("  msgstr '%s'\n", buf);
	}
}

/*
 * Scan a thread's kernel stack for kernel-text return addresses.
 *
 * th->state said TH_RUN for launchd's kevent_id thread across 30 samples while
 * the CPU sat in _machine_idle, which cannot be reconciled with either "it is
 * running" or "it is blocked in a waitq" (th->waitq is NULL). The kernel stack
 * is the ground truth: the return address chain shows which kernel function
 * the thread is actually inside, independent of the scheduler's bookkeeping.
 */
static void
op2_dump_kstack(thread_t th, int idx)
{
	extern pmap_t kernel_pmap;
	extern vm_offset_t kernel_stack_size;
	uintptr_t base, page;
	vm_offset_t kssize;
	int printed = 0;

	if (th->kernel_stack == 0) {
		/*
		 * B146 reached this branch every time: SpringBoard's blocked
		 * thread was passed in four times and not one KSTACK header
		 * came out, which means kernel_stack reads as 0 here even
		 * though arm64/pcb.c:305 sets it on the same path that sets
		 * machine.kstackptr. Rather than keep guessing which of the
		 * two is populated, fall back to the saved-state pointer and
		 * say in the line which one was used.
		 */
		uintptr_t ksp = (uintptr_t)th->machine.kstackptr;

		if (ksp == 0) {
			kprintf("OP2 KSTACK: T%d none ks=0 ksp=0\n", idx);
			return;
		}
		kssize = kernel_stack_size ? kernel_stack_size : 0x4000;
		base = (ksp - kssize + 0x3fff) & ~(uintptr_t)0x3fff;
		kprintf("OP2 KSTACK: T%d base=0x%llx size=0x%llx ksp=0x%llx\n",
		    idx, (unsigned long long)base,
		    (unsigned long long)kssize, (unsigned long long)ksp);
	} else {
		base = (uintptr_t)th->kernel_stack;
		kssize = kernel_stack_size ? kernel_stack_size : 0x4000;
		kprintf("OP2 KSTACK: T%d base=0x%llx size=0x%llx ks=1\n", idx,
		    (unsigned long long)base, (unsigned long long)kssize);
	}

	/*
	 * kernel_stack is the BASE of the stack, not the top: pcb.c sets
	 * `thread->kernel_stack = stack` and
	 * `kstackptr = stack + kernel_stack_size - sizeof(state)`.
	 *
	 * The previous walk started at kernel_stack - 0x4000 and ran up to
	 * kernel_stack, i.e. entirely across the guard page *below* the stack.
	 * pmap_extract() returned 0 for every page, so it silently printed
	 * nothing -- which is why not one "OP2 K:" line has ever appeared in
	 * any log, and why a blocked thread's kernel stack was never actually
	 * inspected despite the dump being wired up.
	 *
	 * B145 proved the correction above was not enough: still zero lines
	 * across a 600 s capture with SpringBoard parked in mach_msg_trap at
	 * every dump. So stop asking pmap. This code runs on the kernel pmap
	 * already -- the stack VA is mapped in the address space it is
	 * executing in -- and pmap_extract() is not merely redundant here, it
	 * is the reason the walk finds nothing. Read the pages directly.
	 *
	 * That is safe because stack_init() allocates
	 * `kernel_stack_size + 2 * PAGE_SIZE` and hands out the address past
	 * the low guard page, so [base, base + size) is entirely valid.
	 */
	for (page = base; page < base + kssize; page += 0x1000) {
		uint64_t *p;

		for (p = (uint64_t *)page; p < (uint64_t *)(page + 0x1000); p++) {
			uint64_t v = *p;

			/* kernel text/kext range */
			if (v >= 0xFFFFFFF007004000ULL &&
			    v < 0xFFFFFFF008000000ULL) {
				kprintf("OP2 K: T%d 0x%llx\n", idx,
				    (unsigned long long)v);
				if (++printed >= 16) {
					return;
				}
			}
		}
	}
}

/*
 * Where is the thread in *userland*?
 *
 * op2_dump_kstack() answers "which kernel function will not return". For
 * SpringBoard that is the wrong frame: it is parked in mach_msg_trap, which is
 * a syscall, so the kernel stack is a stub and the caller that actually
 * blocked lives in the user stack.
 *
 * B163 made this the only question left. SpringBoard had 2 threads, zero
 * write() calls and zero sendto() calls (OP2 ULOGCNT), and its XPC traffic
 * named notify, cfprefsd and logd but never backboardd -- so it is parked
 * before its own first log statement, and no kernel-side counter can say
 * where. Its own frames can.
 *
 * Frame pointers first: iOS 12 system frameworks are built with them, so
 * [fp + 8] is the return address and [fp] the caller's frame. Every step is
 * validated (16-byte aligned, inside [sp, sp + 1 MiB], strictly increasing)
 * and a raw word scan is printed if the chain breaks -- an unvalidated
 * backtrace that wanders into another mapping is worse than none.
 *
 * vm_map_read_user() is the cross-task read. Plain copyin() only reaches the
 * *current* map, which is why the crash-message reader in sleh.c has to be
 * restricted to the sender's own process; that restriction does not apply
 * here.
 */
#define OP2_USTK_FRAMES 16

static void
op2_dump_ustack(task_t task, thread_t th, int idx)
{
	arm_thread_state64_t st;
	mach_msg_type_number_t cnt = ARM_THREAD_STATE64_COUNT;
	uint64_t sp, fp, pc, lr, frame[2];
	int n = 0;

	if (task == TASK_NULL || task->map == NULL) {
		return;
	}
	if (machine_thread_get_state(th, ARM_THREAD_STATE64,
	    (thread_state_t)&st, &cnt) != KERN_SUCCESS) {
		return;
	}
	sp = st.sp;
	fp = st.fp;
	pc = st.pc;
	lr = st.lr;
	if (sp == 0) {
		return;
	}
	kprintf("OP2 USTK: T%d pc=0x%llx lr=0x%llx fp=0x%llx sp=0x%llx\n",
	    idx, (unsigned long long)pc, (unsigned long long)lr,
	    (unsigned long long)fp, (unsigned long long)sp);
	kprintf("OP2 UBT: T%d 0x%llx\n", idx, (unsigned long long)pc);

	while (fp != 0 && n < OP2_USTK_FRAMES && (fp & 0xf) == 0 &&
	    fp >= sp && fp < sp + (1ULL << 20)) {
		if (vm_map_read_user(task->map, (user_addr_t)fp, frame,
		    sizeof(frame)) != KERN_SUCCESS) {
			break;
		}
		if (frame[1] == 0 || frame[0] <= fp) {
			break;
		}
		kprintf("OP2 UBT: T%d 0x%llx\n", idx,
		    (unsigned long long)frame[1]);
		fp = frame[0];
		n++;
	}

	if (n == 0) {
		/*
		 * No usable chain. Print the raw stack instead: the offline
		 * symbolicator only needs the words to fall inside a cache
		 * image, and it is the raw words that survive a build without
		 * frame pointers.
		 */
		uint64_t raw[32];

		if (vm_map_read_user(task->map, (user_addr_t)sp, raw,
		    sizeof(raw)) != KERN_SUCCESS) {
			kprintf("OP2 USTK: T%d raw unreadable\n", idx);
			return;
		}
		for (int i = 0; i < 32; i += 4) {
			kprintf("OP2 URAW: T%d %2d 0x%llx 0x%llx 0x%llx 0x%llx\n",
			    idx, i, (unsigned long long)raw[i],
			    (unsigned long long)raw[i + 1],
			    (unsigned long long)raw[i + 2],
			    (unsigned long long)raw[i + 3]);
		}
	}
}

/*
 * Which dylibs has this process actually loaded, and where?
 *
 * Two questions in one, and both were blocking offline analysis:
 *
 *  - Symbolication. SpringBoard is a standalone executable, not a member of
 *    the dyld shared cache, so a backtrace frame inside it resolves to
 *    nothing. Its load address is randomized per boot and is not logged
 *    anywhere, so frames in it are unreadable after the fact. The image list
 *    carries that address.
 *  - Progress. A process that has not loaded FrontBoard/BackBoard cannot be
 *    waiting on backboardd, and B163 could not distinguish that from "it
 *    asked and got no answer". The list says which one it is.
 *
 * task->all_image_info_addr points at dyld's dyld_all_image_infos in the
 * task's own address space:
 *
 *      +0  uint32 version
 *      +4  uint32 infoArrayCount
 *      +8  const dyld_image_info *infoArray
 *
 * and dyld_image_info is 24 bytes: { loadAddress, filePath, modDate }.
 */
#define OP2_IMG_MAX 96

static void
op2_dump_images(task_t task, int idx)
{
	uint8_t hdr[16];
	uint64_t info = (uint64_t)task->all_image_info_addr;
	uint32_t count;
	uint64_t arr;
	char path[128];

	if (task == TASK_NULL || task->map == NULL || info == 0) {
		kprintf("OP2 IMGS: T%d none (all_image_info 0x%llx)\n", idx,
		    (unsigned long long)info);
		return;
	}
	if (vm_map_read_user(task->map, (user_addr_t)info, hdr,
	    sizeof(hdr)) != KERN_SUCCESS) {
		kprintf("OP2 IMGS: T%d unreadable at 0x%llx\n", idx,
		    (unsigned long long)info);
		return;
	}
	memcpy(&count, hdr + 4, sizeof(count));
	memcpy(&arr, hdr + 8, sizeof(arr));
	if (count > OP2_IMG_MAX) {
		count = OP2_IMG_MAX;
	}
	kprintf("OP2 IMGS: T%d count=%u array=0x%llx\n", idx, count,
	    (unsigned long long)arr);

	for (uint32_t i = 0; i < count; i++) {
		uint64_t ent[3];
		char *base;

		if (vm_map_read_user(task->map,
		    (user_addr_t)(arr + (uint64_t)i * 24), ent,
		    sizeof(ent)) != KERN_SUCCESS) {
			kprintf("OP2 IMG: T%d %2u <read failed>\n", idx, i);
			break;
		}
		path[0] = '\0';
		(void)vm_map_read_user(task->map, (user_addr_t)ent[1],
		    path, sizeof(path) - 1);
		path[sizeof(path) - 1] = '\0';
		base = strrchr(path, '/');
		kprintf("OP2 IMG: T%d %2u 0x%llx %s\n", idx, i,
		    (unsigned long long)ent[0], base != NULL ? base + 1 : path);
	}
}

/*
 * Who owns the port this thread is parked on?
 *
 * For a thread blocked in mach_msg receive, thread->waitq is the port's
 * ip_messages wait queue. imq_wait_queue is the first field of ipc_mqueue, so
 * the waitq address *is* the ipc_mqueue address: ip_from_mq() walks back to
 * the ipc_port, ip_receiver is the ipc_space holding the receive right, and
 * is_task names the task. That converts "parked on a port" into "parked on
 * <daemon>", which is the question this whole diagnostic exists to answer --
 * a bare port name like rmt=1799 says nothing on its own.
 *
 * Only called for SpringBoard. Reading a port another task could be tearing
 * down is the one genuinely racy access here, so keep the exposure to one
 * task rather than every blocked thread in the system.
 */
/*
 * A small table of watched ports, counting both arrivals and receipts.
 *
 * B139 counted only sends to SpringBoard's reply port and measured zero over
 * t=80..200 s. That is a real result but a narrow one: "nobody answered" does
 * not distinguish "the peer is dead", "the peer never saw the request" and
 * "the peer is alive but is not draining its queue". The missing half is the
 * *receipt* -- a dequeue actually performed by the receiving task.
 *
 * So each watched port now carries two counters:
 *
 *   snd  messages handed to this port's queue
 *   rcv  messages actually taken off it by a receiver
 *
 * and the pair is diagnostic on its own:
 *
 *   snd>0 rcv=0   delivered, never consumed -- the receiver is not servicing
 *   snd>0 rcv>0   serviced; whatever is stuck is downstream of the receive
 *   snd=0 rcv=0   the conversation never started
 *
 * The counters are read once per dump, so the whole table costs a few lines
 * of ring per minute instead of one line per message.
 *
 * Arm by tag, not by slot: a reply port is different on every call, and a
 * free-list would fill up with dead ports. Re-arming a tag that already has a
 * slot replaces the port and zeroes the counters, which keeps the table
 * bounded no matter how many calls SpringBoard makes.
 */
#define OP2_WATCH_MAX 6

struct op2_watch_slot {
	ipc_port_t ws_port;
	char       ws_tag[20];
	uint32_t   ws_sends;      /* messages enqueued */
	uint32_t   ws_recvs;      /* messages dequeued */
	uint32_t   ws_r_sends;    /* values at the previous report */
	uint32_t   ws_r_recvs;
	uint32_t   ws_last_id;
	uint32_t   ws_last_sz;
	int32_t    ws_last_pid;
	/*
	 * State carried between reports so the *transition* can be printed,
	 * not just the state. A queue that gains a knote and drains at t=300
	 * is a queue that was slow; one that never changes is a queue that is
	 * stuck. Both look identical in any single snapshot, which is the
	 * mistake that made B141's result ambiguous.
	 */
	int        ws_prev_kl;
	uint32_t   ws_prev_q;
	int32_t    ws_kl_at;      /* first sample with kl=1, -1 if never */
	int32_t    ws_drain_at;   /* first sample that dequeued, -1 if never */
};

static struct op2_watch_slot op2_watch[OP2_WATCH_MAX];
static int op2_watch_n;

/*
 * Hot-path gate. ipc_mqueue.c tests this before calling anything, so a build
 * with nothing armed pays one load and a branch per send/receive.
 */
int op2_watch_active;

static struct op2_watch_slot *
op2_watch_slot(ipc_port_t pp, const char *tag, boolean_t create)
{
	int i, free_slot = -1;

	for (i = 0; i < op2_watch_n; i++) {
		if (op2_watch[i].ws_port == pp) {
			return &op2_watch[i];
		}
		if (tag != NULL && strcmp(op2_watch[i].ws_tag, tag) == 0) {
			/*
			 * Same tag, different port: this is a new instance of
			 * the same role (a fresh reply port). Retarget it and
			 * reset, otherwise the stale counters would be read as
			 * "this call's reply never arrived".
			 */
			if (!create) {
				return NULL;
			}
			op2_watch[i].ws_port = pp;
			op2_watch[i].ws_sends = 0;
			op2_watch[i].ws_recvs = 0;
			op2_watch[i].ws_r_sends = 0;
			op2_watch[i].ws_r_recvs = 0;
			op2_watch[i].ws_last_id = 0;
			op2_watch[i].ws_last_sz = 0;
			op2_watch[i].ws_last_pid = 0;
			op2_watch[i].ws_prev_kl = -1;
			op2_watch[i].ws_prev_q = 0;
			op2_watch[i].ws_kl_at = -1;
			op2_watch[i].ws_drain_at = -1;
			return &op2_watch[i];
		}
		if (op2_watch[i].ws_port == IP_NULL && free_slot < 0) {
			free_slot = i;
		}
	}
	if (!create) {
		return NULL;
	}
	if (free_slot < 0) {
		if (op2_watch_n >= OP2_WATCH_MAX) {
			return NULL;
		}
		free_slot = op2_watch_n++;
	}
	op2_watch[free_slot].ws_port = pp;
	strlcpy(op2_watch[free_slot].ws_tag, (tag != NULL) ? tag : "?",
	    sizeof(op2_watch[free_slot].ws_tag));
	op2_watch[free_slot].ws_sends = 0;
	op2_watch[free_slot].ws_recvs = 0;
	op2_watch[free_slot].ws_r_sends = 0;
	op2_watch[free_slot].ws_r_recvs = 0;
	op2_watch[free_slot].ws_last_id = 0;
	op2_watch[free_slot].ws_last_sz = 0;
	op2_watch[free_slot].ws_last_pid = 0;
	op2_watch[free_slot].ws_prev_kl = -1;
	op2_watch[free_slot].ws_prev_q = 0;
	op2_watch[free_slot].ws_kl_at = -1;
	op2_watch[free_slot].ws_drain_at = -1;
	op2_watch_active = 1;
	return &op2_watch[free_slot];
}

static void
op2_watch_add(ipc_port_t pp, const char *tag)
{
	if (pp == IP_NULL || !op2_kva_ok((uintptr_t)pp)) {
		return;
	}
	(void)op2_watch_slot(pp, tag, TRUE);
}

/*
 * Pull the requested service name out of a queued bootstrap lookup.
 *
 * launchd's bootstrap protocol carries the service name as a plain C string in
 * the message body -- that is exactly how op2_sb_capture_name() reads it on the
 * send side, from user memory. The same trick works on a message that is
 * sitting in a queue: scan the body for the longest printable run containing a
 * dot.
 *
 * This is the difference between "a 224-byte message is stuck" and
 * "com.apple.something can never be looked up". The second is a target; the
 * first is a shape. A stuck queue is only actionable once the thing being
 * asked for has a name.
 *
 * The message is kernel memory, so no copyin and no fault handling is needed;
 * the bounds check is on msgh_size alone.
 */
static void
op2_kmsg_name(ipc_kmsg_t kmsg, char *out, int outlen)
{
	const uint8_t *p;
	const uint8_t *end;
	const uint8_t *best = NULL;
	int bestlen = 0;
	uint32_t sz;

	out[0] = '\0';
	if (kmsg == IKM_NULL || !op2_kva_ok((uintptr_t)kmsg)) {
		return;
	}
	sz = kmsg->ikm_header->msgh_size;
	if (sz <= 24 || sz > 4096) {
		return;
	}
	/* Body starts after the 24-byte mach_msg_header_t. */
	p = (const uint8_t *)kmsg->ikm_header + 24;
	end = (const uint8_t *)kmsg->ikm_header + sz;
	while (p < end) {
		const uint8_t *q = p;
		int has_dot = 0;

		while (q < end && *q >= 0x20 && *q < 0x7f) {
			if (*q == '.') {
				has_dot = 1;
			}
			q++;
		}
		if (has_dot && (q - p) >= 8 && (q - p) < outlen &&
		    (int)(q - p) > bestlen) {
			best = p;
			bestlen = (int)(q - p);
		}
		p = (q > p) ? q + 1 : p + 1;
	}
	if (best != NULL && bestlen > 0) {
		memcpy(out, best, bestlen);
		out[bestlen] = '\0';
	}
}

/*
 * Called from ipc_mqueue_send() with the queue lock held.
 *
 * Only counters are touched: kprintf here would take the console lock once
 * per message, which is both a ring-budget disaster on a busy port and a
 * lock-order hazard inside the IPC path.
 */
void
op2_watch_send(ipc_port_t pp, ipc_kmsg_t kmsg)
{
	extern int task_pid(task_t task);
	struct op2_watch_slot *s = op2_watch_slot(pp, NULL, FALSE);
	task_t t;

	if (s == NULL) {
		return;
	}
	s->ws_sends++;
	if (kmsg != IKM_NULL) {
		s->ws_last_id = kmsg->ikm_header->msgh_id;
		s->ws_last_sz = kmsg->ikm_header->msgh_size;
	}
	t = current_task();
	s->ws_last_pid = (t != TASK_NULL) ? task_pid(t) : 0;
}

/*
 * Called from ipc_mqueue_select_on_thread() immediately after the message is
 * removed from the queue -- that is the one point that means "received"
 * rather than "was about to receive".
 */
void
op2_watch_recv(ipc_port_t pp)
{
	struct op2_watch_slot *s = op2_watch_slot(pp, NULL, FALSE);

	if (s != NULL) {
		s->ws_recvs++;
	}
}

/*
 * One line per watched port per dump, with the delta since the last report.
 *
 * The delta is what makes a single line conclusive: cumulative counters only
 * say "something happened at some point", while "snd=0(+0) rcv=0(+0)" over a
 * 60 s window says nothing happened in that window.
 */
/*
 * Service name for a port number, from the bootstrap hook in sleh.c.
 *
 * This is the answer to "which service is nobody claiming". Port numbers are
 * per-task integers, so `ld-nm3079` is only meaningful inside launchd; the
 * bootstrap hook records the join (launchd's number -> the name the client
 * looked up) at the moment a client handshakes with the port. Lookups are
 * written with the key last, so a matching key implies a complete name.
 *
 * Returns NULL rather than a placeholder when the port was never reached
 * through a bootstrap lookup -- a caller should print nothing at all in that
 * case, because "unresolved" on every ordinary port is noise, and a made-up
 * name is worse than no name (that was B164).
 */
#define OP2_BSMAP 128           /* Must match sleh.c */
#define OP2_BSN   64            /* Must match sleh.c */
#define OP2_BSRING 96           /* Must match sleh.c */
#define OP2_BSPORT 48           /* Must match sleh.c */

extern volatile uint32_t op2_bs_nm_key[OP2_BSMAP];
extern volatile uint32_t op2_bs_nm_pid[OP2_BSMAP];
extern volatile char     op2_bs_nm_name[OP2_BSMAP][OP2_BSN];
extern volatile uint64_t op2_bs_port_ptr[OP2_BSPORT];
extern volatile char     op2_bs_port_name[OP2_BSPORT][OP2_BSN];
extern volatile uint32_t op2_bs_ring_pid[OP2_BSRING];
extern volatile uint32_t op2_bs_ring_loc[OP2_BSRING];
extern volatile uint32_t op2_bs_ring_id[OP2_BSRING];
extern volatile uint32_t op2_bs_ring_nm[OP2_BSRING];
extern volatile uint32_t op2_bs_ring_seq[OP2_BSRING];
extern volatile uint32_t op2_bs_ring_rep[OP2_BSRING];
extern volatile char     op2_bs_ring_name[OP2_BSRING][OP2_BSN];
extern volatile uint32_t op2_bs_ring_pos, op2_bs_ring_gen;
#define OP2_BSLOC 64            /* Must match sleh.c */
#define OP2_BSSB 16             /* Must match sleh.c */
extern volatile uint32_t op2_bs_sb_pid[OP2_BSSB];
extern volatile uint32_t op2_bs_sb_loc[OP2_BSSB];
extern volatile uint32_t op2_bs_sb_sz[OP2_BSSB];
extern volatile uint32_t op2_bs_sb_seq[OP2_BSSB];
extern volatile char     op2_bs_sb_name[OP2_BSSB][OP2_BSN];
extern volatile uint32_t op2_bs_sb_pos, op2_bs_sb_gen, op2_bs_sb_total;
extern volatile uint32_t op2_bs_loc_key[OP2_BSLOC];
extern volatile uint32_t op2_bs_loc_pid[OP2_BSLOC];
extern volatile char     op2_bs_loc_name[OP2_BSLOC][OP2_BSN];
extern volatile uint32_t op2_bs_lookups, op2_bs_hand, op2_bs_attrib,
    op2_bs_unres, op2_bs_limbo, op2_bs_pbind;

static const char *
op2_bs_svc(uint32_t nm)
{
	uint32_t k;

	if (nm == 0) {
		return NULL;
	}
	k = nm % OP2_BSMAP;
	if (op2_bs_nm_key[k] != nm) {
		return NULL;
	}
	return (const char *)op2_bs_nm_name[k];
}

/*
 * Service name for a port *object*, independent of any name number.
 *
 * This is the only thing that works on a limbo port. Releasing a receive
 * right clears ip_receiver_name (ipc_port.c:610) while leaving ip_receiver
 * set, so a port that has lost its service still looks live and reads
 * `rnm=0` forever -- which is exactly B170's parked request. The address is
 * used purely as a key and is never dereferenced; a recycled address costs
 * one mislabelled line, not a fault.
 */
/*
 * The service name looked up on a given reply port.
 *
 * This is how the parked call gets named. libxpc looks a service up and then
 * connects on the same reply port, so the name recorded against the port a
 * thread is blocked receiving on is the service it is waiting for -- and that
 * works even when the destination port is in limbo and has no name left.
 */
static const char *
op2_bs_lookup(uint32_t loc)
{
	uint32_t k;

	if (loc == 0) {
		return NULL;
	}
	k = loc % OP2_BSLOC;
	if (op2_bs_loc_key[k] != loc) {
		return NULL;
	}
	return (const char *)op2_bs_loc_name[k];
}

static const char *
op2_bs_svc_ptr(uint64_t p)
{
	uint32_t k;

	if (p == 0) {
		return NULL;
	}
	k = (uint32_t)((p >> 4) % OP2_BSPORT);
	if (op2_bs_port_ptr[k] != p) {
		return NULL;
	}
	return (const char *)op2_bs_port_name[k];
}

/*
 * The tail of the bootstrap traffic, oldest first.
 *
 * Printed at dump time rather than streamed, because the events that explain
 * a block are the last ones and a streaming budget always spends itself on
 * the early boot. B170 is the proof: its 200-line budget was gone by log line
 * 925 and SpringBoard's dump does not start until 1650, so the log claimed
 * SpringBoard never performed a lookup.
 */
static void
op2_bs_ring_dump(int32_t elapsed)
{
	uint32_t pos = op2_bs_ring_pos;
	uint32_t i;

	if (pos == 0) {
		return;
	}
	/*
	 * SpringBoard's own lookups first: they are the only ones that can
	 * name the call it parks on, and everything else in this dump is
	 * context.
	 */
	kprintf("OP2 BSSB: t=%ds total=%u\n", elapsed, op2_bs_sb_total);
	for (i = 0; i < OP2_BSSB; i++) {
		if (op2_bs_sb_seq[i] == 0) {
			continue;
		}
		kprintf("OP2 BSSB: seq=%u pid=%u loc=%u sz=%u name=%s\n",
		    op2_bs_sb_seq[i], op2_bs_sb_pid[i], op2_bs_sb_loc[i],
		    op2_bs_sb_sz[i], (const char *)op2_bs_sb_name[i]);
	}
	kprintf("OP2 BSRING: t=%ds gen=%u lookups=%u hand=%u attrib=%u "
	    "pbind=%u limbo=%u unres=%u\n", elapsed, op2_bs_ring_gen,
	    op2_bs_lookups, op2_bs_hand, op2_bs_attrib, op2_bs_pbind,
	    op2_bs_limbo, op2_bs_unres);
	for (i = 0; i < OP2_BSRING; i++) {
		uint32_t s = (pos + i) % OP2_BSRING;

		if (op2_bs_ring_seq[s] == 0) {
			continue;
		}
		kprintf("OP2 BSR: seq=%u pid=%u loc=%u id=0x%x nm=%u "
		    "rep=%u name=%s\n", op2_bs_ring_seq[s],
		    op2_bs_ring_pid[s], op2_bs_ring_loc[s],
		    op2_bs_ring_id[s], op2_bs_ring_nm[s],
		    op2_bs_ring_rep[s],
		    (const char *)op2_bs_ring_name[s]);
	}
}

static void
op2_watch_report(int32_t elapsed)
{
	int i;

	/*
	 * Bootstrap evidence comes first and is NOT gated on the watch slots:
	 * BSSUM is what proves the hook ran, so it must survive a boot where
	 * no port was ever armed -- which is exactly the boot where its
	 * absence would be misread as "the hook never fired".
	 */
	op2_bs_ring_dump(elapsed);
	if (op2_watch_n == 0) {
		return;
	}
	op2_progress_suppress++;
	for (i = 0; i < op2_watch_n; i++) {
		struct op2_watch_slot *s = &op2_watch[i];
		uint32_t ds, dr;

		if (s->ws_port == IP_NULL) {
			continue;
		}
		ds = s->ws_sends - s->ws_r_sends;
		dr = s->ws_recvs - s->ws_r_recvs;
		s->ws_r_sends = s->ws_sends;
		s->ws_r_recvs = s->ws_recvs;
		/*
		 * q= is the independent check on the two counters.
		 *
		 * B140 found that `ipc_mqueue_post()` hands a message straight
		 * to a blocked receiver without going through the select path,
		 * so a receipt counter can miss deliveries and read 0 while the
		 * daemon is being served. The queue depth cannot lie in the
		 * same way: it is a plain count of what is sitting there now.
		 * If snd rises and q does not, the message was taken; if snd
		 * rises and q rises with it, it was not.
		 *
		 * head= names the message at the front of the queue. That is
		 * what turns "one message is stuck" into "this message is
		 * stuck": if head=id=0x10000000 it is SpringBoard's lookup, and
		 * the stall has a single identified owner rather than a shape.
		 *
		 * kl/wt/ps say whether a wakeup for that queue can exist at all:
		 *   kl=1  a knote is attached, so KNOTE() will fire on send
		 *   wt=1  a thread is waiting, so the send hands it over directly
		 *   ps>0  the port is in a portset that may be what is polled
		 * all zero with q>0 is the dead-end case: nobody can be woken,
		 * so the message waits for a poll that never comes.
		 */
		{
			ipc_port_t wp = s->ws_port;
			ipc_kmsg_t head = IKM_NULL;
			uint32_t hid = 0, hsz = 0;
			int kl = 0, wt = 0;
			char ev[176];
			char hname[48];

			ev[0] = '\0';
			hname[0] = '\0';
			if (op2_kva_ok((uintptr_t)wp) && io_active(&wp->ip_object)) {
				head = ipc_kmsg_queue_first(&wp->ip_messages.imq_messages);
				if (head != IKM_NULL &&
				    op2_kva_ok((uintptr_t)head)) {
					hid = head->ikm_header->msgh_id;
					hsz = head->ikm_header->msgh_size;
					/*
					 * A queued bootstrap lookup names the
					 * service that cannot be obtained.
					 */
					if (hid == 0x10000000) {
						op2_kmsg_name(head, hname,
						    sizeof(hname));
					}
				}
				if (IMQ_KLIST_VALID(&wp->ip_messages) &&
				    !SLIST_EMPTY(&wp->ip_messages.imq_klist)) {
					kl = 1;
				}
				/*
				 * KNOWN-WRONG, deliberately left: this is a lower
				 * bound that reads 0 for every port waitq. Waiters
				 * on a port live on the receive turnstile's priority
				 * queue, not on imq_wait_queue (see the note in
				 * op2_port_census), so this test cannot see them.
				 * Fixing it here would mean resolving the owner task
				 * and taking task_lock on it from the watch, without
				 * a reference -- a use-after-free waiting for a task
				 * teardown. The census does it safely and is the
				 * number to trust; the watch's other fields (snd,
				 * rcv, q, head) are unaffected.
				 */
				wt = waitq_empty(&wp->ip_messages.imq_wait_queue)
				    ? 0 : 1;
			}
			/*
			 * Transitions, not states.
			 *
			 * B141 caught one queue going undrained -> drained inside
			 * a single 60 s window, which means at least some of this
			 * system's stalls are *slow* rather than *dead*. A state
			 * line cannot say which; a first-occurrence stamp can.
			 * If a queue eventually gains a knote at t=300 and drains,
			 * patience was the missing ingredient and the 210 s cap was
			 * cutting the experiment short. If nothing ever changes,
			 * the dead-end reading stands.
			 */
			if (kl && s->ws_prev_kl != 1) {
				if (s->ws_kl_at < 0) {
					s->ws_kl_at = elapsed;
				}
				snprintf(ev, sizeof(ev), " KL+@%d", elapsed);
			}
			if (dr > 0 && s->ws_drain_at < 0) {
				s->ws_drain_at = elapsed;
				snprintf(ev + strlen(ev), sizeof(ev) - strlen(ev),
				    " DRAIN@%d", elapsed);
			}
			s->ws_prev_kl = kl;
			s->ws_prev_q = wp->ip_messages.imq_msgcount;
			if (hname[0] != '\0') {
				snprintf(ev + strlen(ev),
				    sizeof(ev) - strlen(ev), " hname=%s", hname);
			}
			{
				const char *sv = op2_bs_svc(
				    wp->ip_messages.imq_receiver_name);

				if (sv != NULL) {
					snprintf(ev + strlen(ev),
					    sizeof(ev) - strlen(ev), " svc=%s",
					    sv);
				}
			}
			kprintf("OP2 WATCH: t=%ds %s port=0x%llx snd=%u(+%u) "
			    "rcv=%u(+%u) q=%u/%u kl=%d wt=%d ps=%llu "
			    "head=id=0x%x sz=%u last=id=0x%x sz=%u from_pid=%d%s\n",
			    elapsed, s->ws_tag,
			    (unsigned long long)(uintptr_t)wp,
			    s->ws_sends, ds, s->ws_recvs, dr,
			    wp->ip_messages.imq_msgcount,
			    wp->ip_messages.imq_qlimit, kl, wt,
			    (unsigned long long)wp->ip_in_pset,
			    hid, hsz,
			    s->ws_last_id, s->ws_last_sz, s->ws_last_pid, ev);
		}
	}
	op2_progress_suppress--;
}

/*
 * A port's owner, remembered from a pass where the owner still existed.
 *
 * A service port cannot be named after its task is reaped (B133: the space has
 * no task and no corpse is left to scan). But the dump runs every
 * op2_dump_at seconds, and the *first* one happens while the peer is still
 * alive -- so record pp -> owner name here, and a later pass can still say who
 * the dead port used to belong to. That turns "owner=[?]" into
 * "owner=[cfprefsd] seen alive at t=20".
 */
#define OP2_PMAP 16

static struct {
	ipc_port_t pp;
	char nm[24];
} op2_pmap[OP2_PMAP];
static int op2_pmap_pos;

static void
op2_pmap_store(ipc_port_t pp, const char *nm)
{
	int i;

	if (pp == IP_NULL || nm == NULL || nm[0] == '\0') {
		return;
	}
	for (i = 0; i < OP2_PMAP; i++) {
		if (op2_pmap[i].pp == pp) {
			strlcpy(op2_pmap[i].nm, nm, sizeof(op2_pmap[i].nm));
			return;
		}
	}
	i = op2_pmap_pos % OP2_PMAP;
	op2_pmap[i].pp = pp;
	strlcpy(op2_pmap[i].nm, nm, sizeof(op2_pmap[i].nm));
	op2_pmap_pos++;
}

static const char *
op2_pmap_lookup(ipc_port_t pp)
{
	int i;

	for (i = 0; i < OP2_PMAP; i++) {
		if (op2_pmap[i].pp == pp) {
			return op2_pmap[i].nm;
		}
	}
	return NULL;
}

/*
 * Name the task behind an IPC space, including one that is already dead.
 *
 * A port whose receive right lives in a space with is_task == NULL is the
 * shape of "the service I am talking to has exited". That is the interesting
 * case: it means the reply can never arrive, and the process name is the
 * whole answer. is_task is cleared during teardown, but the space pointer is
 * still unique, so the owning task can be recovered by scanning the task list
 * -- which still contains the corpse until it is reaped.
 *
 * task_reference() is the same lockless retain op2_dump_tasks() already does
 * under tasks_threads_lock, and it is released here after the name is copied
 * so proc_name_kdp() never runs with the task-list lock held.
 */
static void
op2_name_space_task(ipc_space_t is, char *nm, int n)
{
	task_t t, found = TASK_NULL;

	nm[0] = '\0';
	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (t->itk_space == is) {
			task_reference(t);
			found = t;
			break;
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);

	if (found == TASK_NULL) {
		return;
	}
	proc_name_kdp(found, nm, n);
	task_deallocate(found);
}

/*
 * Non-static entry point for sleh.c's send trace.
 *
 * That trace runs in SpringBoard's syscall context and wants to name the
 * destination of a send whose receiver has already been torn down. It cannot
 * call the above directly while holding its own IPC space lock -- this
 * function takes tasks_threads_lock, and nesting the two is how a diagnostic
 * becomes a deadlock -- so it drops its lock first and calls through here.
 */
void
op2_name_space_task_extern(ipc_space_t is, char *nm, int n)
{
	op2_name_space_task(is, nm, n);
}

static void
op2_port_report(const char *tag, uint64_t wq, ipc_port_t pp)
{
	ipc_space_t is;
	task_t owner;
	char nm[24] = {0};

	if (pp == IP_NULL || !op2_kva_ok((uintptr_t)pp) ||
	    !io_active(&pp->ip_object) ||
	    io_otype(&pp->ip_object) != IOT_PORT) {
		kprintf("OP2 PORT: %s wq=0x%llx implausible port 0x%llx\n", tag,
		    (unsigned long long)wq, (unsigned long long)(uintptr_t)pp);
		return;
	}
	is = pp->ip_receiver;
	if (is == IS_NULL) {
		kprintf("OP2 PORT: %s wq=0x%llx dead port\n", tag,
		    (unsigned long long)wq);
		return;
	}
	if (!op2_kva_ok((uintptr_t)is)) {
		kprintf("OP2 PORT: %s wq=0x%llx bad space 0x%llx\n", tag,
		    (unsigned long long)wq, (unsigned long long)(uintptr_t)is);
		return;
	}
	owner = is->is_task;
	if (owner == TASK_NULL) {
		/*
		 * Before blaming a missing task, check whether this object is a
		 * send-once right.
		 *
		 * `data` is a union: `receiver` and `destination` occupy the
		 * same word. For a send-once right the word holds the target
		 * *port*, not a space, so `is->is_task` reads garbage/NULL and
		 * the object gets mislabelled NOTASK -- which is how a send to
		 * launchd's port 19971 was previously read as a stranded
		 * message to a dead owner. A send-once right also never gets a
		 * receiver name, so nm==0 is the reliable tell.
		 *
		 * Follow the destination and report the real queue: that turns
		 * the ring entry from "opaque right, unknown owner" into
		 * "went to port X, queue Y, wakeup state Z".
		 */
		if (pp->ip_messages.imq_receiver_name == MACH_PORT_NULL &&
		    pp->ip_sorights > 0) {
			ipc_port_t dst = pp->data.destination;

			kprintf("OP2 PORT: %s port=0x%llx sonce -> dst=0x%llx",
			    tag, (unsigned long long)(uintptr_t)pp,
			    (unsigned long long)(uintptr_t)dst);
			if (op2_kva_ok((uintptr_t)dst) &&
			    io_active(&dst->ip_object)) {
				kprintf(" nm=%u q=%u/%u kl=%d wt=%d\n",
				    dst->ip_messages.imq_receiver_name,
				    dst->ip_messages.imq_msgcount,
				    dst->ip_messages.imq_qlimit,
				    (IMQ_KLIST_VALID(&dst->ip_messages) &&
				    !SLIST_EMPTY(&dst->ip_messages.imq_klist))
				    ? 1 : 0,
				    waitq_empty(&dst->ip_messages.imq_wait_queue)
				    ? 0 : 1);
			} else {
				kprintf(" dst-dead\n");
			}
			return;
		}
		/*
		 * is_task == TASK_NULL does NOT mean "the owner died". It is only
		 * ever set for a task's own space (osfmk/kern/ipc_tt.c:140), so
		 * the kernel's two special spaces keep it NULL for their whole
		 * life by design (ipc_space.c:312):
		 *
		 *   ipc_space_kernel  receive rights of kernel objects
		 *   ipc_space_reply   MIG copyout target
		 *
		 * Labelling these "DEAD" was wrong and nearly produced a
		 * MACH_SEND_INVALID_DEST check that would have rejected every
		 * send to a kernel-owned port. Print which space it is instead,
		 * and keep the corpse scan for the genuinely unowned case.
		 */
		const char *sp;

		if (is == ipc_space_kernel) {
			sp = "KSPACE";
		} else if (is == ipc_space_reply) {
			sp = "RSPACE";
		} else {
			sp = "NOTASK";
		}
		op2_name_space_task(is, nm, sizeof(nm));
		if (nm[0] == '\0') {
			const char *was = op2_pmap_lookup(pp);

			if (was != NULL) {
				strlcpy(nm, was, sizeof(nm));
			}
		}
		kprintf("OP2 PORT: %s", tag);
		if (wq != 0) {
			kprintf(" wq=0x%llx", (unsigned long long)wq);
		}
		kprintf(" port=0x%llx is=0x%llx owner=[%s] sp=%s kot=0x%x "
		    "q=%u/%u nm=%u\n",
		    (unsigned long long)(uintptr_t)pp,
		    (unsigned long long)(uintptr_t)is,
		    (nm[0] != '\0') ? nm : "?", sp,
		    io_kotype(&pp->ip_object),
		    pp->ip_messages.imq_msgcount, pp->ip_messages.imq_qlimit,
		    pp->ip_messages.imq_receiver_name);
		return;
	}
	if (!op2_kva_ok((uintptr_t)owner)) {
		kprintf("OP2 PORT: %s wq=0x%llx bad task 0x%llx\n", tag,
		    (unsigned long long)wq, (unsigned long long)(uintptr_t)owner);
		return;
	}
	proc_name_kdp(owner, nm, sizeof(nm));
	op2_pmap_store(pp, nm);
	/*
	 * th= is the "is the daemon alive" bit. A port whose receiver task still
	 * exists but has run out of threads (or never had any) is a port that
	 * will never dequeue anything, which is a completely different failure
	 * from "alive and busy". Paired with q=msgcount/qlimit it separates the
	 * three cases that all look like "SpringBoard is blocked":
	 *   q>0, th>0   delivered, receiver just has not got to it
	 *   q>0, th=0   nobody will ever receive it -- the dependency is dead
	 *   q=0         consumed; the reply is what is missing
	 *
	 * nm= is imq_receiver_name: the port's own name inside the receiver's
	 * space. It is what makes the send ring interpretable -- a synchronous
	 * caller parks on the reply port, and that port's name is exactly the
	 * `loc` field of the request whose answer it is waiting for.
	 */
	kprintf("OP2 PORT: %s", tag);
	if (wq != 0) {
		kprintf(" wq=0x%llx", (unsigned long long)wq);
	}
	kprintf(" port=0x%llx is=0x%llx owner=[%s] th=%d kot=0x%x q=%u/%u nm=%u\n",
	    (unsigned long long)(uintptr_t)pp,
	    (unsigned long long)(uintptr_t)is, nm, owner->thread_count,
	    io_kotype(&pp->ip_object),
	    pp->ip_messages.imq_msgcount, pp->ip_messages.imq_qlimit,
	    pp->ip_messages.imq_receiver_name);
}

/*
 * The port this thread is parked on, derived from thread->waitq.
 *
 * Returns that port's name inside the receiver's space (0 if unknown). The
 * caller uses it to mark which recorded send was the one being answered: a
 * synchronous caller parks on its reply port, and the request it is waiting on
 * is the one whose msgh_local_port is this name.
 */
static uint32_t
op2_dump_port_owner(uint64_t wq)
{
	struct ipc_mqueue *mq;
	ipc_port_t pp;

	if (wq == 0) {
		return 0;
	}
	mq = (struct ipc_mqueue *)(uintptr_t)wq;
	if (!imq_is_queue(mq)) {
		kprintf("OP2 PORT: rcv wq=0x%llx not a queue\n",
		    (unsigned long long)wq);
		return 0;
	}
	pp = ip_from_mq(mq);
	op2_port_report("rcv", wq, pp);
	if (pp == IP_NULL || !op2_kva_ok((uintptr_t)pp)) {
		return 0;
	}
	/*
	 * Watch the reply port this thread is parked on. A new call usually
	 * means a new reply port, so the tag -- not the pointer -- is what
	 * keeps the slot: the counters always describe the current call.
	 */
	op2_watch_add(pp, "sb-reply");
	return pp->ip_messages.imq_receiver_name;
}

/*
 * SpringBoard's recent sends, each destination resolved to an owner.
 *
 * Resolving the *destination* is what makes the blocked-thread dump
 * actionable. A synchronous XPC call parks the caller on its own reply port,
 * so op2_dump_port_owner() above answers "owner=[SpringBoard]" -- true and
 * useless. The name SpringBoard sent to is the real dependency.
 *
 * This prints the whole ring rather than only the newest entry because a
 * caller can send several messages before it parks; the unanswered request is
 * identified by matching its `loc` against the nm= of the port the thread is
 * parked on, not by recency.
 *
 * ipc_entry_lookup() needs the space read-locked, and the space belongs to
 * another task. The lock is taken once around all the lookups and released
 * before any kprintf, because proc_name_kdp() takes its own locks and holding
 * an IPC space lock across it is how a diagnostic turns into a deadlock.
 */
#define OP2_SB_RING 8
/*
 * Must match OP2_RPMAP in sleh.c, which owns the arrays. Duplicated rather
 * than shared because these two files have no common header, exactly as
 * OP2_SB_RING already is (op2_probe.c:1126 and sleh.c:3183).
 */
#define OP2_RPMAP 64

/*
 * Name the kind of right an ipc_entry held.
 *
 * The difference matters for "why is there no reply": a SEND right to a live
 * port means the peer received something and owes an answer, a SEND_ONCE right
 * that is already spent means the send could not have been delivered at all,
 * and a DEAD_NAME means the receive right was gone before the send. Before
 * B167 the probe inferred this from the port object at dump time, which is
 * what produced the B164/B166 `sp=NOTASK` ambiguity.
 */
static const char *
op2_right_name(uint32_t t)
{
	switch (t) {
	case MACH_PORT_TYPE_SEND:
		return "SEND";
	case MACH_PORT_TYPE_SEND_ONCE:
		return "SEND_ONCE";
	case MACH_PORT_TYPE_RECEIVE:
		return "RECEIVE";
	case MACH_PORT_TYPE_PORT_SET:
		return "PORT_SET";
	case MACH_PORT_TYPE_DEAD_NAME:
		return "DEAD_NAME";
	default:
		return "?";
	}
}


static void
op2_dump_send_ring(task_t task, uint32_t reply_nm)
{
	extern volatile uint32_t op2_sb_ring_rmt[OP2_SB_RING];
	extern volatile uint32_t op2_sb_ring_loc[OP2_SB_RING];
	extern volatile uint32_t op2_sb_ring_id[OP2_SB_RING];
	extern volatile uint32_t op2_sb_ring_sz[OP2_SB_RING];
	extern volatile uint32_t op2_sb_ring_bits[OP2_SB_RING];
	extern volatile char op2_sb_ring_name[OP2_SB_RING][48];
	extern volatile char op2_sb_ring_dst[OP2_SB_RING][24];
	extern volatile uint32_t op2_sb_ring_pos, op2_sb_ring_seq;
	extern volatile uint32_t op2_sb_ring_isboot[OP2_SB_RING];

	ipc_port_t ports[OP2_SB_RING];
	uint32_t rmts[OP2_SB_RING], locs[OP2_SB_RING];
	uint32_t ids[OP2_SB_RING], szs[OP2_SB_RING], bits[OP2_SB_RING];
	char names[OP2_SB_RING][48];
	char dsts[OP2_SB_RING][24];
	uint32_t isboot[OP2_SB_RING];
	uint32_t seq = op2_sb_ring_seq;
	uint32_t pos = op2_sb_ring_pos;
	uint32_t start, cnt, i;

	if (seq == 0) {
		return;
	}
	cnt = (seq < OP2_SB_RING) ? seq : OP2_SB_RING;
	start = (seq < OP2_SB_RING) ? 0 : pos;
	if (start >= OP2_SB_RING) {
		start = 0;
	}
	for (i = 0; i < cnt; i++) {
		uint32_t k = (start + i) % OP2_SB_RING;

		rmts[i] = op2_sb_ring_rmt[k];
		locs[i] = op2_sb_ring_loc[k];
		ids[i] = op2_sb_ring_id[k];
		szs[i] = op2_sb_ring_sz[k];
		bits[i] = op2_sb_ring_bits[k];
		strlcpy(names[i], (const char *)op2_sb_ring_name[k],
		    sizeof(names[i]));
		strlcpy(dsts[i], (const char *)op2_sb_ring_dst[k],
		    sizeof(dsts[i]));
		isboot[i] = op2_sb_ring_isboot[k];
		ports[i] = IP_NULL;
	}

	is_read_lock(task->itk_space);
	for (i = 0; i < cnt; i++) {
		ipc_entry_t e;

		if (rmts[i] == 0 || rmts[i] == MACH_PORT_NULL) {
			continue;
		}
		e = ipc_entry_lookup(task->itk_space,
		    (mach_port_name_t)rmts[i]);
		if (e != IE_NULL && e->ie_object != IO_NULL) {
			ports[i] = (ipc_port_t)e->ie_object;
		}
	}
	is_read_unlock(task->itk_space);

	kprintf("OP2 SENDRING: n=%u oldest first\n", seq);
	for (i = 0; i < cnt; i++) {
		kprintf("OP2 SEND[%u]: rmt=%u loc=%u id=0x%x sz=%u bits=0x%x",
		    i, rmts[i], locs[i], ids[i], szs[i], bits[i]);
		if (names[i][0] != '\0') {
			kprintf(" name=%s", names[i]);
		}
		if (dsts[i][0] != '\0') {
			kprintf(" dstowner=[%s]", dsts[i]);
		}
		if (isboot[i]) {
			kprintf(" BOOT");
		}
		/*
		 * Mark the request whose reply is outstanding. This is the
		 * whole point of the dump: loc == the parked reply port's
		 * name means this send is the one the thread is waiting on,
		 * and its destination is the dependency.
		 *
		 * B165 is the cautionary case: SpringBoard was parked on
		 * reply port nm=4099 and no entry in the 8-slot ring carried
		 * loc=4099 at all, so nothing got marked. Absence of
		 * <=REPLY-WAIT means "the parked send predates the ring",
		 * NOT "the parked send was not to a port". Do not read an
		 * unmarked ring as evidence about the blocked call.
		 */
		if (reply_nm != 0 && locs[i] == reply_nm) {
			kprintf(" <=REPLY-WAIT");
		}
		kprintf("\n");
		op2_port_report("dst", 0, ports[i]);
	}

	/*
	 * The ring above only covers the last 8 sends. The request SpringBoard
	 * is actually parked on is usually far older than that, so print the
	 * dedicated slot too. Unlike the ring entries this is not a guess: it
	 * is the last send that carried a reply port, and a thread parked in
	 * mach_msg receive with a reply port outstanding is exactly what a
	 * synchronous XPC/MIG call looks like from the kernel side.
	 *
	 * "Last send that carried a reply port" is only the parked call if
	 * the thread stopped sending after it. B164 satisfied that by luck
	 * (its SBREQ loc == the parked port's nm == 3331, so <=REPLY-WAIT
	 * appeared and named a real dependency). B165 did not: SpringBoard
	 * kept doing notifyd round-trips after parking, so the slot held a
	 * notifyd request to a *live* peer (recv=1, q=0/6) and the parked
	 * port was never named. Treat a missing <=REPLY-WAIT on SBREQ as
	 * "this slot is stale", and cross-check the parked port's own nm
	 * against the ring before believing any attribution here.
	 */
	{
		extern volatile uint32_t op2_sb_req_rmt, op2_sb_req_loc,
		    op2_sb_req_id, op2_sb_req_sz, op2_sb_req_sendsz,
		    op2_sb_req_seq, op2_sb_req_status;
		extern volatile char op2_sb_req_dst[24];
		extern volatile uint64_t op2_sb_req_dstp;
		ipc_port_t rp = IP_NULL;

		if (op2_sb_req_seq == 0) {
			kprintf("OP2 SBREQ: none -- no request-style send seen\n");
			return;
		}
		is_read_lock(task->itk_space);
		if (op2_sb_req_rmt != 0) {
			ipc_entry_t e = ipc_entry_lookup(task->itk_space,
			    (mach_port_name_t)op2_sb_req_rmt);
			if (e != IE_NULL && e->ie_object != IO_NULL) {
				rp = (ipc_port_t)e->ie_object;
			}
		}
		is_read_unlock(task->itk_space);

		kprintf("OP2 SBREQ: n=%u rmt=%u loc=%u id=0x%x sz=%u sendsz=%u st=%u dstowner=[%s]%s\n",
		    op2_sb_req_seq, op2_sb_req_rmt, op2_sb_req_loc,
		    op2_sb_req_id, op2_sb_req_sz, op2_sb_req_sendsz,
		    op2_sb_req_status, (const char *)op2_sb_req_dst,
		    (reply_nm != 0 && op2_sb_req_loc == reply_nm) ?
		    " <=REPLY-WAIT" : "");

		/*
		 * st tells the whole story without needing the owner name:
		 *
		 *   1 live    -- the peer existed when SpringBoard sent, so the
		 *                reply is owed and the question is why it
		 *                never came
		 *   2 no name -- the send could not have succeeded at all
		 *   3 dead    -- the receive right was already gone; the send
		 *                returned MACH_SEND_INVALID_DEST and no reply
		 *                was ever going to arrive
		 *   4 dead    -- same, observed through the port rather than
		 *                the entry
		 *
		 * B151 printed an empty owner and could not distinguish these,
		 * which is the difference between "find the missing reply" and
		 * "the request never left".
		 */
		if (op2_sb_req_status == 1 && op2_sb_req_dstp != 0 &&
		    op2_kva_ok((uintptr_t)op2_sb_req_dstp)) {
			ipc_port_t pp = (ipc_port_t)(uintptr_t)op2_sb_req_dstp;

			kprintf("OP2 SBREQP: port=0x%llx active=%d q=%u/%u nm=%u sr=%u ms=%u recv=%d\n",
			    (unsigned long long)op2_sb_req_dstp,
			    io_active(&pp->ip_object) ? 1 : 0,
			    pp->ip_messages.imq_msgcount,
			    pp->ip_messages.imq_qlimit,
			    pp->ip_messages.imq_receiver_name,
			    pp->ip_sorights, pp->ip_mscount,
			    (pp->ip_receiver != IS_NULL &&
			    pp->ip_receiver->is_task != TASK_NULL) ? 1 : 0);
			rp = pp;
		}
		op2_port_report("req", 0, rp);

		/*
		 * B146 showed the destination of the unanswered request is a
		 * port with q=1/6, nm=0 and sp=NOTASK -- a queue holding one
		 * message that nobody will ever receive, owned by a task that
		 * no longer exists. That is the lost peer, but the owner name
		 * is gone with the task, so the request cannot be attributed
		 * from the port alone.
		 *
		 * The message itself is still in the queue, and a bootstrap
		 * lookup carries the service name as a string in its body.
		 * Reading it out of the stuck kmsg names the service without
		 * needing the owner -- which is the only place that
		 * information still exists.
		 *
		 * Deliberately no io_active() test. A dead port has its active
		 * bit cleared, so requiring it would skip exactly the case this
		 * is here for -- B147 did require it and printed nothing while
		 * the port report beside it said q=1/6.
		 */
		if (rp != IP_NULL && op2_kva_ok((uintptr_t)rp)) {
			ipc_kmsg_t head = ipc_kmsg_queue_first(
			    &rp->ip_messages.imq_messages);

			if (head != IKM_NULL && op2_kva_ok((uintptr_t)head)) {
				char nm2[48];
				char hx[3 * 32 + 1];
				uint32_t bsz = head->ikm_header->msgh_size;
				uint32_t n = (bsz > 24) ? (bsz - 24) : 0;
				uint32_t lim = (n < 32) ? n : 32;
				uint32_t k;

				nm2[0] = '\0';
				hx[0] = '\0';
				op2_kmsg_name(head, nm2, sizeof(nm2));
				/*
				 * B148 read this body and got an empty name out
				 * of 236 bytes that must contain one. The hex
				 * rides on the same line rather than in a block
				 * of its own, because a separate line can be
				 * lost (or, worse, silently not compiled) and
				 * then the absence is ambiguous. The body is
				 * kernel memory and bounded by msgh_size.
				 */
				if (lim > 0) {
					static const char hexd[] = "0123456789abcdef";
					const uint8_t *b =
					    (const uint8_t *)head->ikm_header + 24;

					for (k = 0; k < lim; k++) {
						hx[k * 3] = hexd[(b[k] >> 4) & 0xf];
						hx[k * 3 + 1] = hexd[b[k] & 0xf];
						hx[k * 3 + 2] = (k == lim - 1) ? '\0' : ' ';
					}
					if (lim > 0) {
						hx[lim * 3 - 1] = '\0';
					}
				}
				kprintf("OP2 SBREQQ: id=0x%x sz=%u n=%u name=%s hx=%s\n",
				    head->ikm_header->msgh_id, bsz, n, nm2, hx);
			}
		}
	}

	/*
	 * Resolve the reply port the thread is actually parked on.
	 *
	 * Everything above is a guess about *which* send is the parked one:
	 * the ring only holds 8 entries, and the single "last request" slot
	 * is only correct if the thread stopped sending after it parked. B164
	 * satisfied that by luck; B165 did not, and the slot had already been
	 * replaced by a healthy notifyd call.
	 *
	 * reply_nm is not a guess. It is imq_receiver_name of the port the
	 * thread is blocked receiving on, so look *that* up in the map
	 * instead of asking which send came last.
	 *
	 * `body=` is explicitly labelled as a body scan, not a service name:
	 * the string in an XPC body is not the lookup argument, and reading
	 * it as one is what produced B164's wrong AttentionAwareness
	 * attribution. It is here because it is the only name available, not
	 * because it is trustworthy.
	 */
	{
		extern volatile uint32_t op2_rp_loc[OP2_RPMAP];
		extern volatile uint32_t op2_rp_id[OP2_RPMAP];
		extern volatile uint32_t op2_rp_status[OP2_RPMAP];
		extern volatile uint32_t op2_rp_seq[OP2_RPMAP];
		extern volatile char op2_rp_dst[OP2_RPMAP][24];
		extern volatile char op2_rp_body[OP2_RPMAP][48];
		extern volatile uint32_t op2_rp_bits[OP2_RPMAP];
		extern volatile uint32_t op2_rp_sor[OP2_RPMAP];
		extern volatile uint32_t op2_rp_ms[OP2_RPMAP];
		extern volatile uint32_t op2_rp_q[OP2_RPMAP];
		extern volatile uint32_t op2_rp_ql[OP2_RPMAP];
		extern volatile uint32_t op2_rp_rnm[OP2_RPMAP];
		extern volatile uint64_t op2_rp_dstp[OP2_RPMAP];
		extern volatile uint32_t op2_rp_total, op2_rp_coll;

		if (reply_nm != 0) {
			uint32_t k = reply_nm % OP2_RPMAP;

			kprintf("OP2 RPMAP: nm=%u slot=%u total=%u coll=%u",
			    reply_nm, k, op2_rp_total, op2_rp_coll);
			if (op2_rp_loc[k] == reply_nm) {
				kprintf(" HIT seq=%u id=0x%x st=%u dstowner=[%s] body=%s\n",
				    op2_rp_seq[k], op2_rp_id[k],
				    op2_rp_status[k],
				    (const char *)op2_rp_dst[k],
				    (const char *)op2_rp_body[k]);
				/*
				 * The right SpringBoard held and the
				 * destination's counters, all sampled at
				 * send time. This is the line that decides
				 * whether "no reply" means "the peer was
				 * never reachable" (DEAD_NAME, or SEND_ONCE
				 * already consumed) or "the peer had it and
				 * did not answer" (SEND, mscount advanced,
				 * queue empty). It replaces reading the port
				 * at dump time, which B166 showed can land
				 * on recycled memory.
				 */
				kprintf("OP2 RPMAP: HIT right=%s(0x%x) sor=%u ms=%u q=%u/%u rnm=%u\n",
				    op2_right_name(op2_rp_bits[k]),
				    op2_rp_bits[k], op2_rp_sor[k],
				    op2_rp_ms[k], op2_rp_q[k], op2_rp_ql[k],
				    op2_rp_rnm[k]);
				/*
				 * rnm= is launchd's name for the port
				 * SpringBoard sent to -- the port nobody
				 * answered from. When the port is in limbo
				 * that name is gone, so fall back to the
				 * object address, which the bootstrap hook
				 * keys its name table on.
				 */
				{
					const char *sv =
					    op2_bs_svc(op2_rp_rnm[k]);

					if (sv == NULL) {
						sv = op2_bs_svc_ptr(
						    op2_rp_dstp[k]);
					}
					kprintf("OP2 RPMAP: SENTTO rnm=%u "
					    "dstp=0x%llx svc=%s\n",
					    op2_rp_rnm[k],
					    (unsigned long long)op2_rp_dstp[k],
					    (sv != NULL) ? sv :
					    "<unresolved>");
					/*
					 * The name looked up on this reply
					 * port. If the parked call has a
					 * lookup here, the service it is
					 * stuck on is named outright.
					 */
					{
						const char *lk =
						    op2_bs_lookup(reply_nm);

						kprintf("OP2 RPMAP: LOOKUP "
						    "loc=%u svc=%s\n",
						    reply_nm,
						    (lk != NULL) ? lk :
						    "<none>");
					}
				}
			} else if (op2_rp_loc[k] == 0) {
				kprintf(" MISS empty (never sent on this port)\n");
			} else {
				kprintf(" MISS evicted by loc=%u\n",
				    op2_rp_loc[k]);
			}
		}
	}
}

static void
op2_dump_one_task(task_t task)
{
	char comm[32];
	thread_t grabbed[OP2_DUMP_MAX_THREADS];
	uint64_t ids[OP2_DUMP_MAX_THREADS];
	/*
	 * backboardd's image list is task-level, so dump it once per boot
	 * rather than once per sample -- the ring has to hold four samples.
	 */
	static int bb_imgs_done;
	uint64_t evs[OP2_DUMP_MAX_THREADS];
	uint64_t wqs[OP2_DUMP_MAX_THREADS];
	ast_t whys[OP2_DUMP_MAX_THREADS];
	int sts[OP2_DUMP_MAX_THREADS];
	int wrs[OP2_DUMP_MAX_THREADS];
	int n = 0;
	int total;
	thread_t th;
	int pid;

	proc_name_kdp(task, comm, sizeof(comm));
	pid = proc_pid_kdp(task);

	if (pid == 1) {
		uint32_t sl = 0;
		int pstat = 0, pflag = 0;
		extern int op2_proc_sigstate(int, uint32_t *, int *, int *);

		if (op2_proc_sigstate(pid, &sl, &pstat, &pflag) == 0) {
			kprintf("OP2 SIG: pid=1 pending=0x%x stat=%d flag=0x%x\n",
			    sl, pstat, pflag);
		}
	}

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
		sts[n] = th->state;
		wrs[n] = th->wait_result;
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
		uint64_t pc = 0, x0 = 0, lr = 0, mopt = 0;
		long long x16 = 0;

		if (machine_thread_get_state(grabbed[i], ARM_THREAD_STATE64,
		    (thread_state_t)&st, &cnt) == KERN_SUCCESS &&
		    !(st.pc == 0 && st.sp == 0 && st.lr == 0)) {
			pc = st.pc;
			x0 = st.x[0];
			lr = st.lr;
			x16 = (long long)st.x[16];
			/* mach_msg_trap(msg, option, send_size, rcv_size,
			 * rcv_name, timeout, notify) -- x1 is the option word.
			 * MACH_SEND_MSG=1, MACH_RCV_MSG=2. This separates "the
			 * send is blocked" from "the send completed and it is
			 * waiting for a reply", which need different fixes. */
			mopt = st.x[1];
		}

		char msgbuf[384];
		msgbuf[0] = '\0';
		if (x16 == -31) {       /* mach_msg_trap: x0 is the message */
			uint32_t mb = 0, ms = 0, mrem = 0, mloc = 0;
			int32_t mid = 0;

			if (op2_read_msg_hdr(task->map, x0, &mb, &ms, &mid,
			    &mrem, &mloc)) {
				/*
				 * Resolve the destination name in the sender's
				 * IPC space. dst is the ipc_port the message is
				 * addressed to; rcv is the space holding its
				 * receive right. Comparing rcv against launchd's
				 * space says whether these messages are actually
				 * going to launchd or into a void.
				 */
				uint64_t dst = 0, rcv = 0;
				uint32_t qd = 0, ql = 0;
				uint64_t ps = 0;
				int wt = 0, kl = 0;
				/*
				 * The reply port matters as much as the
				 * destination. With SND|RCV in one call, XNU
				 * sends and then parks the thread on the reply
				 * port's queue. A destination queue of 0 with no
				 * sender waiting on imq_wait_queue only makes
				 * sense if the send finished and the thread is
				 * now on the reply port -- so print that queue
				 * too, and the two together say which half of
				 * the call is stuck.
				 */
				uint32_t lq = 0, lql = 0;
				int lwt = 0;
				uint64_t dwq = 0, rwq = 0;
				/*
				 * msgcount is not the whole story for a sync-IPC
				 * message. A kmsg sent with MACH_SEND_SYNC_OVERRIDE
				 * can be handed to the port's turnstile rather than
				 * counted in the queue, so msgcount reads 0 while a
				 * message is genuinely in flight. The linked-list head
				 * and the inheritor bit distinguish the two cases:
				 *   ml=1            a kmsg is really queued
				 *   inh=1           the port has a turnstile inheritor,
				 *                   i.e. a message is being pushed
				 *                   through the sync channel
				 */
				int ml = 0, inh = 0;

				is_read_lock(task->itk_space);
				ipc_entry_t e = ipc_entry_lookup(task->itk_space,
				    (mach_port_name_t)mrem);
				if (e != IE_NULL && e->ie_object != IO_NULL) {
					ipc_port_t pp = (ipc_port_t)e->ie_object;
					dst = (uint64_t)(uintptr_t)pp;
					rcv = (uint64_t)(uintptr_t)pp->ip_receiver;
					/*
					 * Queue depth and linkage decide between
					 * "never delivered" and "delivered but the
					 * receiver is never woken". A full queue with
					 * no waiter and no pset linkage means the
					 * message is stranded: ip_in_pset is what
					 * makes an EVFILT_MACHPORT knote fire, so a
					 * zero here is exactly the shape of a
					 * receiver that can never be woken.
					 */
					qd = pp->ip_messages.imq_msgcount;
					ql = pp->ip_messages.imq_qlimit;
					ps = pp->ip_in_pset;
					dwq = (uint64_t)(uintptr_t)&pp->ip_messages.
					    imq_wait_queue;
					ml = (pp->ip_messages.imq_messages.
					    ikmq_base != 0) ? 1 : 0;
					inh = IMQ_KLIST_VALID(&pp->ip_messages) ? 0 : 1;
					wt = waitq_empty(
					    &pp->ip_messages.imq_wait_queue) ? 0 : 1;
					/*
					 * A port-style EVFILT_MACHPORT knote is the
					 * only thing that can wake a kqueue waiter
					 * here (ipc_mqueue_send calls KNOTE on
					 * imq_klist when no receiver thread is
					 * waiting). An empty klist means there is no
					 * knote and therefore nothing to wake --
					 * the messages would sit in the queue
					 * forever with the senders blocked.
					 */
					if (IMQ_KLIST_VALID(&pp->ip_messages) &&
					    !SLIST_EMPTY(&pp->ip_messages.imq_klist)) {
						kl = 1;
					}
				}
				if (mloc != 0) {
					ipc_entry_t le = ipc_entry_lookup(
					    task->itk_space,
					    (mach_port_name_t)mloc);
					if (le != IE_NULL && le->ie_object != IO_NULL) {
						ipc_port_t lp =
						    (ipc_port_t)le->ie_object;
						lq = lp->ip_messages.imq_msgcount;
						lql = lp->ip_messages.imq_qlimit;
						rwq = (uint64_t)(uintptr_t)&lp->
						    ip_messages.imq_wait_queue;
						lwt = waitq_empty(&lp->ip_messages.
						    imq_wait_queue) ? 0 : 1;
					}
				}
				is_read_unlock(task->itk_space);

				snprintf(msgbuf, sizeof(msgbuf),
				    " msg{id=%d sz=%u mb=0x%x n=%u dst=0x%llx rcv=0x%llx q=%u/%u ml=%d inh=%d ps=%llu wt=%d kl=%d dwq=0x%llx rp=%u q=%u/%u wt=%d rwq=0x%llx}",
				    mid, ms, mb, mrem,
				    (unsigned long long)dst,
				    (unsigned long long)rcv,
				    qd, ql, ml, inh, (unsigned long long)ps, wt, kl,
				    (unsigned long long)dwq,
				    mloc, lq, lql, lwt,
				    (unsigned long long)rwq);

				/*
				 * Name the daemon. The job label rides in the
				 * message body, so this is the difference
				 * between "something is stuck" and "notifyd
				 * never started".
				 */
				if (ms > 24 && ms <= 1024) {
					op2_dump_msg_strings(task->map, x0 + 24,
					    ms - 24);
				}
			}
		}

		/*
		 * Spell the option word out in the line itself so one boot
		 * answers the question without cross-referencing the
		 * mach_msg header. MACH_SEND_MSG=1, MACH_RCV_MSG=2.
		 * "SND" alone on an empty queue is a resource stall;
		 * "SND+RCV" on an empty queue is a reply that never comes.
		 */
		char optbuf[24];
		if (mopt & 0x3) {
			snprintf(optbuf, sizeof(optbuf), "(%s%s%s)",
			    (mopt & 0x1) ? "SND" : "",
			    ((mopt & 0x1) && (mopt & 0x2)) ? "+" : "",
			    (mopt & 0x2) ? "RCV" : "");
		} else {
			optbuf[0] = '\0';
		}

		kprintf("OP2 TASK: pid=%d %s n=%d T%d pc=0x%llx lr=0x%llx x16=%lld x0=0x%llx mopt=0x%llx%s ev=0x%llx wq=0x%llx why=%d st=0x%x wr=%d bs=0x%llx sp=0x%llx%s\n",
		    pid, comm, total, i,
		    (unsigned long long)pc, (unsigned long long)lr, x16,
		    (unsigned long long)x0,
		    (unsigned long long)mopt, optbuf,
		    (unsigned long long)evs[i],
		    (unsigned long long)wqs[i],
		    (int)whys[i],
		    sts[i], wrs[i],
		    (unsigned long long)(uintptr_t)task->itk_bootstrap,
		    (unsigned long long)(uintptr_t)task->itk_space,
		    msgbuf);
		/*
		 * The user stack is worth printing for SpringBoard whatever
		 * state it is in, not only when it is in mach_msg_trap: B163
		 * left it with 2 threads and no log output at all, so "where
		 * in userland" is the open question, and a thread that is not
		 * blocked in a syscall is a different answer, not a boring one.
		 *
		 * The image list is task-level (task->all_image_info_addr), not
		 * per-thread, so print it once. Doing it per thread duplicated
		 * the whole list for every SpringBoard thread -- two copies at
		 * n=2 -- out of a 256 KiB ring that has to also hold the
		 * backtrace and the census.
		 */
		if (strcmp(comm, "SpringBoard") == 0) {
			if (i == 0) {
				op2_dump_images(task, i);
			}
			op2_dump_ustack(task, grabbed[i], i);
		}
		/*
		 * backboardd, but only threads that are NOT idle in mach_msg.
		 *
		 * B164 and B165 both show exactly one backboardd thread parked
		 * in ulock_wait (x16=515) instead of a receive, at the same
		 * static address 0x180a639d4 in both boots -- only its thread
		 * index moves (T2 then T7). Everything else in the process is
		 * an ordinary mach_msg RCV thread and MSGCNT keeps advancing,
		 * so this single thread is the only candidate for "backboardd
		 * is up but not answering". Where it is in userland is the
		 * question the plist probe could not answer. Filtering on x16
		 * keeps this to one backtrace instead of fifteen, and the image
		 * list is dumped once so the frames resolve against backboardd
		 * itself rather than only the shared cache.
		 */
		if (strcmp(comm, "backboardd") == 0 && x16 != -31) {
			if (!bb_imgs_done) {
				op2_dump_images(task, i);
				bb_imgs_done = 1;
			}
			op2_dump_ustack(task, grabbed[i], i);
		}
		if (pid == 1 && (sts[i] & 0x4)) {       /* TH_RUN */
			op2_dump_kstack(grabbed[i], i);
		} else if (strcmp(comm, "SpringBoard") == 0 && x16 == -31) {
			/*
			 * A blocked thread's kernel stack still holds the frames
			 * of the call that blocked it, which is the only thing
			 * that distinguishes "waiting for a reply" from "blocked
			 * inside ipc_kmsg_copyin / a port mutex". xpcproxy parks
			 * in mach_msg_trap and never moves, so its stack names
			 * the function that will not return.
			 */
			op2_dump_kstack(grabbed[i], i);
			if (strcmp(comm, "SpringBoard") == 0) {
				uint32_t rnm = op2_dump_port_owner(wqs[i]);
				op2_dump_send_ring(task, rnm);
			}
		}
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
		/*
		 * Only the processes whose state is actually being tracked.
		 * Dumping all 60+ tasks cost ~390 lines (~78 KB) per boot,
		 * 30% of the 256 KiB circular ring, and pushed the window's
		 * start forward past SpringBoard's early Mach traffic --
		 * which is exactly the evidence we now need (B118/B121 lost
		 * it while B117/B119 caught it, purely on ring budget).
		 */
		char nm[24] = {0};
		proc_name_kdp(refs[i], nm, sizeof(nm));
		if (strcmp(nm, "SpringBoard") == 0 ||
		    strcmp(nm, "backboardd") == 0 ||
		    strcmp(nm, "launchd") == 0) {
			op2_dump_one_task(refs[i]);
		}
		task_deallocate(refs[i]);
	}
	kprintf("OP2 TASKDUMP: end\n");
	op2_progress_suppress--;
}

/*
 * Run queue depth for the boot processor.
 *
 * A thread can be runnable and still not run if it is sitting on the
 * processor-set run queue instead of a processor run queue: the pset runq is
 * only drained when a processor pulls from it. If pset_runq is non-zero while
 * the processor is PROCESSOR_IDLE with an empty runq, that is the whole bug --
 * and it is invisible from thread state alone.
 */
static void
op2_dump_runqs(int32_t elapsed)
{
	processor_t p = master_processor;
	processor_set_t ps;

	if (p == PROCESSOR_NULL) {
		return;
	}
	ps = processor_pset(p);
	op2_progress_suppress++;
	/*
	 * In traditional_with_pset_runqueue mode sched_runq() is the pset
	 * runq, so processor->runq is unused and always 0. The interesting
	 * numbers are the pset runq count, its highq/bitmap (which say whether
	 * the queue is genuinely non-empty or the count has leaked), and the
	 * two bound counts that sched_*_processor_queue_empty() subtracts.
	 */
	kprintf("OP2 RQ: t=%ds cpu=%d pstate=%d runq=%d pset_runq=%d highq=%d bm=0x%llx pb=%d rb=%d\n",
	    elapsed, p->cpu_id, p->state, p->runq.count,
	    ps ? ps->pset_runq.count : -1,
	    ps ? ps->pset_runq.highq : -1,
	    ps ? (unsigned long long)ps->pset_runq.bitmap[0] : 0ULL,
	    ps ? ps->pset_runq_bound_count : -1,
	    p->runq_bound_count);

	/*
	 * Per-processor state. "A runnable thread sits on the pset run queue
	 * while a CPU idles" is only explicable through these fields: state
	 * says whether the CPU believes it is idle, and active/next say what
	 * it believes it is (about to be) running. If next_thread is the
	 * stranded thread, the dispatch handoff never completed; if
	 * active_thread is the idle thread while state is PROCESSOR_RUNNING,
	 * the state machine is inconsistent.
	 */
	for (int c = 0; c < MAX_SCHED_CPUS; c++) {
		processor_t q = processor_array[c];

		if (q == PROCESSOR_NULL || processor_pset(q) != ps) {
			continue;
		}
		kprintf("OP2 P%d: state=%d pri=%d act=%d nxt=%d idle=%d\n",
		    q->cpu_id, q->state, q->current_pri,
		    (q->active_thread != THREAD_NULL) ?
		    q->active_thread->thread_id : -1,
		    (q->next_thread != THREAD_NULL) ?
		    q->next_thread->thread_id : -1,
		    (q->idle_thread != THREAD_NULL) ?
		    q->idle_thread->thread_id : -1);
	}
	op2_progress_suppress--;

	/*
	 * Kernel memory headroom. xpcproxy sits blocked in mach_msg_trap with a
	 * destination port that is empty (q=0/128), which a full queue cannot
	 * explain. ipc_kmsg_alloc() waits for free pages, so on a 768 MB device
	 * an exhausted free list would block the send indefinitely with the
	 * queue looking healthy -- exactly the observed shape. The OnePlus 2
	 * reference has 3 GB and would never show it.
	 */
	{
		extern unsigned int vm_page_free_count;
		extern unsigned int vm_page_speculative_count;
		extern unsigned int vm_page_wire_count;

		kprintf("OP2 MEM: t=%ds free=%u spec=%u wire=%u\n", elapsed,
		    vm_page_free_count, vm_page_speculative_count,
		    vm_page_wire_count);
	}
}

/*
 * Per-task IPC counters, sampled once per dump.
 *
 * The per-port watch above answers "was *this* queue drained". This answers
 * the simpler, upstream question: is the task dequeuing anything at all?
 *
 * No new hook is needed for it. ipc_mqueue.c already does
 * `current_task()->messages_received++` inside ipc_mqueue_select_on_thread()
 * -- the same dequeue funnel a receipt counter would have to use -- and
 * `messages_sent++` in ipc_mqueue_send(). Both are exact, both are free.
 *
 * Printing the delta rather than the absolute matters: launchd has sent and
 * received thousands of messages by t=80 s, so the absolute number cannot
 * distinguish "still working" from "froze at t=40". A zero delta over a 60 s
 * window is unambiguous.
 */
#define OP2_MSGCNT_MAX 4

static struct {
	int32_t  pid;
	int32_t  sent;
	int32_t  recv;
} op2_msgcnt[OP2_MSGCNT_MAX];
static int op2_msgcnt_n;

static void
op2_msgcounters(int32_t elapsed)
{
	task_t t;
	task_t refs[OP2_DUMP_MAX_TASKS];
	char names[OP2_DUMP_MAX_TASKS][24];
	int pids[OP2_DUMP_MAX_TASKS];
	int n = 0, i, j;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (n >= OP2_DUMP_MAX_TASKS) {
			break;
		}
		if (!t->active || t->bsd_info == NULL || task_is_a_corpse(t)) {
			continue;
		}
		task_reference(t);
		refs[n] = t;
		pids[n] = proc_pid_kdp(t);
		names[n][0] = '\0';
		n++;
	}
	lck_mtx_unlock(&tasks_threads_lock);

	op2_progress_suppress++;
	for (i = 0; i < n; i++) {
		proc_name_kdp(refs[i], names[i], sizeof(names[i]));
		if (pids[i] != 1 && strcmp(names[i], "SpringBoard") != 0 &&
		    strcmp(names[i], "backboardd") != 0) {
			task_deallocate(refs[i]);
			continue;
		}
		/*
		 * Match by pid, not by name: a process that exited and was
		 * replaced would otherwise inherit its predecessor's counters
		 * and show a bogus delta.
		 */
		for (j = 0; j < op2_msgcnt_n; j++) {
			if (op2_msgcnt[j].pid == pids[i]) {
				break;
			}
		}
		if (j == op2_msgcnt_n) {
			if (op2_msgcnt_n >= OP2_MSGCNT_MAX) {
				task_deallocate(refs[i]);
				continue;
			}
			op2_msgcnt[j].pid = pids[i];
			op2_msgcnt[j].sent = refs[i]->messages_sent;
			op2_msgcnt[j].recv = refs[i]->messages_received;
			op2_msgcnt_n++;
			kprintf("OP2 MSGCNT: t=%ds pid=%d %s sent=%d recv=%d "
			    "(baseline)\n", elapsed, pids[i], names[i],
			    op2_msgcnt[j].sent, op2_msgcnt[j].recv);
			task_deallocate(refs[i]);
			continue;
		}
		kprintf("OP2 MSGCNT: t=%ds pid=%d %s sent=%d(+%d) "
		    "recv=%d(+%d)\n", elapsed, pids[i], names[i],
		    refs[i]->messages_sent,
		    refs[i]->messages_sent - op2_msgcnt[j].sent,
		    refs[i]->messages_received,
		    refs[i]->messages_received - op2_msgcnt[j].recv);
		op2_msgcnt[j].sent = refs[i]->messages_sent;
		op2_msgcnt[j].recv = refs[i]->messages_received;
		task_deallocate(refs[i]);
	}
	op2_progress_suppress--;
}

/*
 * Where did the last window's CPU actually go?
 *
 * The open question is why the Home Screen takes ~400 s. The eMMC read rate
 * plateaus around t=340 s while the UI appears after t=400 s, so the tail is
 * not I/O -- but "not I/O" is a negative. It does not say what the time IS,
 * and the three plausible answers (a CPU hog, a lot of small processes each
 * doing a little, or a genuinely idle system waiting on a timeout) call for
 * completely different fixes. This prints the positive answer: CPU time
 * consumed per task *in the last window*, and the total as a fraction of the
 * CPUs available.
 *
 * The counter is task_ledgers.cpu_time, in nanoseconds. It is the only CPU
 * accounting that is actually maintained in this XNU. The obvious BSD fields
 * are all dead here and would each read a flat zero while looking healthy:
 *
 *   p_uticks / p_sticks / p_iticks  declared, but written nowhere in the tree
 *   p_pctcpu                        only ever copied by kern_sysctl.c
 *   total_user_time                 "terminated threads only" per task.h
 *
 * Delta, not absolute. SpringBoard has burned seconds of CPU by t=200 s, so
 * an absolute number cannot separate "working now" from "finished at t=120
 * and has been blocked since". A zero delta across a 60 s window cannot be
 * misread.
 *
 * Locking: references are taken under tasks_threads_lock, the ledgers are
 * read after releasing it, because ledger_get_entry_info() takes the ledger's
 * own lock. Same order as op2_msgcounters() above -- nothing inspects a task
 * while holding the task-list lock.
 */
#define OP2_CPUTOP_SLOTS 64
#define OP2_CPUTOP_SHOW  6

static struct {
	int32_t  pid;
	uint64_t ns;
} op2_cputop_prev[OP2_CPUTOP_SLOTS];
static int      op2_cputop_prev_n;
static int32_t  op2_cputop_last_t;

static void
op2_cputop(int32_t elapsed)
{
	task_t t;
	task_t refs[OP2_DUMP_MAX_TASKS];
	int32_t pids[OP2_DUMP_MAX_TASKS];
	uint64_t delta[OP2_DUMP_MAX_TASKS];
	uint64_t nowv[OP2_DUMP_MAX_TASKS];
	int order[OP2_DUMP_MAX_TASKS];
	int n = 0, i, j, k, m, best;
	uint64_t total = 0;
	int32_t window = elapsed - op2_cputop_last_t;
	/*
	 * On the very first pass every task is new, so every delta is zero.
	 * Printing "0 ms of 60000 ms avail (0%)" would be a lie that reads as
	 * "the system is idle"; say plainly that this pass only baselines.
	 */
	int baseline = (op2_cputop_prev_n == 0);

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (n >= OP2_DUMP_MAX_TASKS) {
			break;
		}
		if (!t->active || t->bsd_info == NULL || task_is_a_corpse(t)) {
			continue;
		}
		task_reference(t);
		refs[n] = t;
		pids[n] = proc_pid_kdp(t);
		n++;
	}
	lck_mtx_unlock(&tasks_threads_lock);

	op2_progress_suppress++;
	for (i = 0; i < n; i++) {
		struct ledger_entry_info lei;
		uint64_t now = 0;

		/*
		 * ledger_get_entry_info() returns void and leaves the struct
		 * untouched when the entry index is out of range -- and the
		 * index is -1 until task_ledger_template_init() runs. Zero it
		 * first and check the index, or an early probe reads
		 * uninitialised stack and reports it as CPU time.
		 */
		memset(&lei, 0, sizeof(lei));
		if (LEDGER_VALID(refs[i]->ledger) &&
		    task_ledgers.cpu_time >= 0) {
			ledger_get_entry_info(refs[i]->ledger,
			    task_ledgers.cpu_time, &lei);
			if (lei.lei_balance > 0) {
				now = (uint64_t)lei.lei_balance;
			}
		}

		/*
		 * Match by pid, never by name or slot: a recycled pid must not
		 * inherit its predecessor's balance, which would show either a
		 * huge bogus delta or a negative one.
		 */
		for (j = 0; j < op2_cputop_prev_n; j++) {
			if (op2_cputop_prev[j].pid == pids[i]) {
				break;
			}
		}
		if (j < op2_cputop_prev_n && now >= op2_cputop_prev[j].ns) {
			delta[i] = now - op2_cputop_prev[j].ns;
		} else {
			delta[i] = 0;
		}
		total += delta[i];

		if (j < op2_cputop_prev_n) {
			op2_cputop_prev[j].ns = now;
		} else if (op2_cputop_prev_n < OP2_CPUTOP_SLOTS) {
			op2_cputop_prev[op2_cputop_prev_n].pid = pids[i];
			op2_cputop_prev[op2_cputop_prev_n].ns = now;
			op2_cputop_prev_n++;
		}
		nowv[i] = now;
		order[i] = i;
	}

	/*
	 * Partial selection sort: only the top OP2_CPUTOP_SHOW positions need
	 * to be in order, and n is at most 64, so this is cheaper and shorter
	 * than a full sort.
	 */
	for (m = 0; m < OP2_CPUTOP_SHOW && m < n; m++) {
		best = m;
		for (k = m + 1; k < n; k++) {
			if (delta[order[k]] > delta[order[best]]) {
				best = k;
			}
		}
		j = order[m];
		order[m] = order[best];
		order[best] = j;
		if (delta[order[m]] == 0) {
			break;
		}
	}
	if (m > n) {
		m = n;
	}

	/*
	 * The headline. window * processor_count is the CPU-time that existed
	 * to be spent; total is what was actually spent. If this sits near
	 * 100% the boot is compute-bound and the fix is to make something
	 * cheaper. If it sits low, nothing is busy and the delay is a wait,
	 * which is a completely different bug -- and one that a "CPU-bound"
	 * assumption would hide indefinitely.
	 */
	if (window > 0) {
		uint64_t avail = (uint64_t)window * 1000000000ULL *
		    (processor_count ? processor_count : 1);
		kprintf("OP2 CPU: t=%ds total=%llu ms of %llu ms avail "
		    "(%llu%% of %u cpu) tasks=%d%s\n", elapsed,
		    total / 1000000ULL, avail / 1000000ULL,
		    avail ? (total * 100ULL) / avail : 0,
		    processor_count, n, baseline ? " [baseline]" : "");
	}
	for (i = 0; i < m; i++) {
		char nm[24];
		int idx = order[i];

		proc_name_kdp(refs[idx], nm, sizeof(nm));
		kprintf("OP2 CPU:   %-20s pid=%-4d %llu ms\n", nm, pids[idx],
		    delta[idx] / 1000000ULL);
	}

	/*
	 * Cumulative, since boot -- and this is the half that survives the
	 * ramoops ring.
	 *
	 * The ring is circular and keeps only its tail: at op2_maxboot=900 it
	 * holds roughly the last 130 s, so the per-window lines from the part
	 * of the boot that actually matters (the handover at t~110 and the
	 * Home Screen at t~400) have long since been overwritten by the time
	 * anything can read them. A single surviving sample of the *delta*
	 * form says nothing about where the missing four minutes went.
	 *
	 * The ledger is monotonic, so the absolute figure at t=890 still
	 * accounts for every microsecond since the task was created. That
	 * makes one late sample sufficient: it answers "what did this boot
	 * spend its CPU on" without needing to have observed the middle of
	 * the boot at all.
	 *
	 * Printed on every sample rather than once, because "once" is exactly
	 * the mistake that lost the earlier diagnostic: a line printed at
	 * t=150 does not exist at t=300.
	 */
	for (i = 0; i < n; i++) {
		order[i] = i;
	}
	for (m = 0; m < OP2_CPUTOP_SHOW && m < n; m++) {
		best = m;
		for (k = m + 1; k < n; k++) {
			if (nowv[order[k]] > nowv[order[best]]) {
				best = k;
			}
		}
		j = order[m];
		order[m] = order[best];
		order[best] = j;
		if (nowv[order[m]] == 0) {
			break;
		}
	}
	if (m > n) {
		m = n;
	}
	for (i = 0; i < m; i++) {
		char nm[24];
		int idx = order[i];

		proc_name_kdp(refs[idx], nm, sizeof(nm));
		kprintf("OP2 CPUTOT: %-20s pid=%-4d %llu ms since boot\n",
		    nm, pids[idx], nowv[idx] / 1000000ULL);
	}
	op2_progress_suppress--;
	op2_cputop_last_t = elapsed;

	for (i = 0; i < n; i++) {
		task_deallocate(refs[i]);
	}
}

/*
 * How much of a task's IPC is unreachable right now -- as a time series.
 *
 * The per-port watch answers "is *this* queue dead". This answers "is the
 * system making progress", and it is the only instrument here that can
 * distinguish the two hypotheses left standing:
 *
 *   slow   the queues that are undrained now get drained later, so the
 *          deadend count falls over successive samples
 *   stuck  the deadend count is flat, and the same queues rot forever
 *
 * B141 caught exactly one queue crossing from undrained to drained inside a
 * single 60 s window, which is why "slow" cannot be dismissed: the boot was
 * capped at 210 s and captured for 175 s, so the experiment may simply have
 * ended before the system finished. A state dump cannot tell you that. A
 * falling counter can.
 *
 * deadend is defined narrowly and deliberately: a receive port holding at
 * least one message, with no knote, no waiting thread, and no portset
 * membership. That is the set for which no wakeup mechanism exists at all,
 * so a message there can only leave by someone polling the port later.
 * A queue that merely has no knote *yet* is not deadend if a thread waits.
 *
 * "no waiting thread" used to be read off waitq_empty(&imq_wait_queue), which
 * is structurally always true for a port and therefore made the whole
 * deadend definition vacuous. See the note on the waitq collection below.
 */
#define OP2_TREND_MAX 16
#define OP2_CENSUS_MAX_THREADS 64
/*
 * b478: three census slots, not two -- launchd, backboardd, SpringBoard.
 *
 * The dimension was 2 and the callers used slots 0 and 1, so adding the third
 * census would have written op2_trend[2][k] past the end of a 2-row array.
 * The bound and the callers have to move together.
 */
#define OP2_CENSUS_SLOTS 3
static int32_t op2_trend[OP2_CENSUS_SLOTS][OP2_TREND_MAX];
static int op2_trend_n[OP2_CENSUS_SLOTS];

static void
op2_port_census(int pid, const char *label, int32_t elapsed, int slot)
{
	task_t t = TASK_NULL;
	task_t scan;
	ipc_space_t is;
	ipc_entry_num_t i;
	uint32_t nrecv = 0, nkl = 0, nwt = 0, nq = 0, ndead = 0;
	struct waitq *twq[OP2_CENSUS_MAX_THREADS];
	int ntwq = 0;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, scan, task_t, tasks) {
		if (!scan->active || scan->bsd_info == NULL ||
		    task_is_a_corpse(scan)) {
			continue;
		}
		if (proc_pid_kdp(scan) == pid) {
			task_reference(scan);
			t = scan;
			break;
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);

	if (t == TASK_NULL) {
		return;
	}
	is = t->itk_space;
	if (is == IS_NULL || !op2_kva_ok((uintptr_t)is)) {
		task_deallocate(t);
		return;
	}

	/*
	 * Collect the task's thread wait queues BEFORE taking the space lock.
	 *
	 * waitq_empty(&pp->ip_messages.imq_wait_queue) is the wrong question
	 * for a port. The mqueue is initialised SYNC_POLICY_PORT, so
	 * waitq_get_safeq() redirects every waiter to the receive turnstile's
	 * priority queue (or to the global eventq when no turnstile exists),
	 * and waitq_assert_wait64_locked() enqueues on that safeq. The port's
	 * own waitq_queue therefore stays empty no matter how many threads are
	 * parked on it: B163 printed wt=0 at every sample while T0 was
	 * demonstrably blocked in mach_msg_trap on that very port.
	 *
	 * thread->waitq still names the *original* waitq (this is the same
	 * invariant op2_dump_port_owner relies on), so a membership test
	 * against it is correct, needs no turnstile locking, and does not
	 * nest task_lock inside the IPC space lock.
	 */
	task_lock(t);
	{
		thread_t th;

		queue_iterate(&t->threads, th, thread_t, task_threads) {
			if (ntwq >= OP2_CENSUS_MAX_THREADS) {
				break;
			}
			if (th->waitq != NULL) {
				twq[ntwq++] = th->waitq;
			}
		}
	}
	task_unlock(t);

	is_read_lock(is);
	for (i = 0; i < is->is_table_size; i++) {
		ipc_entry_t e = &is->is_table[i];
		ipc_port_t pp;
		int kl, wt, k;

		if (e->ie_object == IO_NULL) {
			continue;
		}
		/* Mask, not equality -- see op2_watch_launchd_ports(). */
		if ((IE_BITS_TYPE(e->ie_bits) & MACH_PORT_TYPE_RECEIVE) == 0) {
			continue;
		}
		pp = (ipc_port_t)e->ie_object;
		if (!op2_kva_ok((uintptr_t)pp) ||
		    !io_active(&pp->ip_object) ||
		    io_otype(&pp->ip_object) != IOT_PORT) {
			continue;
		}
		nrecv++;
		kl = (IMQ_KLIST_VALID(&pp->ip_messages) &&
		    !SLIST_EMPTY(&pp->ip_messages.imq_klist)) ? 1 : 0;
		wt = 0;
		for (k = 0; k < ntwq; k++) {
			if (twq[k] == &pp->ip_messages.imq_wait_queue) {
				wt = 1;
				break;
			}
		}
		if (kl) {
			nkl++;
		}
		if (wt) {
			nwt++;
		}
		if (pp->ip_messages.imq_msgcount > 0) {
			nq++;
			if (!kl && !wt && pp->ip_in_pset == 0) {
				ndead++;
			}
		}
	}
	is_read_unlock(is);
	task_deallocate(t);

	/* Printed outside the space lock: kprintf takes the console lock. */
	kprintf("OP2 CENSUS: t=%ds %s recv=%u kl=%u wt=%u backlog=%u "
	    "deadend=%u\n", elapsed, label, nrecv, nkl, nwt, nq, ndead);

	/*
	 * The trend, on one line, so the last line of the boot is self-contained.
	 *
	 * ramoops keeps only the *tail* of a boot (256 KiB circular). A run long
	 * enough to answer "slow or stuck" is exactly a run whose early samples
	 * are gone by the time the ring is read back. Making every sample carry
	 * the whole history is the only way to read a 10-minute boot out of a
	 * 25-second window -- and it costs one line instead of ten.
	 */
	if (slot >= 0 && slot < 2) {
		int k = op2_trend_n[slot];
		int j;

		if (k >= OP2_TREND_MAX) {
			memmove(&op2_trend[slot][0], &op2_trend[slot][1],
			    (OP2_TREND_MAX - 1) * sizeof(int32_t));
			k = OP2_TREND_MAX - 1;
		}
		op2_trend[slot][k] = (int32_t)ndead;
		op2_trend_n[slot] = k + 1;

		kprintf("OP2 TREND: t=%ds %s deadend=", elapsed, label);
		for (j = 0; j < op2_trend_n[slot]; j++) {
			kprintf("%s%d", (j == 0) ? "" : ",", op2_trend[slot][j]);
		}
		kprintf("\n");
	}
}

/*
 * Arm the queues inside launchd that have something sitting in them.
 *
 * The per-task counter below says whether launchd dequeues anything at all.
 * This says *which* queue it is ignoring, and that is the difference between
 * a wedged daemon and one that is simply not being asked.
 *
 * Only ports with msgcount > 0 are armed: the interesting ones are by
 * definition the undrained ones, and a launchd space holds hundreds of ports,
 * most of which are idle send rights. A receive right in launchd's own space
 * with a non-empty queue is exactly "a message launchd has been handed and
 * has not taken".
 */
static void
op2_watch_launchd_ports(void)
{
	task_t t, found = TASK_NULL;
	ipc_space_t is;
	ipc_entry_num_t i;
	int armed = 0;
	int pass;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (!t->active || t->bsd_info == NULL || task_is_a_corpse(t)) {
			continue;
		}
		if (proc_pid_kdp(t) == 1) {
			task_reference(t);
			found = t;
			break;
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);

	if (found == TASK_NULL) {
		return;
	}
	is = found->itk_space;
	if (is == IS_NULL || !op2_kva_ok((uintptr_t)is)) {
		task_deallocate(found);
		return;
	}

	is_read_lock(is);
	/*
	 * Two passes, bootstrap-sized queues first.
	 *
	 * The bootstrap port is the one queue whose backlog explains a client
	 * stall, and it is identified by its qlimit (128, set by launchd)
	 * rather than by any name. A single ordered pass armed whichever
	 * ports happened to come first in the space, so in B142 the bootstrap
	 * port only got a slot by luck. Pass 0 takes the big queues, pass 1
	 * fills the rest.
	 */
	for (pass = 0; pass < 2 && armed < 4; pass++) {
		for (i = 0; i < is->is_table_size && armed < 4; i++) {
			ipc_entry_t e = &is->is_table[i];
			ipc_port_t pp;
			char tag[20];
			int big;

			if (e->ie_object == IO_NULL) {
				continue;
			}
			/*
			 * Mask, not equality: IE_BITS_TYPE is a bitmask, and an
			 * entry can hold send and receive rights at once (a port
			 * a task both receives on and hands out). Testing
			 * equality against MACH_PORT_TYPE_RECEIVE would
			 * silently skip every such port.
			 */
			if ((IE_BITS_TYPE(e->ie_bits) & MACH_PORT_TYPE_RECEIVE) == 0) {
				continue;
			}
			pp = (ipc_port_t)e->ie_object;
			if (!op2_kva_ok((uintptr_t)pp) ||
			    !io_active(&pp->ip_object) ||
			    io_otype(&pp->ip_object) != IOT_PORT ||
			    pp->ip_messages.imq_msgcount == 0) {
				continue;
			}
			big = (pp->ip_messages.imq_qlimit >= 64);
			if ((pass == 0) != big) {
				continue;
			}
			/*
			 * Tag by the port's name in launchd's space. It is
			 * stable for the life of the port, so re-arming the
			 * same queue every dump updates the same slot instead
			 * of allocating a new one.
			 */
			snprintf(tag, sizeof(tag), "ld-nm%u",
			    pp->ip_messages.imq_receiver_name);
			op2_watch_add(pp, tag);
			armed++;
		}
	}
	is_read_unlock(is);
	task_deallocate(found);
}

/*
 * Time series for launchd's threads.
 *
 * A single snapshot said T0 (kevent_id) and T2 (workq_kernreturn) were
 * TH_RUN -- runnable -- while the CPU sat in _machine_idle. That is either a
 * scheduler that never dispatches them or a snapshot taken mid-transition.
 * One sample cannot tell the difference; a sample every probe interval can:
 * if pc / state never change across 30 samples, nothing is running them.
 */
static void
op2_watch_launchd(int32_t elapsed)
{
	task_t t;
	task_t found = TASK_NULL;
	thread_t th;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, t, task_t, tasks) {
		if (!t->active || t->bsd_info == NULL || task_is_a_corpse(t)) {
			continue;
		}
		if (proc_pid_kdp(t) == 1) {
			task_reference(t);
			found = t;
			break;
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);

	if (found == TASK_NULL) {
		return;
	}

	struct {
		uint64_t pc;
		uint64_t lr;
		uint64_t wq;
		uintptr_t bp;
		int state;
		int wres;
		int pri;
		uint64_t rq;
	} snap[OP2_DUMP_MAX_THREADS];
	int n = 0;

	op2_progress_suppress++;

	/*
	 * Snapshot under the lock, print after releasing it. kprintf takes
	 * console and IPC locks; calling it while holding task_lock invites a
	 * lock-order inversion that would look exactly like the hang this is
	 * meant to diagnose.
	 */
	task_lock(found);
	queue_iterate(&found->threads, th, thread_t, task_threads) {
		arm_thread_state64_t st;
		mach_msg_type_number_t cnt = ARM_THREAD_STATE64_COUNT;

		if (n >= OP2_DUMP_MAX_THREADS) {
			break;
		}
		snap[n].pc = 0;
		snap[n].lr = 0;
		if (machine_thread_get_state(th, ARM_THREAD_STATE64,
		    (thread_state_t)&st, &cnt) == KERN_SUCCESS) {
			snap[n].pc = st.pc;
			snap[n].lr = st.lr;
		}
		snap[n].state = th->state;
		snap[n].wres = th->wait_result;
		snap[n].pri = th->sched_pri;
		snap[n].bp = (uintptr_t)th->bound_processor;
		snap[n].wq = (uint64_t)(uintptr_t)th->waitq;
		snap[n].rq = (uint64_t)(uintptr_t)th->runq;
		n++;
	}
	task_unlock(found);

	for (int i = 0; i < n; i++) {
		kprintf("OP2 W: t=%ds T%d pc=0x%llx lr=0x%llx st=0x%x wr=%d pri=%d bp=0x%llx wq=0x%llx rq=0x%llx\n",
		    elapsed, i,
		    (unsigned long long)snap[i].pc,
		    (unsigned long long)snap[i].lr,
		    snap[i].state, snap[i].wres, snap[i].pri,
		    (unsigned long long)snap[i].bp,
		    (unsigned long long)snap[i].wq,
		    (unsigned long long)snap[i].rq);
	}

	op2_progress_suppress--;
	task_deallocate(found);
}

/*
 * osfmk/arm/rtclock.c: the MAT monotonicity check records here instead of
 * panicking. Printed below only once something has actually gone wrong, so a
 * healthy boot keeps its usual one-line probe.
 */
extern uint32_t op2_ulog_sbw, op2_ulog_sbs;
extern uint32_t op2_ulog_bbw, op2_ulog_bbs;
extern uint32_t op2_ulog_lds;
extern uint32_t op2_mat_bad_cnt;
extern uint32_t op2_mat_bad_cpumask;
extern uint32_t op2_mat_bad_cpu;
extern uint64_t op2_mat_bad_new;
extern uint64_t op2_mat_bad_old;
extern uint64_t op2_mat_bad_hw;
extern uint64_t op2_mat_bad_base;

static void
op2_probe_thread(void *param __unused, wait_result_t wr __unused)
{
	/*
	 * 20 s, not 5 s. Each cycle dumps the watch/runq/processor/task rings,
	 * which cost 455 + 261 + ~130 lines in B108's 2468-line window -- a
	 * third of the ring to re-say that SpringBoard was still parked in
	 * mach_msg. At 20 s there are still ~13 samples across the captured
	 * window, which is ample to tell "frozen" from "moving", and the ring
	 * gets that third back for crash stacks.
	 */
	uint32_t interval = 20;
	/*
	 * 15, not 25. The probe reliably stops being scheduled around t=20 s,
	 * so a dump scheduled for t=25 has never actually been taken on a run
	 * that stalled -- B72 and B74 both died first. Sampling just before
	 * the stall is worth more than a dump that never happens.
	 */
	uint32_t dump_at = 15;
	uint32_t poke = 0;
	uint64_t last_reads = 0;
	int32_t elapsed = 0;
	int32_t next_dump = 0;
	boolean_t dumped = FALSE;
	boolean_t poked = FALSE;

	PE_parse_boot_argn("op2_probe", &interval, sizeof(interval));
	PE_parse_boot_argn("op2_dump_at", &dump_at, sizeof(dump_at));
	PE_parse_boot_argn("op2_poke", &poke, sizeof(poke));
	if (interval == 0) {
		return;                 /* op2_probe=0 disables the probe */
	}
	next_dump = (int32_t)dump_at;

	/*
	 * Build tag lives on the SIGSTAT line, not on its own.
	 *
	 * It was printed once before the loop below, and never appeared in any
	 * capture: the ramoops ring keeps only the tail of a boot, so a line
	 * emitted at t=0 is long gone by the first sample. A tag that can only
	 * be read on a boot short enough to fit the ring is not a tag. Riding
	 * on a line that is printed at every dump makes it survive.
	 */
	for (;;) {
		uint64_t reads;

		IOSleep(interval * 1000);
		elapsed += (int32_t)interval;
		reads = op2_emmc_blocks_read();

		op2_progress_suppress++;
		kprintf("OP2 PROBE: t=%ds reads=%llu (+%llu)\n", elapsed,
		    (unsigned long long)reads,
		    (unsigned long long)(reads - last_reads));
		/*
		 * Userland write()/sendto() counts per process. These exist
		 * because the ring keeps only the tail of a boot, so a relay
		 * line printed early can vanish and look like a hook that
		 * never ran. A non-zero count proves the hook fires; a zero
		 * count for SpringBoard with a non-zero one for launchd
		 * proves the process really emits nothing.
		 */
		kprintf("OP2 ULOGCNT: sb_w=%u sb_s=%u bb_w=%u bb_s=%u "
		    "ld_s=%u\n", op2_ulog_sbw, op2_ulog_sbs,
		    op2_ulog_bbw, op2_ulog_bbs, op2_ulog_lds);
#if defined(ARM64_BOARD_CONFIG_MSM8916)
		/*
		 * A live console that emits nothing has three causes that look
		 * identical from the far end of a silent tty: the hook was never
		 * installed, the host is not reading, or the endpoint never
		 * retires. These counters separate them -- and they only exist
		 * because the live log is now the primary record, so "it went
		 * quiet" has to be diagnosable from inside the kernel.
		 */
		if (elapsed % 30 == 0) {
			extern void op2_usb_ci_report(void);
			op2_usb_ci_report();
		}
#endif
		/*
		 * b477: the wallpaper question. Twice, 8 minutes apart: at t=120
		 * /var may not be mounted yet, and a single ENOENT would not say
		 * whether the file is missing or the mount is. Driven by a
		 * counter rather than `elapsed % 120` so it still fires if
		 * op2_probe= overrides the interval.
		 */
		{
			static int32_t wp_next = 120;
			static int wp_n = 0;

			if (wp_n < 2 && elapsed >= wp_next) {
				extern void op2_wallpaper_probe(int);
				op2_wallpaper_probe(elapsed);
				wp_n++;
				wp_next = elapsed + 480;
			}
		}
		/*
		 * Only when the timebase has actually regressed. "hw" is the raw
		 * CNTVCT read and "base" the per-CPU offset that is added to it:
		 * hw=0 means the counter itself came back zero, while
		 * hw!=0 && hw+base==0 means the offset is the wrong one. That is
		 * the difference between clamping MAT and fixing CPU bring-up.
		 */
		if (op2_mat_bad_cnt != 0) {
			kprintf("OP2 MAT: bad=%u cpu=%u mask=0x%x new=0x%llx "
			    "old=0x%llx hw=0x%llx base=0x%llx\n",
			    op2_mat_bad_cnt, op2_mat_bad_cpu, op2_mat_bad_cpumask,
			    (unsigned long long)op2_mat_bad_new,
			    (unsigned long long)op2_mat_bad_old,
			    (unsigned long long)op2_mat_bad_hw,
			    (unsigned long long)op2_mat_bad_base);
		}
		op2_progress_suppress--;
		last_reads = reads;

		/*
		 * Dump before the watch/runq helpers, not after.
		 *
		 * B72 lost its entire task dump: the probe printed t=20 and then
		 * never printed t=25, so the thread wedged inside
		 * op2_watch_launchd() or op2_dump_runqs() before reaching the dump
		 * below them. The dump is the expensive, most valuable output, so
		 * it must not sit downstream of two diagnostics that can hang.
		 */
		/*
		 * Periodic task dump, starting at op2_dump_at and repeating every
		 * 60 s.
		 *
		 * A single dump cannot tell "stalled" from "slowly progressing":
		 * B97c showed SpringBoard in libdyld at t=15 and B100 showed it
		 * idle with 2 threads at t=100, which are two different questions.
		 * Two samples of the same boot answer it directly -- if the thread
		 * count and the blocking PCs are identical, it is frozen; if they
		 * moved, it is making progress and needs time.
		 *
		 * The rootfs probe (which resolves paths launchd reported missing)
		 * only needs to run once, on the first dump.
		 */
		if (dump_at > 0 && elapsed >= (int32_t)next_dump) {
			next_dump = elapsed + 60;
#if defined(ARM64_BOARD_CONFIG_MSM8916)
			/*
			 * Signal-path counters, printed before anything that can
			 * hang.
			 *
			 * These come from bsd/kern/kern_sig.c and answer the
			 * question the crash loop poses: was a fatal signal
			 * raised at all, and if so was it dropped or delivered?
			 * The per-event OP2 PSIG / SIGDROP / SIGDELIV lines only
			 * help if the burst happens to fall inside the ramoops
			 * tail window; the counters always survive, which is the
			 * same reason OP2 TREND exists.
			 *
			 * Read it as a ratio: drop near deliv means signals are
			 * being raised and thrown away, which is a delivery bug.
			 * drop=deliv=0 with a live crash loop means the crash is
			 * not going through psignal at all.
			 */
			{
				extern unsigned long op2_stat_psig, op2_stat_disc,
				    op2_stat_deliv, op2_stat_twp, op2_stat_fault;
				extern int op2_stat_last_sig;

				kprintf("OP2 SIGSTAT: b158 t=%ds psig=%lu drop=%lu deliv=%lu twp=%lu fault=%lu last=%d\n",
				    elapsed, op2_stat_psig, op2_stat_disc,
				    op2_stat_deliv, op2_stat_twp, op2_stat_fault,
				    op2_stat_last_sig);
			}
			/*
			 * The jetsam pressure numbers, printed every dump whether
			 * or not a cull happens.
			 *
			 * The cull is not deterministic -- B153 killed 76
			 * processes at t~130 s, B154 killed none -- so a print
			 * that only fires inside the kill loop can miss on any
			 * given boot. These globals are always readable.
			 *
			 * The arithmetic is settled statically now:
			 *
			 *   PAGE_SHIFT_CONST is 12 and no arm64 MSM8916 config
			 *   defines __ARM_16K_PG__, so PAGE_SIZE is 4096.
			 *   delta    = 5% of atop_64(max_mem)
			 *   pressure = (15 / 5) * delta = 3 * delta
			 *   -> 768 MB: delta 9830, pressure 29490 (115 MB)
			 *
			 * B153's available_pages of 19505 (76 MB) was therefore
			 * genuinely below the threshold: the cull was correct by
			 * memorystatus's own definition, and the earlier "16 KiB
			 * page mismatch" reading was wrong (it came from
			 * comparing a t=120 free count against a t=130 available
			 * count, and from 7373 being 15% of 768 MB / 16 KiB).
			 *
			 * What this line still buys is max_mem, which cannot be
			 * known statically and which picks the row of that
			 * table; and confirmation that pressure is what the
			 * /defaults override in tools/mkadt.py zeroes.
			 *
			 * Types matter here: under CONFIG_JETSAM these are
			 * `unsigned int`, not uint64_t. Declaring them as
			 * uint64_t links happily and reads the neighbouring
			 * global as the high half, which is exactly the kind of
			 * confidently wrong number this port keeps paying for.
			 */
			{
				extern unsigned int memorystatus_available_pages;
				extern unsigned int memorystatus_available_pages_pressure;
				extern unsigned int memorystatus_available_pages_critical;
				extern unsigned int memorystatus_delta;
				extern unsigned long pressure_threshold_percentage;
				extern unsigned long delta_percentage;

				kprintf("OP2 MSPRESS: t=%ds avail=%llu pressure=%llu critical=%llu delta=%u pct=%lu/%lu pg=%llu\n",
				    elapsed,
				    (unsigned long long)memorystatus_available_pages,
				    (unsigned long long)memorystatus_available_pages_pressure,
				    (unsigned long long)memorystatus_available_pages_critical,
				    memorystatus_delta,
				    pressure_threshold_percentage,
				    delta_percentage,
				    (unsigned long long)PAGE_SIZE);
			}
#endif
			/*
			 * Report first, arm second.
			 *
			 * op2_watch_report() prints the delta since the previous
			 * report and then rebaselines. Reporting *before* arming
			 * means each line covers the full 60 s window that the
			 * counters were actually armed for. Reporting after
			 * arming would show a window that includes the instant of
			 * arming itself, which is always zero -- the least
			 * informative sample possible.
			 *
			 * The first report therefore prints nothing; the slots it
			 * will later describe are armed just below.
			 */
			op2_watch_report(elapsed);
			op2_watch_launchd_ports();
			op2_dump_tasks();
			op2_msgcounters(elapsed);
			/*
			 * Runs after op2_msgcounters() so that a task which
			 * died between the two walks cannot make the CPU
			 * totals disagree with the IPC totals by more than
			 * one task.
			 */
			op2_cputop(elapsed);
			/*
			 * Is the system making progress, or is the same set of
			 * queues rotting? Watch the count, not the state.
			 *
			 * b478: THE LABEL WAS WRONG AND HAD BEEN FOR THE WHOLE
			 * PROJECT. pid 46 is backboardd; SpringBoard is pid 42.
			 * Every `OP2 CENSUS: ... SpringBoard recv=` line ever
			 * printed has described the WINDOW SERVER, and reading
			 * it as SpringBoard's port table is how "SpringBoard
			 * recv=116 deadend=1" was mistaken for the app's state.
			 *
			 * It is not a cosmetic fix. The two boots that bracket
			 * this differ exactly here:
			 *
			 *   b476, reached the Home Screen
			 *     recv=133 kl=55 backlog=0 deadend=0   (flat for 5 min)
			 *   b477 cold /var, never left the boot logo
			 *     recv=126 kl=51 backlog=1 deadend=1   (flat for 5 min)
			 *
			 * backboardd is what has to present; a port of its with a
			 * queued message and no receiver is a plausible reason
			 * nothing does. Both pids are censused now, because the
			 * old line cannot be compared with the new one.
			 */
			op2_port_census(1, "launchd", elapsed, 0);
			op2_port_census(46, "backboardd", elapsed, 1);
			op2_port_census(42, "SpringBoard", elapsed, 2);
			if (!dumped) {
				dumped = TRUE;
				/*
				 * Ask bsd to resolve the paths launchd reported as
				 * missing, so we can tell "absent" from "unreachable".
				 */
				{
					extern void op2_rootfs_probe(void);
					op2_rootfs_probe();
				}
			}
		}

		op2_watch_launchd(elapsed);
		op2_dump_runqs(elapsed);

		/*
		 * Active test, off unless op2_poke=1: post SIGCHLD to launchd and
		 * watch the read counter. If the boot resumes, delivery works and
		 * the bug is that the signal was never generated. If nothing
		 * happens, the wakeup path itself is broken.
		 */
		if (poke && !poked && dump_at > 0 &&
		    elapsed >= (int32_t)dump_at + 5) {
			extern int op2_proc_poke(int, int);
			int r;

			poked = TRUE;
			r = op2_proc_poke(1, 20);       /* SIGCHLD */
			op2_progress_suppress++;
			kprintf("OP2 SIG: poked launchd with SIGCHLD -> %d\n", r);
			op2_progress_suppress--;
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
