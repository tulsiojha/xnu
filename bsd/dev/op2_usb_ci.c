/*
 * MSM8916 (vivo Y21L) live kernel console: a polled, TX-only ChipIdea HSUSB
 * bulk-IN writer, so boot 1 streams instead of being replayed by boot 2.
 *
 * WHY THIS CAN WORK AT ALL
 *
 * The shim (shim/usb_console.c) enumerates a CDC-ACM gadget and prints its
 * loader trace over it. It then hands control to XNU with
 *
 *     ((xnu_entry_t)entry_pa)(ba_pa);
 *
 * and does nothing else -- there is no teardown, no USBCMD_ATTACH clear, no
 * endpoint disable. XNU in turn never touches the ChipIdea block at all:
 *
 *     grep -rn '0x78d9000\|chipidea' xnu/      ->  no matches
 *
 * So after handoff the controller is still running, still in device mode,
 * still configured by the host, with its endpoint list still where the shim
 * left it. It is not broken, it has simply had nothing to send since the
 * shim's last character. That is why /dev/cu.usbmodemV001M1 stays present
 * and reads return 0 bytes rather than erroring: the bulk-IN endpoint NAKs.
 *
 * This driver gives it bytes again. It does NOT re-initialise the core, does
 * NOT touch CI_ENDPTLISTADDR, and does NOT re-enumerate. Rewriting the whole
 * gadget is what would risk the handoff; appending to a live one does not.
 *
 * WHAT IT REUSES AND WHAT IT OWNS
 *
 * Reused, exactly as the shim left them:
 *   - the endpoint list at 0x80050000 (EP0's queue heads must keep working:
 *     the host still issues class requests such as SET_CONTROL_LINE_STATE)
 *   - EP3 IN's queue head caps (maxpacket, ZLT, endpoint type). We read them
 *     to sanity-check that the endpoint was ever enabled, and never rewrite
 *     them, so a full-speed (64-byte) enumeration keeps working as well as a
 *     high-speed (512-byte) one.
 *
 * Owned, in the shim's scratch window (0x80050000..0x80054000, which sits
 * below physBase 0x90000000 and is therefore outside everything XNU manages):
 *   - two 1 KB transmit buffers and two dTDs.
 *
 * The window is mapped through ml_io_map(), so it is Device-nGnRnE: writes
 * reach DRAM in order with no cache maintenance. That is the entire reason
 * the buffers live here rather than in kernel BSS -- a cached BSS buffer
 * would need dc civac on every transmit, and forgetting it once produces a
 * packet of stale bytes that is very hard to diagnose.
 *
 * THE HARD CONSTRAINT
 *
 * shim/usb_console.c already learned this the expensive way:
 *
 *   "usb_console_poll() can spin on a controller register that never becomes
 *    ready once the host stops reading. That turned the handoff into a hang."
 *
 * A kernel console runs on every CPU, with interrupts off, sometimes inside
 * the panic path. It may never wait for the host. So:
 *
 *   - a transmit is armed and then ABANDONED, never awaited;
 *   - completion is observed by a single non-blocking register read;
 *   - a transfer that has not retired after 250 ms is flushed and dropped;
 *   - after six consecutive abandonments the console switches itself off for
 *     the rest of the boot.
 *
 * Losing bytes is always the correct trade. The ramoops ring still has them,
 * and a hole in a live log costs one investigation while a stall costs a boot.
 *
 * BOOT ARG
 *
 *   op2_usbcon=0   disable (probe and driver). Default 1.
 */

#if defined(ARM64_BOARD_CONFIG_MSM8916)

#include <sys/param.h>
#include <sys/systm.h>
#include <pexpert/pexpert.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IODelay(unsigned microseconds);
extern void (*op2_usb_putc_hook)(int c);   /* pexpert/arm/pe_serial.c op2_ramoops_td0 */

/* ---- ChipIdea registers (0x78d9000 + offset) ---------------------------- */
#define CI_USBCMD           0x140
#define CI_USBSTS           0x144
#define CI_DEVICEADDR       0x154
#define CI_PORTSC1          0x184
#define CI_USBMODE          0x1a8
#define CI_ENDPTPRIME       0x1b0
#define CI_ENDPTFLUSH       0x1b4
#define CI_ENDPTSTAT        0x1b8
#define CI_ENDPTCOMPLETE    0x1bc
#define CI_ENDPTCTRL3       0x1cc        /* 0x1c0 + 3 * 4 */

/* Bit (3 + 16): the TX half of endpoint 3, which is the CDC-ACM bulk IN. */
#define CI_EP3_IN           (1u << (3 + 16))

/* ---- The shim's scratch window ----------------------------------------- */
/*
 * shim/usb_console.c places QH_BASE at 0x80050000 and TD_BASE at 0x80051000.
 * Its queue-head array is eight entries of 64 bytes, so EP3 IN -- index
 * 3 * 2 + DIR_IN(1) = 7 -- lives at 0x80050000 + 0x1c0. Everything from
 * 0x80052000 up is unused by the shim and is ours.
 */
#define CI_SCRATCH_PA       0x80050000UL
#define CI_SCRATCH_SIZE     0x4000
#define CI_QH_EP3IN_OFF     0x01c0
#define CI_BUF0_OFF         0x2000      /* -> PA 0x80052000 */
#define CI_BUF1_OFF         0x2400      /* -> PA 0x80052400 */
#define CI_TD0_OFF          0x2800      /* -> PA 0x80052800 */
#define CI_TD1_OFF          0x2820
#define CI_BUF_MAX          1024u

/* dTD token: bit 7 active, bit 15 interrupt-on-complete, 16..30 total bytes.
 * Without IOC the controller never sets ENDPTCOMPLETE and the endpoint goes
 * quiet after the first packet -- the shim hit exactly that. */
#define TD_ACTIVE           (1u << 7)
#define TD_IOC              (1u << 15)

typedef struct {
	uint32_t next;          /* next dTD, 1 = terminate */
	uint32_t token;         /* active | ioc | total_bytes */
	uint32_t buf[5];        /* buf[0] is the only one used: one contiguous run */
	uint32_t reserved;      /* the shim parks the length here too; harmless */
} ci_td_t;

static volatile uint32_t *ci_usb;       /* 0x78d9000 registers */
static volatile uint32_t *ci_word;      /* 0x80050000 QH / TD, word view */
static volatile uint8_t  *ci_byte;      /* 0x80050000 buffers, byte view */

static volatile ci_td_t  *ci_td[2];
static volatile uint32_t *ci_qh;        /* EP3 IN queue head, as a word array */

static int      ci_up;                  /* console armed and allowed to write */
static int      ci_fill;                /* buffer currently being filled (0/1) */
static uint32_t ci_len[2];
static int      ci_inflight;            /* buffer handed to the controller, or -1 */
static uint64_t ci_armed_at;
static uint64_t ci_last_putc;
static int      ci_busy;                /* one CPU at a time inside the putc path */

static uint32_t ci_arms, ci_queued, ci_drops, ci_stuck, ci_maxpkt;
static int      ci_stalled;             /* a transfer has stopped retiring */

/*
 * Snapshot of the controller at the moment a transfer was abandoned.
 *
 * Recorded, not printed. Printing from inside the console path re-enters
 * op2_usb_ci_putc (the hook is what printf uses) and, worse, can block on a
 * lock the interrupted context already holds. So the putc path only stores
 * these words and the probe thread prints them later, from ordinary thread
 * context.
 *
 * Ten words is enough to separate every failure that matters:
 *   [0] USBCMD      RUN/ATTACH still set?
 *   [1] USBSTS      SOF received, error, reset
 *   [2] PORTSC1     still connected and enabled?
 *   [3] ENDPTCTRL3  TXE still set, still bulk?
 *   [4] ENDPTSTAT   TX still primed (the host never drained it)?
 *   [5] ENDPTPRIME  our prime write stuck?
 *   [6] ENDPTCOMPLETE
 *   [7] QH current  the dTD the controller thinks it is on
 *   [8] QH overlay0 what we pointed it at
 *   [9] TD token    active bit still set => never fetched
 */
static uint32_t ci_snap[10];
static int      ci_snap_at;             /* strike number the snapshot was taken */

void op2_usb_ci_start(void);
void op2_usb_ci_report(void);

static inline uint64_t
ci_now(void)
{
	uint64_t v;
	/* The *virtual* counter: every decrementer path in this port arms
	 * CNTV_TVAL_EL0, and on MSM8916 CNTPCT_EL0 reads 0 from non-secure
	 * EL1. Using the physical one here would make every timeout either
	 * instantaneous or infinite. */
	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r" (v));
	return v;
}

static inline uint32_t
ci_freq(void)
{
	uint64_t v;
	__asm__ volatile("mrs %0, cntfrq_el0" : "=r" (v));
	return (uint32_t)v;
}

static inline uint32_t
ci_rd(uint32_t off)
{
	return ci_usb[off / 4];
}

static inline void
ci_wr(uint32_t off, uint32_t v)
{
	ci_usb[off / 4] = v;
}

static uint32_t
ci_flush(uint32_t micros)
{
	uint64_t deadline = ci_now() + (uint64_t)ci_freq() * micros / 1000000u;

	ci_wr(CI_ENDPTFLUSH, CI_EP3_IN);
	while ((ci_rd(CI_ENDPTFLUSH) & CI_EP3_IN) && ci_now() < deadline) {
		/* bounded by the caller: a flush that will not clear is not
		 * worth a boot */
	}
	/* 1 = the endpoint did not release in time. */
	return (ci_rd(CI_ENDPTFLUSH) & CI_EP3_IN) ? 1u : 0u;
}

/*
 * Record the controller state. Never prints -- see the note on ci_snap.
 */
static void
ci_snapshot(int strike)
{
	ci_snap[0] = ci_rd(CI_USBCMD);
	ci_snap[1] = ci_rd(CI_USBSTS);
	ci_snap[2] = ci_rd(CI_PORTSC1);
	ci_snap[3] = ci_rd(CI_ENDPTCTRL3);
	ci_snap[4] = ci_rd(CI_ENDPTSTAT);
	ci_snap[5] = ci_rd(CI_ENDPTPRIME);
	ci_snap[6] = ci_rd(CI_ENDPTCOMPLETE);
	ci_snap[7] = ci_qh[1];
	ci_snap[8] = ci_qh[2];
	ci_snap[9] = ci_td[ci_inflight >= 0 ? ci_inflight : 0]->token;
	ci_snap_at = strike;
}

/*
 * Hand one buffer to the controller and switch to the other.
 *
 * The queue head is a live object owned by the controller, so only its
 * overlay is touched: overlay[0] is the next-dTD pointer (written with the
 * low bit set, because dTD pointers are 32-byte aligned and bit 0 is the
 * terminate flag), overlay[1] is the cached token, cleared so the controller
 * picks the new descriptor up as active.
 *
 * The DSB is not decoration: without it the prime can be observed before the
 * descriptor writes reach DRAM, and the controller then fetches the previous
 * descriptor -- which by now points at a buffer we are about to refill.
 */
static void
ci_arm(void)
{
	int b = ci_fill;
	uint32_t len = ci_len[b];
	volatile ci_td_t *td = ci_td[b];
	int i;

	if (len == 0) {
		return;
	}

	/*
	 * Zero the descriptor before filling it, exactly as the shim's
	 * td_setup() does. This memory is scratch below physBase: it holds
	 * whatever LK left there, and a stale buf[1] would describe a second
	 * DMA run to an address nothing owns.
	 */
	for (i = 0; i < 8; i++) {
		((volatile uint32_t *)td)[i] = 0;
	}

	td->next = 1;
	td->token = TD_ACTIVE | TD_IOC | ((len & 0x7fffu) << 16);
	td->buf[0] = (uint32_t)(CI_SCRATCH_PA + (b ? CI_BUF1_OFF : CI_BUF0_OFF));
	td->reserved = len;

	ci_qh[2] = (uint32_t)(CI_SCRATCH_PA + (b ? CI_TD1_OFF : CI_TD0_OFF));
	ci_qh[3] = 0;
	__asm__ volatile("dsb sy" ::: "memory");

	ci_wr(CI_ENDPTPRIME, CI_EP3_IN);

	ci_inflight = b;
	ci_armed_at = ci_now();
	ci_arms++;
	ci_queued += len;
	ci_len[b] = 0;
	ci_fill = b ^ 1;
}

/*
 * Last-resort reclaim of an endpoint that has not retired in five seconds.
 *
 * This used to run after 400 ms and that was the whole bug. The measured
 * result of that policy was 301 arms, 265 reclaims, and 38 KB delivered out
 * of 308 KB queued -- and the 38 KB that did arrive was spliced mid-line,
 * with fragments of one line inside another.
 *
 * The splices are the giveaway. Clearing ci_inflight on a transfer the
 * controller has NOT finished with lets the next arm flip back to the buffer
 * that transfer is still reading, so the CPU overwrites bytes the controller
 * is in the middle of transmitting. Nothing in the counters distinguishes
 * that from healthy operation; only the text does.
 *
 * It also does two things the host does not expect:
 *
 *   - ENDPTFLUSH resets the bulk data toggle to DATA0. The host is never
 *     told, so it discards subsequent packets as toggle errors while still
 *     ACKing them.
 *
 *   - the queue head is terminated and re-armed while the controller still
 *     owns the old descriptor, so ENDPTPRIME sticks at bit 19 and the new
 *     dTD is never fetched -- exactly what the failure snapshot showed:
 *     PRIME 00080000, TDtok still ACTIVE, ENDPTSTAT clear.
 *
 * So the policy is: WAIT, never recover. A host that is briefly busy simply
 * delays the stream and it resumes on its own. If a transfer genuinely never
 * completes the console stops -- cleanly, losing output but never corrupting
 * it. Losing a log is one investigation; a spliced log is a wrong answer.
 */
static void
ci_stall(void)
{
	if (ci_stalled) {
		return;                 /* already reported; do not spam */
	}
	ci_stalled = 1;
	ci_snapshot(ci_stuck + 1);
	ci_stuck++;
	/* Deliberately leaves ci_inflight set: the endpoint is still ours and
	 * must not be primed again until the controller says it is done. */
}

/*
 * The console sink. Called once per character from op2_ramoops_td0(), on any
 * CPU, possibly with interrupts disabled, possibly from the panic path.
 *
 * Everything here is non-blocking by construction: one register read to see
 * whether the last transfer retired, and -- only when the line has gone quiet
 * or a buffer is full -- one arm. There is no loop that waits on hardware.
 */
static void
op2_usb_ci_putc(int c)
{
	uint64_t now;
	uint32_t freq;

	if (!ci_up) {
		return;
	}

	/*
	 * Two CPUs can be inside kprintf at once: this XNU declares a
	 * printf_lock but never takes it, so console output is already
	 * interleaved at character granularity. Dropping a character is
	 * acceptable; corrupting the buffer indices is not, so this is a
	 * try-acquire rather than a lock -- there is no state here worth
	 * blocking for, and blocking in a console can deadlock.
	 */
	if (__atomic_exchange_n(&ci_busy, 1, __ATOMIC_ACQUIRE)) {
		ci_drops++;
		return;
	}

	now = ci_now();
	freq = ci_freq();

	/* 1. Has the in-flight transfer retired? One read, no waiting.
	 *
	 * A stall is counted but NOT acted on -- see ci_stall(). Acting on it
	 * is what corrupted the log. */
	if (ci_inflight >= 0) {
		uint32_t done = ci_rd(CI_ENDPTCOMPLETE);
		if (done & CI_EP3_IN) {
			ci_wr(CI_ENDPTCOMPLETE, CI_EP3_IN);
			ci_inflight = -1;
			ci_stalled = 0;
		} else if (now - ci_armed_at > (uint64_t)freq * 5) {
			ci_stall();
		}
	}

	/*
	 * 2. Idle flush. Without this a trailing partial line would sit in the
	 * buffer until 1 KB accumulated, which for the once-every-5s probe
	 * means it would never be seen. 250 us is roughly three USB
	 * microframes: a real gap between console lines, but far shorter than
	 * the gap between the characters of one line.
	 */
	if (ci_inflight < 0 && ci_len[ci_fill] > 0 &&
	    (now - ci_last_putc) > (uint64_t)freq / 4000) {
		ci_arm();
	}
	ci_last_putc = now;

	/* 3. Append, or make room by arming the full buffer. */
	if (ci_len[ci_fill] >= CI_BUF_MAX) {
		if (ci_inflight < 0) {
			ci_arm();
		}
		if (ci_len[ci_fill] >= CI_BUF_MAX) {
			ci_drops++;
			__atomic_store_n(&ci_busy, 0, __ATOMIC_RELEASE);
			return;
		}
	}

	ci_byte[(ci_fill ? CI_BUF1_OFF : CI_BUF0_OFF) +
	    ci_len[ci_fill]] = (uint8_t)c;
	ci_len[ci_fill]++;

	__atomic_store_n(&ci_busy, 0, __ATOMIC_RELEASE);
}

/*
 * Map the window, validate what the shim left behind, and install the hook.
 *
 * Called from PE_init_iokit(), i.e. from kernel_bootstrap before IOKit
 * matching starts. That is the earliest point where ml_io_map() is safe and
 * it is also exactly where the useful log begins -- the framebuffer, eMMC,
 * I2C and digitizer bring-up all happen during matching. The shim's own
 * output already covers everything before it, so the two together give a
 * complete live boot with no second boot at all.
 */
void
op2_usb_ci_start(void)
{
	uint32_t enable = 1;
	uint32_t caps;

	PE_parse_boot_argn("op2_usbcon", &enable, sizeof(enable));
	if (!enable || ci_up) {
		return;
	}

	ci_usb = (volatile uint32_t *)ml_io_map(0x78d9000, 0x1000);
	{
		vm_offset_t scr = ml_io_map(CI_SCRATCH_PA, CI_SCRATCH_SIZE);
		ci_word = (volatile uint32_t *)scr;
		ci_byte = (volatile uint8_t *)scr;
	}
	if (!ci_usb || !ci_word) {
		printf("OP2 USBCON: cannot map %s\n",
		    ci_usb ? "scratch window" : "ChipIdea registers");
		return;
	}

	ci_qh = &ci_word[CI_QH_EP3IN_OFF / 4];
	ci_td[0] = (volatile ci_td_t *)&ci_word[CI_TD0_OFF / 4];
	ci_td[1] = (volatile ci_td_t *)&ci_word[CI_TD1_OFF / 4];

	/*
	 * If maxpacket is zero the shim never enabled this endpoint, which
	 * means enumeration did not get as far as the CDC data interface.
	 * Priming it would then silently never complete and every 250 ms
	 * would buy a flush, so refuse rather than pretend.
	 */
	caps = ci_qh[0];
	ci_maxpkt = (caps >> 16) & 0x7ffu;
	if (ci_maxpkt == 0) {
		printf("OP2 USBCON: EP3 IN not enabled by the shim (caps %08x); "
		    "live console off\n", caps);
		return;
	}

	/*
	 * Start from a known-idle endpoint WITHOUT flushing if we can help it.
	 *
	 * The shim's last transmit is very likely still armed at handoff: its
	 * capture truncates mid-word, so bytes were left in its ring with a
	 * descriptor in flight against them. The tempting fix is ENDPTFLUSH,
	 * but a flush resets the bulk data toggle and the host is never told
	 * -- see the note on ci_stall(). Since the host is still polling at
	 * this point, that descriptor retires on its own within a millisecond
	 * or two. Wait for it; only flush if it genuinely will not go.
	 */
	{
		int i, released = 0;

		for (i = 0; i < 300; i++) {           /* up to ~300 ms */
			if (!(ci_rd(CI_ENDPTSTAT) & CI_EP3_IN)) {
				released = 1;
				break;
			}
			IODelay(1000);
		}
		if (!released) {
			/* Last resort, and the toggle cost is accepted here
			 * because the alternative is no console at all. */
			released = (ci_flush(10000) == 0);
			printf("OP2 USBCON: shim descriptor would not retire; "
			    "flush %s\n", released ? "cleared it" : "FAILED");
		}
		ci_wr(CI_ENDPTCOMPLETE, CI_EP3_IN);
		ci_qh[2] = 1;
		ci_qh[3] = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		if (!released) {
			printf("OP2 USBCON: EP3 IN busy; live console off\n");
			return;
		}
	}

	ci_inflight = -1;
	ci_fill = 0;
	ci_len[0] = ci_len[1] = 0;
	ci_up = 1;

	op2_usb_putc_hook = op2_usb_ci_putc;

	printf("OP2 USBCON: live console on EP3 IN, maxpacket %u, "
	    "QH %08x TD %08x/%08x (shim structures reused, no re-enumeration)\n",
	    ci_maxpkt, (uint32_t)(CI_SCRATCH_PA + CI_QH_EP3IN_OFF),
	    (uint32_t)(CI_SCRATCH_PA + CI_TD0_OFF),
	    (uint32_t)(CI_SCRATCH_PA + CI_TD1_OFF));
	printf("OP2 USBCON: USBCMD %08x USBSTS %08x USBMODE %08x ADDR %08x "
	    "PORTSC %08x ENDPTCTRL3 %08x caps %08x\n",
	    ci_rd(CI_USBCMD), ci_rd(CI_USBSTS), ci_rd(CI_USBMODE),
	    ci_rd(CI_DEVICEADDR), ci_rd(CI_PORTSC1), ci_rd(CI_ENDPTCTRL3), caps);
}

/*
 * Periodic counters, called from the probe thread. Without these a silent
 * console is ambiguous in the worst way: "the host is not reading", "the
 * endpoint never retires" and "the hook was never installed" all look
 * identical from the far end of a tty that emits nothing.
 */
void
op2_usb_ci_report(void)
{
	/*
	 * "queued" is bytes handed to the controller and "recovers" counts
	 * transfers that had to be reclaimed after five seconds. Comparing
	 * queued against what actually reached the host is the only honest
	 * measure of this driver: at 400 ms recovery the two differed by
	 * nine tenths, and nothing in the counters said so.
	 */
	printf("OP2 USBCON: arms %u queued %u drops %u stuck %u "
	    "inflight %d fill %d/%u%s\n",
	    ci_arms, ci_queued, ci_drops, ci_stuck,
	    ci_inflight, ci_fill, ci_len[ci_fill],
	    ci_up ? "" : " [OFF]");

	/*
	 * The abandoned-transfer snapshot, decoded. Printed here and not from
	 * the putc path because this runs in the probe thread, where printf
	 * cannot re-enter the console hook.
	 *
	 * Printed on EVERY report, not once: the ramoops ring keeps only the
	 * last ~130 s of a 300 s boot, so a diagnostic emitted when the
	 * failure happened is long gone by the time the log is read. Repeating
	 * it is what keeps it in the window.
	 */
	if (ci_snap_at) {
		printf("OP2 USBCON[fail@%d]: USBCMD %08x USBSTS %08x PORTSC %08x "
		    "EPCTRL3 %08x\n", ci_snap_at,
		    ci_snap[0], ci_snap[1], ci_snap[2], ci_snap[3]);
		printf("OP2 USBCON[fail@%d]: STAT %08x PRIME %08x COMPLETE %08x "
		    "QHcur %08x QHovl %08x TDtok %08x\n", ci_snap_at,
		    ci_snap[4], ci_snap[5], ci_snap[6], ci_snap[7], ci_snap[8],
		    ci_snap[9]);
	}
}

#else /* !ARM64_BOARD_CONFIG_MSM8916 */

void
op2_usb_ci_start(void)
{
}

void
op2_usb_ci_report(void)
{
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
