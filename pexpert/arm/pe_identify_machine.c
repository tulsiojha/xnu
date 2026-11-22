/*
 * Copyright (c) 2007-2017 Apple Inc. All rights reserved.
 * Copyright (c) 2000-2006 Apple Computer, Inc. All rights reserved.
 */
#include <pexpert/pexpert.h>
#include <pexpert/boot.h>
#include <pexpert/protos.h>
#include <pexpert/device_tree.h>

#if defined(__arm__)
#include <pexpert/arm/board_config.h>
#elif defined(__arm64__)
#include <pexpert/arm64/board_config.h>
#endif

#include <machine/machine_routines.h>
#if DEVELOPMENT || DEBUG
#include <kern/simple_lock.h>
#include <kern/cpu_number.h>
#endif
/* Local declarations */
void            pe_identify_machine(boot_args * bootArgs);

/* External declarations */
extern void clean_mmu_dcache(void);

static char    *gPESoCDeviceType;
static char     gPESoCDeviceTypeBuffer[SOC_DEVICE_TYPE_BUFFER_SIZE];
static vm_offset_t gPESoCBasePhys;

static uint32_t gTCFG0Value;

static uint32_t pe_arm_init_timer(void *args);

#if DEVELOPMENT || DEBUG
decl_simple_lock_data(, panic_trace_lock; )
#endif
/*
 * pe_identify_machine:
 *
 * Sets up platform parameters. Returns:    nothing
 */
void
pe_identify_machine(boot_args * bootArgs)
{
	OpaqueDTEntryIterator iter;
	DTEntry         cpus, cpu;
	uint32_t        mclk = 0, hclk = 0, pclk = 0, tclk = 0, use_dt = 0;
	unsigned long  *value;
	unsigned int    size;
	int             err;

	(void)bootArgs;

	if (pe_arm_get_soc_base_phys() == 0) {
		return;
	}

	/* Clear the gPEClockFrequencyInfo struct */
	bzero((void *)&gPEClockFrequencyInfo, sizeof(clock_frequency_info_t));

	if (!strcmp(gPESoCDeviceType, "s3c2410-io")) {
		mclk = 192 << 23;
		hclk = mclk / 2;
		pclk = hclk / 2;
		tclk = (1 << (23 + 2)) / 10;
		tclk = pclk / tclk;

		gTCFG0Value = tclk - 1;

		tclk = pclk / (4 * tclk);       /* Calculate the "actual"
		                                 * Timer0 frequency in fixed
		                                 * point. */

		mclk = (mclk >> 17) * (125 * 125);
		hclk = (hclk >> 17) * (125 * 125);
		pclk = (pclk >> 17) * (125 * 125);
		tclk = (((((tclk * 125) + 2) >> 2) * 125) + (1 << 14)) >> 15;
	} else if (!strcmp(gPESoCDeviceType, "integratorcp-io")) {
		mclk = 200000000;
		hclk = mclk / 2;
		pclk = hclk / 2;
		tclk = 100000;
	} else if (!strcmp(gPESoCDeviceType, "olocreek-io")) {
		mclk = 1000000000;
		hclk = mclk / 8;
		pclk = hclk / 2;
		tclk = pclk;
	} else if (!strcmp(gPESoCDeviceType, "omap3430sdp-io")) {
		mclk = 332000000;
		hclk =  19200000;
		pclk = hclk;
		tclk = pclk;
	} else if (!strcmp(gPESoCDeviceType, "s5i3000-io")) {
		mclk = 400000000;
		hclk = mclk / 4;
		pclk = hclk / 2;
		tclk = 100000;  /* timer is at 100khz */
	} else if (!strcmp(gPESoCDeviceType, "bcm2837-io")) {
		mclk = 1200000000;
		hclk = mclk / 4;
		pclk = hclk / 2;
		tclk = 1000000;
	} else {
		use_dt = 1;
	}

	if (use_dt) {
		/* Start with default values. */
		gPEClockFrequencyInfo.timebase_frequency_hz = 24000000;
		gPEClockFrequencyInfo.bus_clock_rate_hz = 100000000;
		gPEClockFrequencyInfo.cpu_clock_rate_hz = 400000000;

		err = DTLookupEntry(NULL, "/cpus", &cpus);
		assert(err == kSuccess);

		err = DTInitEntryIterator(cpus, &iter);
		assert(err == kSuccess);

		while (kSuccess == DTIterateEntries(&iter, &cpu)) {
			if ((kSuccess != DTGetProperty(cpu, "state", (void **)&value, &size)) ||
			    (strncmp((char*)value, "running", size) != 0)) {
				continue;
			}

			/* Find the time base frequency first. */
			if (DTGetProperty(cpu, "timebase-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.timebase_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.timebase_frequency_hz = *(uint32_t *)value;
				}
			}
			gPEClockFrequencyInfo.dec_clock_rate_hz = gPEClockFrequencyInfo.timebase_frequency_hz;

			/* Find the bus frequency next. */
			if (DTGetProperty(cpu, "bus-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.bus_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.bus_frequency_hz = *(uint32_t *)value;
				}
			}
			gPEClockFrequencyInfo.bus_frequency_min_hz = gPEClockFrequencyInfo.bus_frequency_hz;
			gPEClockFrequencyInfo.bus_frequency_max_hz = gPEClockFrequencyInfo.bus_frequency_hz;

			if (gPEClockFrequencyInfo.bus_frequency_hz < 0x100000000ULL) {
				gPEClockFrequencyInfo.bus_clock_rate_hz = gPEClockFrequencyInfo.bus_frequency_hz;
			} else {
				gPEClockFrequencyInfo.bus_clock_rate_hz = 0xFFFFFFFF;
			}

			/* Find the memory frequency next. */
			if (DTGetProperty(cpu, "memory-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.mem_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.mem_frequency_hz = *(uint32_t *)value;
				}
			}
			gPEClockFrequencyInfo.mem_frequency_min_hz = gPEClockFrequencyInfo.mem_frequency_hz;
			gPEClockFrequencyInfo.mem_frequency_max_hz = gPEClockFrequencyInfo.mem_frequency_hz;

			/* Find the peripheral frequency next. */
			if (DTGetProperty(cpu, "peripheral-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.prf_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.prf_frequency_hz = *(uint32_t *)value;
				}
			}
			gPEClockFrequencyInfo.prf_frequency_min_hz = gPEClockFrequencyInfo.prf_frequency_hz;
			gPEClockFrequencyInfo.prf_frequency_max_hz = gPEClockFrequencyInfo.prf_frequency_hz;

			/* Find the fixed frequency next. */
			if (DTGetProperty(cpu, "fixed-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.fix_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.fix_frequency_hz = *(uint32_t *)value;
				}
			}
			/* Find the cpu frequency last. */
			if (DTGetProperty(cpu, "clock-frequency", (void **)&value, &size) == kSuccess) {
				if (size == 8) {
					gPEClockFrequencyInfo.cpu_frequency_hz = *(unsigned long long *)value;
				} else {
					gPEClockFrequencyInfo.cpu_frequency_hz = *(uint32_t *)value;
				}
			}
			gPEClockFrequencyInfo.cpu_frequency_min_hz = gPEClockFrequencyInfo.cpu_frequency_hz;
			gPEClockFrequencyInfo.cpu_frequency_max_hz = gPEClockFrequencyInfo.cpu_frequency_hz;

			if (gPEClockFrequencyInfo.cpu_frequency_hz < 0x100000000ULL) {
				gPEClockFrequencyInfo.cpu_clock_rate_hz = gPEClockFrequencyInfo.cpu_frequency_hz;
			} else {
				gPEClockFrequencyInfo.cpu_clock_rate_hz = 0xFFFFFFFF;
			}
		}
	} else {
		/* Use the canned values. */
		gPEClockFrequencyInfo.timebase_frequency_hz = tclk;
		gPEClockFrequencyInfo.fix_frequency_hz = tclk;
		gPEClockFrequencyInfo.bus_frequency_hz = hclk;
		gPEClockFrequencyInfo.cpu_frequency_hz = mclk;
		gPEClockFrequencyInfo.prf_frequency_hz = pclk;

		gPEClockFrequencyInfo.bus_frequency_min_hz = gPEClockFrequencyInfo.bus_frequency_hz;
		gPEClockFrequencyInfo.bus_frequency_max_hz = gPEClockFrequencyInfo.bus_frequency_hz;
		gPEClockFrequencyInfo.cpu_frequency_min_hz = gPEClockFrequencyInfo.cpu_frequency_hz;
		gPEClockFrequencyInfo.cpu_frequency_max_hz = gPEClockFrequencyInfo.cpu_frequency_hz;
		gPEClockFrequencyInfo.prf_frequency_min_hz = gPEClockFrequencyInfo.prf_frequency_hz;
		gPEClockFrequencyInfo.prf_frequency_max_hz = gPEClockFrequencyInfo.prf_frequency_hz;

		gPEClockFrequencyInfo.dec_clock_rate_hz = gPEClockFrequencyInfo.timebase_frequency_hz;
		gPEClockFrequencyInfo.bus_clock_rate_hz = gPEClockFrequencyInfo.bus_frequency_hz;
		gPEClockFrequencyInfo.cpu_clock_rate_hz = gPEClockFrequencyInfo.cpu_frequency_hz;
	}

	/* Set the num / den pairs form the hz values. */
	gPEClockFrequencyInfo.bus_clock_rate_num = gPEClockFrequencyInfo.bus_clock_rate_hz;
	gPEClockFrequencyInfo.bus_clock_rate_den = 1;

	gPEClockFrequencyInfo.bus_to_cpu_rate_num =
	    (2 * gPEClockFrequencyInfo.cpu_clock_rate_hz) / gPEClockFrequencyInfo.bus_clock_rate_hz;
	gPEClockFrequencyInfo.bus_to_cpu_rate_den = 2;

	gPEClockFrequencyInfo.bus_to_dec_rate_num = 1;
	gPEClockFrequencyInfo.bus_to_dec_rate_den =
	    gPEClockFrequencyInfo.bus_clock_rate_hz / gPEClockFrequencyInfo.dec_clock_rate_hz;
}

vm_offset_t
pe_arm_get_soc_base_phys(void)
{
	DTEntry         entryP;
	uintptr_t       *ranges_prop;
	uint32_t        prop_size;
	char           *tmpStr;

	if (DTFindEntry("name", "arm-io", &entryP) == kSuccess) {
		if (gPESoCDeviceType == 0) {
			DTGetProperty(entryP, "device_type", (void **)&tmpStr, &prop_size);
			strlcpy(gPESoCDeviceTypeBuffer, tmpStr, SOC_DEVICE_TYPE_BUFFER_SIZE);
			gPESoCDeviceType = gPESoCDeviceTypeBuffer;

			DTGetProperty(entryP, "ranges", (void **)&ranges_prop, &prop_size);
			gPESoCBasePhys = *(ranges_prop + 1);
		}
		return gPESoCBasePhys;
	}
	return 0;
}

uint32_t
pe_arm_get_soc_revision(void)
{
	DTEntry         entryP;
	uint32_t        *value;
	uint32_t        size;

	if ((DTFindEntry("name", "arm-io", &entryP) == kSuccess)
	    && (DTGetProperty(entryP, "chip-revision", (void **)&value, &size) == kSuccess)) {
		if (size == 8) {
			return (uint32_t)*(unsigned long long *)value;
		} else {
			return *value;
		}
	}
	return 0;
}


extern void     fleh_fiq_generic(void);

#if defined(ARM_BOARD_CLASS_S5L8960X)
static struct tbd_ops    s5l8960x_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_S5L8960X) */

#if defined(ARM_BOARD_CLASS_T7000)
static struct tbd_ops    t7000_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_T7000) */

#if defined(ARM_BOARD_CLASS_S7002)
extern void     fleh_fiq_s7002(void);
extern uint32_t s7002_get_decrementer(void);
extern void     s7002_set_decrementer(uint32_t);
static struct tbd_ops    s7002_funcs = {&fleh_fiq_s7002, &s7002_get_decrementer, &s7002_set_decrementer};
#endif /* defined(ARM_BOARD_CLASS_S7002) */

#if defined(ARM_BOARD_CLASS_S8000)
static struct tbd_ops    s8000_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_T7000) */

#if defined(ARM_BOARD_CLASS_T8002)
extern void     fleh_fiq_t8002(void);
extern uint32_t t8002_get_decrementer(void);
extern void     t8002_set_decrementer(uint32_t);
static struct tbd_ops    t8002_funcs = {&fleh_fiq_t8002, &t8002_get_decrementer, &t8002_set_decrementer};
#endif /* defined(ARM_BOARD_CLASS_T8002) */

#if defined(ARM_BOARD_CLASS_T8010)
static struct tbd_ops    t8010_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_T8010) */

#if defined(ARM_BOARD_CLASS_T8011)
static struct tbd_ops    t8011_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_T8011) */

#if defined(ARM_BOARD_CLASS_T8015)
static struct tbd_ops    t8015_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_T8015) */






#if defined(ARM_BOARD_CLASS_BCM2837)
static struct tbd_ops    bcm2837_funcs = {NULL, NULL, NULL};
#endif /* defined(ARM_BOARD_CLASS_BCM2837) */

#if defined(ARM_BOARD_CLASS_MSM8994) || defined(ARM_BOARD_CLASS_MSM8916)
vm_offset_t op2_gic_dist_base = 0;
vm_offset_t op2_gic_cpu_base = 0;
uint32_t    op2_vtimer_intid = 20;
volatile uint32_t *op2_imem_reg = NULL;
volatile uint32_t *op2_ps_hold_reg = NULL;
volatile uint32_t *op2_wdt_reg = NULL;

static uint64_t op2_start_cycles = 0;
static uint32_t op2_deadline_sec = 0;
/*
 * Unconditional wall-clock cap, independent of op2_deadline. Storage I/O now
 * counts as progress, so a boot that keeps reading is never called hung -- but
 * a test cycle still has to terminate. This is that backstop.
 */
static uint32_t op2_maxboot_sec = 0;
static boolean_t op2_deadline_parsed = FALSE;

/*
 * Last moment the kernel did something observable, in CNTVCT ticks.
 *
 * op2_deadline used to be a hard budget measured from the first decrementer
 * write, so it killed a healthy boot at the buzzer exactly like a wedged one:
 * the 45 s run died inside bsd_init with the log still advancing and was
 * indistinguishable from a hang. Measuring silence instead keeps the same
 * hang detection without putting an upper bound on a boot that keeps working.
 * Every console character refreshes this (op2_ramoops_td0 in pe_serial.c), so
 * the deadline now means "no output for N seconds", which is what we actually
 * want to detect.
 */
volatile uint64_t op2_progress_cycles = 0;

/*
 * Non-zero while a diagnostic kprintf is in flight that must NOT count as
 * forward progress. A periodic liveness probe prints on a timer, so letting it
 * refresh op2_progress_cycles would disable the silence detector entirely.
 */
volatile int op2_progress_suppress = 0;

void
op2_vtimer_set_decrementer(uint32_t dec_value)
{
	/*
	 * Call accounting. If the decrementer is being written faster than
	 * dec_value ticks can elapse, the timer never reaches zero and never
	 * fires -- a livelock that looks exactly like a dead timer. B77 showed
	 * CNTV_TVAL pinned at ~192000 (10 ms) with ISTATUS clear across 170 s,
	 * which is only possible if something rewrites it at >100 Hz.
	 */
	static uint64_t op2_sd_calls = 0;
	static uint32_t op2_sd_last = 0;
	op2_sd_calls++;
	op2_sd_last = dec_value;

	/*
	 * The write to CNTV_TVAL is deliberately at the *end* of this function,
	 * not here.
	 *
	 * B78 sampled the timer right after arming it and therefore always saw
	 * a healthy freshly-armed timer: vtval pinned at ~192000, ISTATUS
	 * clear, PPI not pending. That is a property of the observation, not
	 * of the timer. Arming last means the diagnostics below read whatever
	 * state accumulated during the ~110 ms since the previous arm -- which
	 * is the interval where an expiry and a lost interrupt would show up.
	 */

	if (!op2_deadline_parsed) {
		op2_deadline_parsed = TRUE;
		PE_parse_boot_argn("op2_deadline", &op2_deadline_sec, sizeof(op2_deadline_sec));
		PE_parse_boot_argn("op2_maxboot", &op2_maxboot_sec, sizeof(op2_maxboot_sec));
		if (op2_deadline_sec > 0 || op2_maxboot_sec > 0) {
			__asm__ volatile("mrs %0, CNTVCT_EL0" : "=r"(op2_start_cycles));
			if (op2_deadline_sec > 0) {
				kprintf("OP2: hang timeout armed: reset after %u s of silence (start_cycle=0x%llx)\n",
				    op2_deadline_sec, op2_start_cycles);
			}
			if (op2_maxboot_sec > 0) {
				kprintf("OP2: hard boot cap %u s\n", op2_maxboot_sec);
			}
		}
	}
	uint64_t tpidr = 0;
	__asm__ volatile("mrs %0, TPIDR_EL1" : "=r"(tpidr));
	/* TPIDR 0 on a not-yet-attached AP: cpu_number() would deref NULL
	 * (B19 lesson). Only cpu0 ever has a zero cpu number anyway. */
	if ((op2_deadline_sec > 0 || op2_maxboot_sec > 0) && tpidr != 0 && cpu_number() == 0) {
		uint64_t now, freq, base;
		__asm__ volatile("mrs %0, CNTVCT_EL0" : "=r"(now));
		__asm__ volatile("mrs %0, CNTFRQ_EL0" : "=r"(freq));
		base = op2_progress_cycles;
		if (base == 0) {
			base = op2_start_cycles;
		}

		/*
		 * Timer/GIC health, sampled from the only code that still runs
		 * once the timer dies.
		 *
		 * B74 lost the architected timer at tick 10: "timer tick: 10"
		 * was the last one ever printed, the probe thread blocked in
		 * IOSleep(5000) never woke again, and yet this function kept
		 * being called for another 280 s because the scheduler invokes
		 * it on every context switch. Any sampler that depends on a
		 * timer is silent exactly when it is needed, so this one lives
		 * here. kprintf is safe from this context -- the hard-cap panic
		 * below already prints op2_cpu_dump_status() from the same
		 * point and produced clean output in B74.
		 *
		 * The registers distinguish the plausible causes:
		 *   CNTV_CTL.ENABLE=0      -> nothing re-armed the timer
		 *   CNTV_CTL.ISTATUS=1     -> it fired and nobody acknowledged
		 *   GICD_ISPENDR bit set   -> pending but never taken: CPU
		 *                             interface masked, or one interrupt
		 *                             is stuck active
		 *   GICD_ISACTIVER bit set -> taken and never EOI'd
		 *   DAIF.I=1               -> interrupts globally disabled
		 */
		{
			extern uint64_t op2_timer_tick_count;
			static uint64_t op2_hc_last = 0;
			static int op2_hc_n = 0;

			if (op2_hc_last == 0) {
				op2_hc_last = now;
			} else if (op2_hc_n < 40 &&
			    (now - op2_hc_last) > (freq * 10ULL)) {
				uint64_t ctl, tval, cval, cntpct, daif;
				uint64_t pctl, ptval;
				uint32_t hppir = 0, isp = 0, isa = 0, ise = 0;
				volatile uint32_t *gicd = (volatile uint32_t *)op2_gic_dist_base;
				volatile uint32_t *gicc = (volatile uint32_t *)op2_gic_cpu_base;

				op2_hc_last = now;
				op2_hc_n++;

				__asm__ volatile("mrs %0, CNTV_CTL_EL0" : "=r"(ctl));
				__asm__ volatile("mrs %0, CNTV_TVAL_EL0" : "=r"(tval));
				__asm__ volatile("mrs %0, CNTV_CVAL_EL0" : "=r"(cval));
				__asm__ volatile("mrs %0, CNTP_CTL_EL0" : "=r"(pctl));
				__asm__ volatile("mrs %0, CNTP_TVAL_EL0" : "=r"(ptval));
				__asm__ volatile("isb; mrs %0, CNTPCT_EL0" : "=r"(cntpct));
				__asm__ volatile("mrs %0, DAIF" : "=r"(daif));
				if (gicd != 0) {
					isp = gicd[0x0200 / 4];      /* GICD_ISPENDR0 */
					isa = gicd[0x0300 / 4];      /* GICD_ISACTIVER0 */
					ise = gicd[0x0100 / 4];      /* GICD_ISENABLER0 */
				}
				if (gicc != 0) {
					hppir = gicc[0x0018 / 4];    /* GICC_HPPIR */
				}

				op2_progress_suppress++;
				{
					extern uint64_t ml_get_timebase(void);
					kprintf("OP2 H: t=%llus ticks=%llu vctl=0x%llx vtval=0x%x vcval=0x%llx pctl=0x%llx ptval=0x%x cntpct=0x%llx tb=0x%llx sd=%llu sdlast=%u daif=0x%llx hppir=%u isp=0x%x isa=0x%x ise=0x%x\n",
					    (unsigned long long)((now - op2_start_cycles) /
					    (freq ? freq : 1)),
					    (unsigned long long)op2_timer_tick_count,
					    (unsigned long long)ctl,
					    (uint32_t)tval,
					    (unsigned long long)cval,
					    (unsigned long long)pctl,
					    (uint32_t)ptval,
					    (unsigned long long)cntpct,
					    (unsigned long long)ml_get_timebase(),
					    (unsigned long long)op2_sd_calls,
					    op2_sd_last,
					    (unsigned long long)daif,
					    hppir & 0x3ff, isp, isa, ise);
				}
				op2_progress_suppress--;
			}
		}

		/* Hard wall-clock cap: always ends the boot, regardless of progress. */
		if (op2_maxboot_sec > 0 && now > op2_start_cycles &&
		    (now - op2_start_cycles) > (freq * (uint64_t)op2_maxboot_sec)) {
			extern void op2_cpu_dump_status(void);
			op2_cpu_dump_status();
			panic("OP2: hard boot cap %u s reached; resetting\n", op2_maxboot_sec);
		}
#if defined(ARM64_BOARD_CONFIG_MSM8916)
		/*
		 * Storage I/O counts as progress too.
		 *
		 * Console silence is a poor hang signal once iOS is loading the
		 * system domain: launchd reads several hundred property lists
		 * and binaries without printing anything, and on this part every
		 * read is PIO at 512 bytes per command. A healthy boot can be
		 * quiet for minutes while it is demonstrably working.
		 *
		 * Treating advancing block reads as progress keeps the detector
		 * meaningful (a true hang stops reading as well as printing)
		 * without needing a multi-minute timeout.
		 */
		{
			extern uint64_t op2_emmc_blocks_read(void);
			static uint64_t op2_last_reads = 0;
			uint64_t reads = op2_emmc_blocks_read();

			if (reads != op2_last_reads) {
				op2_last_reads = reads;
				base = now;
			}
		}
#endif
		if (op2_deadline_sec > 0 && now > base &&
		    (now - base) > (freq * (uint64_t)op2_deadline_sec)) {
#if defined(ARM64_BOARD_CONFIG_MSM8994)
			extern void op2_dump_exit_ring(void);
			extern void op2_dump_spawn_ring(void);
			extern void op2_emmc_dump_stats(void);
			extern void op2_fb_dump_stats(void);
			op2_dump_exit_ring();
			op2_dump_spawn_ring();
			op2_emmc_dump_stats();
			op2_fb_dump_stats();
#endif
			extern void op2_cpu_dump_status(void);
			op2_cpu_dump_status();
			panic("OP2: no console output for %u s; resetting\n", op2_deadline_sec);
		}
	}

	/* Arm last -- see the comment at the top of this function. */
	__asm__ volatile("msr CNTV_TVAL_EL0, %0" : : "r"((uint64_t)dec_value));
}

uint32_t
op2_vtimer_get_decrementer(void)
{
	uint64_t val;
	__asm__ volatile("mrs %0, CNTV_TVAL_EL0" : "=r"(val));
	return (uint32_t)val;
}

void
op2_vtimer_enable(void)
{
	uint64_t cntv_ctl = 1; /* ENABLE = 1, IMASK = 0 */
	__asm__ volatile("msr CNTV_CTL_EL0, %0" : : "r"(cntv_ctl));
}

static struct tbd_ops msm8994_funcs = {
	.tbd_fiq_handler     = NULL,
	.tbd_get_decrementer = &op2_vtimer_get_decrementer,
	.tbd_set_decrementer = &op2_vtimer_set_decrementer,
};
#endif /* MSM8994 || MSM8916 */

vm_offset_t     gPicBase;
vm_offset_t     gTimerBase;
vm_offset_t     gSocPhys;

#if DEVELOPMENT || DEBUG
// This block contains the panic trace implementation

// These variables are local to this file, and contain the panic trace configuration information
typedef enum{
	panic_trace_disabled = 0,
	panic_trace_unused,
	panic_trace_enabled,
	panic_trace_alt_enabled,
} panic_trace_t;
static panic_trace_t bootarg_panic_trace;

// The command buffer contains the converted commands from the device tree for commanding cpu_halt, enable_trace, etc.
#define DEBUG_COMMAND_BUFFER_SIZE 256
typedef struct command_buffer_element {
	uintptr_t address;
	uint16_t destination_cpu_selector;
	uintptr_t value;
} command_buffer_element_t;
static command_buffer_element_t debug_command_buffer[DEBUG_COMMAND_BUFFER_SIZE];                // statically allocate to prevent needing alloc at runtime
static uint32_t  next_command_bufffer_entry = 0;                                                                                // index of next unused slot in debug_command_buffer

#define CPU_SELECTOR_SHIFT                              ((sizeof(int)-2)*8)
#define CPU_SELECTOR_MASK                               (0xFFFF << CPU_SELECTOR_SHIFT)
#define REGISTER_OFFSET_MASK                    (~CPU_SELECTOR_MASK)
#define REGISTER_OFFSET(register_prop)  (register_prop & REGISTER_OFFSET_MASK)
#define CPU_SELECTOR(register_offset)   (register_offset >> CPU_SELECTOR_SHIFT) // Upper 16bits holds the cpu selector
#define MAX_WINDOW_SIZE                                 0xFFFF
#define PE_ISSPACE(c)                                   (c == ' ' || c == '\t' || c == '\n' || c == '\12')
/*
 *  0x0000 - all cpus
 *  0x0001 - cpu 0
 *  0x0002 - cpu 1
 *  0x0004 - cpu 2
 *  0x0003 - cpu 0 and 1
 *  since it's 16bits, we can have up to 16 cpus
 */
#define ALL_CPUS 0x0000
#define IS_CPU_SELECTED(cpu_number, cpu_selector) (cpu_selector == ALL_CPUS ||  (cpu_selector & (1<<cpu_number) ) != 0 )

#define RESET_VIRTUAL_ADDRESS_WINDOW    0xFFFFFFFF

// Pointers into debug_command_buffer for each operation. Assumes runtime will init them to zero.
static command_buffer_element_t *cpu_halt;
static command_buffer_element_t *enable_trace;
static command_buffer_element_t *enable_alt_trace;
static command_buffer_element_t *trace_halt;

// Record which CPU is currently running one of our debug commands, so we can trap panic reentrancy to PE_arm_debug_panic_hook.
static int running_debug_command_on_cpu_number = -1;

static void
pe_init_debug_command(DTEntry entryP, command_buffer_element_t **command_buffer, const char* entry_name)
{
	uintptr_t       *reg_prop;
	uint32_t        prop_size, reg_window_size = 0, command_starting_index;
	uintptr_t       debug_reg_window = 0;

	if (command_buffer == 0) {
		return;
	}

	if (DTGetProperty(entryP, entry_name, (void **)&reg_prop, &prop_size) != kSuccess) {
		panic("pe_init_debug_command: failed to read property %s\n", entry_name);
	}

	// make sure command will fit
	if (next_command_bufffer_entry + prop_size / sizeof(uintptr_t) > DEBUG_COMMAND_BUFFER_SIZE - 1) {
		panic("pe_init_debug_command: property %s is %u bytes, command buffer only has %lu bytes remaining\n",
		    entry_name, prop_size, ((DEBUG_COMMAND_BUFFER_SIZE - 1) - next_command_bufffer_entry) * sizeof(uintptr_t));
	}

	// Hold the pointer in a temp variable and later assign it to command buffer, in case we panic while half-initialized
	command_starting_index = next_command_bufffer_entry;

	// convert to real virt addresses and stuff commands into debug_command_buffer
	for (; prop_size; reg_prop += 2, prop_size -= 2 * sizeof(uintptr_t)) {
		if (*reg_prop == RESET_VIRTUAL_ADDRESS_WINDOW) {
			debug_reg_window = 0; // Create a new window
		} else if (debug_reg_window == 0) {
			// create a window from virtual address to the specified physical address
			reg_window_size = ((uint32_t)*(reg_prop + 1));
			if (reg_window_size > MAX_WINDOW_SIZE) {
				panic("pe_init_debug_command: Command page size is %0x, exceeds the Maximum allowed page size 0f 0%x\n", reg_window_size, MAX_WINDOW_SIZE );
			}
			debug_reg_window =  ml_io_map(gSocPhys + *reg_prop, reg_window_size);
			// for debug -- kprintf("pe_init_debug_command: %s registers @ 0x%08lX for 0x%08lX\n", entry_name, debug_reg_window, *(reg_prop + 1) );
		} else {
			if ((REGISTER_OFFSET(*reg_prop) + sizeof(uintptr_t)) >= reg_window_size) {
				panic("pe_init_debug_command: Command Offset is %lx, exceeds allocated size of %x\n", REGISTER_OFFSET(*reg_prop), reg_window_size );
			}
			debug_command_buffer[next_command_bufffer_entry].address = debug_reg_window + REGISTER_OFFSET(*reg_prop);
			debug_command_buffer[next_command_bufffer_entry].destination_cpu_selector = CPU_SELECTOR(*reg_prop);
			debug_command_buffer[next_command_bufffer_entry++].value = *(reg_prop + 1);
		}
	}

	// null terminate the address field of the command to end it
	debug_command_buffer[next_command_bufffer_entry++].address = 0;

	// save pointer into table for this command
	*command_buffer = &debug_command_buffer[command_starting_index];
}

static void
pe_run_debug_command(command_buffer_element_t *command_buffer)
{
	// When both the CPUs panic, one will get stuck on the lock and the other CPU will be halted when the first executes the debug command
	simple_lock(&panic_trace_lock, LCK_GRP_NULL);
	running_debug_command_on_cpu_number = cpu_number();

	while (command_buffer && command_buffer->address) {
		if (IS_CPU_SELECTED(running_debug_command_on_cpu_number, command_buffer->destination_cpu_selector)) {
			*((volatile uintptr_t*)(command_buffer->address)) = command_buffer->value;      // register = value;
		}
		command_buffer++;
	}

	running_debug_command_on_cpu_number = -1;
	simple_unlock(&panic_trace_lock);
}


void
PE_arm_debug_enable_trace(void)
{
	switch (bootarg_panic_trace) {
	case panic_trace_enabled:
		pe_run_debug_command(enable_trace);
		break;

	case panic_trace_alt_enabled:
		pe_run_debug_command(enable_alt_trace);
		break;

	default:
		break;
	}
}

static void
PEARMDebugPanicHook(const char *str)
{
	(void)str; // not used

	// if panic trace is enabled
	if (bootarg_panic_trace != 0) {
		if (running_debug_command_on_cpu_number == cpu_number()) {
			// This is going to end badly if we don't trap, since we'd be panic-ing during our own code
			kprintf("## Panic Trace code caused the panic ##\n");
			return;  // allow the normal panic operation to occur.
		}

		// Stop tracing to freze the buffer and return to normal panic processing.
		pe_run_debug_command(trace_halt);
	}
}

void (*PE_arm_debug_panic_hook)(const char *str) = PEARMDebugPanicHook;

#else

void (*PE_arm_debug_panic_hook)(const char *str) = NULL;

#endif  // DEVELOPMENT || DEBUG

void
pe_arm_init_debug(void *args)
{
	DTEntry         entryP;
	uintptr_t       *reg_prop;
	uint32_t        prop_size;

	if (gSocPhys == 0) {
		kprintf("pe_arm_init_debug: failed to initialize gSocPhys == 0\n");
		return;
	}

	if (DTFindEntry("device_type", "cpu-debug-interface", &entryP) == kSuccess) {
		if (args != NULL) {
			if (DTGetProperty(entryP, "reg", (void **)&reg_prop, &prop_size) == kSuccess) {
				ml_init_arm_debug_interface(args, ml_io_map(gSocPhys + *reg_prop, *(reg_prop + 1)));
			}
#if DEVELOPMENT || DEBUG
			// When args != NULL, this means we're being called from arm_init on the boot CPU.
			// This controls one-time initialization of the Panic Trace infrastructure

			simple_lock_init(&panic_trace_lock, 0); //assuming single threaded mode

			// Panic_halt is deprecated. Please use panic_trace istead.
			unsigned int temp_bootarg_panic_trace;
			if (PE_parse_boot_argn("panic_trace", &temp_bootarg_panic_trace, sizeof(temp_bootarg_panic_trace)) ||
			    PE_parse_boot_argn("panic_halt", &temp_bootarg_panic_trace, sizeof(temp_bootarg_panic_trace))) {
				kprintf("pe_arm_init_debug: panic_trace=%d\n", temp_bootarg_panic_trace);

				// Prepare debug command buffers.
				pe_init_debug_command(entryP, &cpu_halt, "cpu_halt");
				pe_init_debug_command(entryP, &enable_trace, "enable_trace");
				pe_init_debug_command(entryP, &enable_alt_trace, "enable_alt_trace");
				pe_init_debug_command(entryP, &trace_halt, "trace_halt");

				// now that init's are done, enable the panic halt capture (allows pe_init_debug_command to panic normally if necessary)
				bootarg_panic_trace = temp_bootarg_panic_trace;

				// start tracing now if enabled
				PE_arm_debug_enable_trace();
			}
#endif
		}
	} else {
		kprintf("pe_arm_init_debug: failed to find cpu-debug-interface\n");
	}
}

static uint32_t
pe_arm_map_interrupt_controller(void)
{
	DTEntry         entryP;
	uintptr_t       *reg_prop;
	uint32_t        prop_size;
	vm_offset_t     soc_phys = 0;

	gSocPhys = pe_arm_get_soc_base_phys();

	soc_phys = gSocPhys;
	kprintf("pe_arm_map_interrupt_controller: soc_phys:  0x%lx\n", (unsigned long)soc_phys);
	if (soc_phys == 0) {
		return 0;
	}

	/* First, check for standard ADT /arm-io/gic */
	if (DTLookupEntry(NULL, "/arm-io/gic", &entryP) == kSuccess) {
		uint64_t *reg64 = NULL;
		uint32_t *vtimer_prop = NULL;
		uint32_t vtimer_size = 0;

		kprintf("pe_arm_map_interrupt_controller: found /arm-io/gic\n");
		if (DTGetProperty(entryP, "reg", (void **)&reg64, &prop_size) == kSuccess && prop_size >= 4 * sizeof(uint64_t)) {
			vm_offset_t gicd_phys = soc_phys + (vm_offset_t)reg64[0];
			vm_size_t   gicd_size = (vm_size_t)reg64[1];
			vm_offset_t gicc_phys = soc_phys + (vm_offset_t)reg64[2];
			vm_size_t   gicc_size = (vm_size_t)reg64[3];

			uint32_t vtimer_intid = 0;
			if (DTGetProperty(entryP, "virtual-timer-intid", (void **)&vtimer_prop, &vtimer_size) == kSuccess && vtimer_size == sizeof(uint32_t)) {
				vtimer_intid = *vtimer_prop;
			}

			kprintf("GICv2 [ADT]: GICD PA=0x%lx (sz=0x%lx), GICC PA=0x%lx (sz=0x%lx), vtimer_intid=%u\n",
			    (unsigned long)gicd_phys, (unsigned long)gicd_size,
			    (unsigned long)gicc_phys, (unsigned long)gicc_size,
			    vtimer_intid);

			op2_vtimer_intid = vtimer_intid;
			op2_gic_dist_base = ml_io_map(gicd_phys, gicd_size);
			op2_gic_cpu_base  = ml_io_map(gicc_phys, gicc_size);
			kprintf("GICv2 [ADT]: Mapped GICD VA=0x%lx, GICC VA=0x%lx, vtimer_intid=%u\n",
			    (unsigned long)op2_gic_dist_base, (unsigned long)op2_gic_cpu_base, op2_vtimer_intid);

			if (op2_gic_dist_base != 0) {
				volatile uint32_t *gicd = (volatile uint32_t *)op2_gic_dist_base;
				uint32_t gicd_ctlr  = gicd[0];           /* 0x000: GICD_CTLR */
				uint32_t gicd_typer = gicd[1];           /* 0x004: GICD_TYPER */
				uint32_t gicd_iidr  = gicd[2];           /* 0x008: GICD_IIDR */
				uint32_t it_lines   = (gicd_typer & 0x1f);
				uint32_t max_irqs   = 32 * (it_lines + 1);
				uint32_t cpu_count  = ((gicd_typer >> 5) & 0x7) + 1;

				kprintf("GICv2 [INIT]: GICD_CTLR=0x%08x, GICD_TYPER=0x%08x (max_irqs=%u, cpus=%u), GICD_IIDR=0x%08x\n",
				    gicd_ctlr, gicd_typer, max_irqs, cpu_count, gicd_iidr);
			}

			if (op2_gic_cpu_base != 0) {
				volatile uint32_t *gicc = (volatile uint32_t *)op2_gic_cpu_base;
				uint32_t gicc_ctlr = gicc[0];             /* 0x000: GICC_CTLR */
				uint32_t gicc_pmr  = gicc[1];             /* 0x004: GICC_PMR */
				uint32_t gicc_iidr = gicc[0x0fc / 4];     /* 0x0fc: GICC_IIDR */
				kprintf("GICv2 [INIT]: GICC_CTLR=0x%08x, GICC_PMR=0x%08x, GICC_IIDR=0x%08x\n",
				    gicc_ctlr, gicc_pmr, gicc_iidr);
			}

			DTEntry uart_entry;
			if (DTFindEntry("name", "uart0", &uart_entry) != kSuccess) {
#if defined(ARM_BOARD_CLASS_MSM8916)
				op2_imem_reg = (volatile uint32_t *)ml_io_map(0x08600000, 0x1000);
				op2_ps_hold_reg = (volatile uint32_t *)ml_io_map(0x004ab000, 0x1000);
				op2_wdt_reg = (volatile uint32_t *)ml_io_map(0x00b017000, 0x1000);
#else
				op2_imem_reg = (volatile uint32_t *)ml_io_map(0xfe87f000, 0x1000);
				op2_ps_hold_reg = (volatile uint32_t *)ml_io_map(0xfc4ab000, 0x1000);
				op2_wdt_reg = (volatile uint32_t *)ml_io_map(0xf9017000, 0x1000);
#endif
				kprintf("OP2: early mapped IMEM=0x%lx, PS_HOLD=0x%lx, WDT=0x%lx\n",
				    (unsigned long)(uintptr_t)op2_imem_reg,
				    (unsigned long)(uintptr_t)op2_ps_hold_reg,
				    (unsigned long)(uintptr_t)op2_wdt_reg);
			}

			return 1;
		}
	}

	if (DTFindEntry("interrupt-controller", "master", &entryP) == kSuccess) {
		kprintf("pe_arm_map_interrupt_controller: found interrupt-controller\n");
		DTGetProperty(entryP, "reg", (void **)&reg_prop, &prop_size);
		gPicBase = ml_io_map(soc_phys + *reg_prop, *(reg_prop + 1));
		kprintf("pe_arm_map_interrupt_controller: gPicBase: 0x%lx\n", (unsigned long)gPicBase);
	}
	if (gPicBase == 0) {
		kprintf("pe_arm_map_interrupt_controller: failed to find the interrupt-controller.\n");
		return 0;
	}

	if (DTFindEntry("device_type", "timer", &entryP) == kSuccess) {
		kprintf("pe_arm_map_interrupt_controller: found timer\n");
		DTGetProperty(entryP, "reg", (void **)&reg_prop, &prop_size);
		gTimerBase = ml_io_map(soc_phys + *reg_prop, *(reg_prop + 1));
		kprintf("pe_arm_map_interrupt_controller: gTimerBase: 0x%lx\n", (unsigned long)gTimerBase);
	}
	if (gTimerBase == 0) {
		kprintf("pe_arm_map_interrupt_controller: failed to find the timer.\n");
		return 0;
	}

	return 1;
}

uint32_t
pe_arm_init_interrupts(void *args)
{
	kprintf("pe_arm_init_interrupts: args: %p\n", args);

	/* Set up mappings for interrupt controller and possibly timers (if they haven't been set up already) */
	if (args != NULL) {
		if (!pe_arm_map_interrupt_controller()) {
			return 0;
		}
	}

	return pe_arm_init_timer(args);
}

static uint32_t
pe_arm_init_timer(void *args)
{
	vm_offset_t     pic_base = 0;
	vm_offset_t     timer_base = 0;
	vm_offset_t     soc_phys;
	vm_offset_t     eoi_addr = 0;
	uint32_t        eoi_value = 0;
	struct tbd_ops  generic_funcs = {&fleh_fiq_generic, NULL, NULL};
	tbd_ops_t       tbd_funcs = &generic_funcs;

	/* The SoC headers expect to use pic_base, timer_base, etc... */
	pic_base = gPicBase;
	timer_base = gTimerBase;
	soc_phys = gSocPhys;

#if defined(ARM_BOARD_CLASS_S5L8960X)
	if (!strcmp(gPESoCDeviceType, "s5l8960x-io")) {
		tbd_funcs = &s5l8960x_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_T7000)
	if (!strcmp(gPESoCDeviceType, "t7000-io") ||
	    !strcmp(gPESoCDeviceType, "t7001-io")) {
		tbd_funcs = &t7000_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_S7002)
	if (!strcmp(gPESoCDeviceType, "s7002-io")) {
#ifdef ARM_BOARD_WFE_TIMEOUT_NS
		// Enable the WFE Timer
		rPMGR_EVENT_TMR_PERIOD = ((uint64_t)(ARM_BOARD_WFE_TIMEOUT_NS) *gPEClockFrequencyInfo.timebase_frequency_hz) / NSEC_PER_SEC;
		rPMGR_EVENT_TMR = rPMGR_EVENT_TMR_PERIOD;
		rPMGR_EVENT_TMR_CTL = PMGR_EVENT_TMR_CTL_EN;
#endif /* ARM_BOARD_WFE_TIMEOUT_NS */

		rPMGR_INTERVAL_TMR = 0x7FFFFFFF;
		rPMGR_INTERVAL_TMR_CTL = PMGR_INTERVAL_TMR_CTL_EN | PMGR_INTERVAL_TMR_CTL_CLR_INT;

		eoi_addr = timer_base;
		eoi_value = PMGR_INTERVAL_TMR_CTL_EN | PMGR_INTERVAL_TMR_CTL_CLR_INT;
		tbd_funcs = &s7002_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_S8000)
	if (!strcmp(gPESoCDeviceType, "s8000-io") ||
	    !strcmp(gPESoCDeviceType, "s8001-io")) {
		tbd_funcs = &s8000_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_T8002)
	if (!strcmp(gPESoCDeviceType, "t8002-io") ||
	    !strcmp(gPESoCDeviceType, "t8004-io")) {
		/* Enable the Decrementer */
		aic_write32(kAICTmrCnt, 0x7FFFFFFF);
		aic_write32(kAICTmrCfg, kAICTmrCfgEn);
		aic_write32(kAICTmrIntStat, kAICTmrIntStatPct);
#ifdef ARM_BOARD_WFE_TIMEOUT_NS
		// Enable the WFE Timer
		rPMGR_EVENT_TMR_PERIOD = ((uint64_t)(ARM_BOARD_WFE_TIMEOUT_NS) *gPEClockFrequencyInfo.timebase_frequency_hz) / NSEC_PER_SEC;
		rPMGR_EVENT_TMR = rPMGR_EVENT_TMR_PERIOD;
		rPMGR_EVENT_TMR_CTL = PMGR_EVENT_TMR_CTL_EN;
#endif /* ARM_BOARD_WFE_TIMEOUT_NS */

		eoi_addr = pic_base;
		eoi_value = kAICTmrIntStatPct;
		tbd_funcs = &t8002_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_T8010)
	if (!strcmp(gPESoCDeviceType, "t8010-io")) {
		tbd_funcs = &t8010_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_T8011)
	if (!strcmp(gPESoCDeviceType, "t8011-io")) {
		tbd_funcs = &t8011_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_T8015)
	if (!strcmp(gPESoCDeviceType, "t8015-io")) {
		tbd_funcs = &t8015_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_BCM2837)
	if (!strcmp(gPESoCDeviceType, "bcm2837-io")) {
		tbd_funcs = &bcm2837_funcs;
	} else
#endif
#if defined(ARM_BOARD_CLASS_MSM8994) || defined(ARM_BOARD_CLASS_MSM8916)
	if (!strcmp(gPESoCDeviceType, "op2-io") || !strcmp(gPESoCDeviceType, "msm8994-io") ||
	    !strcmp(gPESoCDeviceType, "vivo-io") || !strcmp(gPESoCDeviceType, "msm8916-io")) {
		if (op2_gic_dist_base && op2_gic_cpu_base) {
			volatile uint32_t *gicd = (volatile uint32_t *)op2_gic_dist_base;
			volatile uint32_t *gicc = (volatile uint32_t *)op2_gic_cpu_base;

			/* Ensure vtimer is Group 1 (non-secure) */
			gicd[0x0080 / 4] |= (1U << op2_vtimer_intid);

			/* Set priority to 0x80 */
			volatile uint8_t *priority = (volatile uint8_t *)(op2_gic_dist_base + 0x0400);
			priority[op2_vtimer_intid] = 0x80;

			/* Enable vtimer interrupt in GIC distributor */
			gicd[0x0100 / 4] = (1U << op2_vtimer_intid);

			/* Enable distributor Group 0 and Group 1 */
			gicd[0x0000 / 4] |= 3;

			/* Configure CPU interface */
			gicc[0x0004 / 4] = 0xf0; /* PMR: unmask priority 0x80 */
			gicc[0x0008 / 4] = 0;    /* BPR: binary point 0 */
			/*
			 * CTLR: EnableGrp0 | EnableGrp1 | AckCtl, and NOT FIQEn.
			 *
			 * This used to be 0xf, which also sets FIQEn (bit 3). The
			 * vtimer is put in Group 1 above (IGROUPR0 bit 20), and
			 * with FIQEn set, Group 1 interrupts are signalled as FIQ
			 * instead of IRQ. That silently swallowed the timer: B76
			 * and B78 both froze at ~320 ticks with the timer armed and
			 * ISTATUS clear at every sample, while the system kept
			 * running on the last time it had.
			 *
			 * Nothing in this port can handle an FIQ -- tbd_fiq_handler
			 * is NULL for msm8994_funcs, and the arm64 vectors branch
			 * to fleh_fiq/fleh_fiq_sp1, which are not defined anywhere
			 * in this tree. LK's own known-good value here was 0x1,
			 * i.e. FIQEn clear.
			 */
			gicc[0x0000 / 4] = 0x7;  /* CTLR: EnableGrp0, EnableGrp1, AckCtl */


			/* Arm and enable CNTV */
			uint32_t init_tick = (uint32_t)(gPEClockFrequencyInfo.timebase_frequency_hz / 100); /* 10ms */
			if (init_tick == 0) init_tick = 192000;
			op2_vtimer_set_decrementer(init_tick);
			op2_vtimer_enable();

			uint64_t cntv_ctl_rb = 0, cntv_tval_rb = 0, cntvct_rb = 0;
			__asm__ volatile("mrs %0, CNTV_CTL_EL0" : "=r"(cntv_ctl_rb));
			__asm__ volatile("mrs %0, CNTV_TVAL_EL0" : "=r"(cntv_tval_rb));
			__asm__ volatile("mrs %0, CNTVCT_EL0" : "=r"(cntvct_rb));

			kprintf("GICv2 [TIMER]: Configured vtimer_intid=%u, enabled CNTV (init_tick=%u, ctl=0x%llx, tval=%lld, ct=%llu)\n",
			    op2_vtimer_intid, init_tick, (unsigned long long)cntv_ctl_rb, (long long)cntv_tval_rb, (unsigned long long)cntvct_rb);
			kprintf("GICv2 [TIMER]: GICD_ISENABLER0=0x%08x, GICD_ISPENDR0=0x%08x, GICC_CTLR=0x%08x, GICC_PMR=0x%08x\n",
			    gicd[0x0100 / 4], gicd[0x0200 / 4], gicc[0x0000 / 4], gicc[0x0004 / 4]);
		}
		tbd_funcs = &msm8994_funcs;
	} else
#endif
	return 0;

	if (args != NULL) {
		ml_init_timebase(args, tbd_funcs, eoi_addr, eoi_value);
	}

	return 1;
}

/*
 * Per-CPU timer bring-up for secondary CPUs.
 *
 * This was MSM8994-only, and that omission is what stalled the boot.
 * GICD_ISENABLER0 and GICC_* are banked per CPU, so enabling the vtimer
 * PPI from CPU 0 does nothing for CPU 1. Without this, CPU 1 came up with
 * no vtimer interrupt at all -- and because the XNU timer queue lives in
 * cpu_data (cpu_data_ptr->rtclock_timer), a thread that blocked on CPU 1
 * left its timeout stranded in a queue that could never expire.
 *
 * B79 shows the result: the probe printed t=5s, completed that whole
 * iteration, then never woke from IOSleep(5000). By t=20 the decrementer
 * on CPU 0 was armed to DECREMENTER_MAX (vtval=0x7fdb622e) because its
 * queue was empty, while the probe's timer sat unreachable on CPU 1.
 */
#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)

void op2_secondary_cpu_init(void)
{
	/* B19 step tags: lock-free console lines so the exact killer MMIO
	 * is readable from recovery even if both cores die. */
	extern void op2_ramoops_ap_write(const char *s);
	if (op2_gic_dist_base != 0) {
		volatile uint32_t *gicd = (volatile uint32_t *)op2_gic_dist_base;
		/* Group 1 (non-secure) for banked PPI vtimer and SGI 1 */
		gicd[0x0080 / 4] |= (1U << op2_vtimer_intid) | (1U << 1);
		op2_ramoops_ap_write("APG1\n");
		volatile uint8_t *priority = (volatile uint8_t *)(op2_gic_dist_base + 0x0400);
		priority[op2_vtimer_intid] = 0x80;
		priority[1] = 0x80;
		op2_ramoops_ap_write("APG2\n");
		/* Enable banked PPI vtimer and SGI 1 */
		gicd[0x0100 / 4] |= (1U << op2_vtimer_intid) | (1U << 1);
		__asm__ volatile("dmb sy" ::: "memory");
		op2_ramoops_ap_write("APG3\n");
	}

	if (op2_gic_cpu_base != 0) {
		volatile uint32_t *gicc = (volatile uint32_t *)op2_gic_cpu_base;
		gicc[0x0004 / 4] = 0xf0;
		gicc[0x0008 / 4] = 0;
		/* 0x7, not 0xf: FIQEn must stay clear or the Group 1
		 * vtimer is signalled as FIQ, which nothing here handles.
		 * Must match the boot CPU's GICC_CTLR. */
		gicc[0x0000 / 4] = 0x7;
		__asm__ volatile("dmb sy" ::: "memory");
		op2_ramoops_ap_write("APG4\n");
	}

	uint32_t init_tick = (uint32_t)(gPEClockFrequencyInfo.timebase_frequency_hz / 100);
	if (init_tick == 0) init_tick = 192000;
	op2_vtimer_set_decrementer(init_tick);
	op2_vtimer_enable();
	op2_ramoops_ap_write("APG5\n");

	uint32_t cpu_id = cpu_number();
	kprintf("OP2: Secondary CPU %u initialized GICv2 and vtimer\n", cpu_id);
}
#endif
