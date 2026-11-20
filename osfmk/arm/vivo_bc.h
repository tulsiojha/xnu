/*
 * vivo Y21L bring-up breadcrumbs.
 *
 * Throwaway instrumentation for the MSM8916 port: fixed DRAM cells that early
 * boot writes and the boot shim replays on the following boot, because XNU's
 * own console does not exist yet at these points.
 *
 * Three independent slots, one per phase, deliberately NOT a single last-value
 * cell. With one slot, a tag written later erases the evidence of an earlier
 * one, and PE_parse_boot_argn alone is called a dozen times during arm_init -
 * so "last tag was 0x88a6" could not distinguish "died in
 * kernel_early_bootstrap" from "died much later, just before printf_init".
 * Keeping the phases in separate slots means the replay shows how far EACH
 * phase got, simultaneously.
 *
 * Location: PA 0x90000038/0x90000040/0x90000048 - the same cache line as the
 * assembly tags at 0x90000000, which is the only region on this device proven
 * both writable and free of XNU clobbering. Two other choices were tried and
 * rejected: 0x90b00000 is readable but XNU overwrites it with code late in
 * boot, 0xbed00000 reads back all-ones, and 0x90002000/0x90000100 lie in the
 * page below the kernel image that XNU evidently reuses.
 *
 * Through the kernel mapping these are virtBase + 0x38/0x40/0x48 =
 * 0xfffffff007000038/40/48 for this build's virtBase/physBase
 * (0xfffffff007000000 / 0x90000000).
 *
 * The cache clean is mandatory, not decorative. By the time arm_init runs the
 * D-cache is live, so a plain store sits dirty in L1/L2 and the watchdog reset
 * discards it; on the next boot that is indistinguishable from a fault. Note
 * the newline separators rather than ';': clang's integrated assembler treats
 * ';' in an inline-asm string as a comment, which silently reduced an earlier
 * version of this macro to a lone `dsb` - the reason every post-MMU tag was
 * being lost.
 */
#ifndef _ARM_VIVO_BC_H_
#define _ARM_VIVO_BC_H_

#if defined(__arm64__) && defined(ARM64_BOARD_CONFIG_MSM8916)

#define VIVO_BC_KVA 0xFFFFFFF007000000ULL

/* slot 0: arm_init up to rtclock_early_init, plus cpu_init
 * slot 1: arm_init from processor_bootstrap through printf_init
 * slot 2: kernel_early_bootstrap                                      */
#define VIVO_BC(slot, v) do {                                                \
	volatile uint64_t *bc_ =                                             \
	    (volatile uint64_t *)(VIVO_BC_KVA + 0x38ULL + 8ULL * (slot));     \
	bc_[0] = (uint64_t)(v);                                              \
	__asm__ volatile("dsb sy" ::: "memory");                             \
	__asm__ volatile("dc civac, %0" :: "r"(bc_) : "memory");             \
	__asm__ volatile("dsb sy" ::: "memory");                             \
} while (0)

#else
#define VIVO_BC(slot, v) do { } while (0)
#endif

#endif /* _ARM_VIVO_BC_H_ */
