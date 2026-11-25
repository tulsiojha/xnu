/*
 * Copyright (c) 2012-2016 Apple Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

#include <arm/caches_internal.h>
#include <arm/cpu_data.h>
#include <arm/cpu_data_internal.h>
#include <arm/misc_protos.h>
#include <arm/thread.h>
#include <arm/rtclock.h>
#include <arm/machine_cpu.h>
#include <arm/trap.h> /* for IS_ARM_GDB_TRAP() et al */
#include <arm64/proc_reg.h>
#include <arm64/machine_machdep.h>
#include <arm64/monotonic.h>

#include <kern/debug.h>
#include <kern/thread.h>
#include <kern/task.h>
#include <ipc/ipc_entry.h>
#include <ipc/ipc_port.h>
#include <ipc/ipc_space.h>
#include <mach/exception.h>
#include <mach/vm_types.h>
#include <mach/machine/thread_status.h>

#include <machine/atomic.h>
#include <machine/machlimits.h>

#include <pexpert/arm/protos.h>

#include <vm/vm_page.h>
#include <vm/pmap.h>
#include <vm/vm_fault.h>
#include <vm/vm_kern.h>

#include <sys/kdebug.h>
#include <kperf/kperf.h>

#include <kern/policy_internal.h>

/*
 * Total architected-timer interrupts taken since boot.
 *
 * File scope rather than a local static so the hang path can report it.
 * op2_vtimer_set_decrementer() keeps running for hundreds of seconds after
 * the timer itself stops (the scheduler calls it on every context switch),
 * and that is the only place left that can still observe the failure.
 */
uint64_t op2_timer_tick_count = 0;
#if CONFIG_TELEMETRY
#include <kern/telemetry.h>
#endif

#include <prng/random.h>

#ifndef __arm64__
#error Should only be compiling for arm64.
#endif

#define TEST_CONTEXT32_SANITY(context) \
	(context->ss.ash.flavor == ARM_SAVED_STATE32 && context->ss.ash.count == ARM_SAVED_STATE32_COUNT && \
	 context->ns.nsh.flavor == ARM_NEON_SAVED_STATE32 && context->ns.nsh.count == ARM_NEON_SAVED_STATE32_COUNT)

#define TEST_CONTEXT64_SANITY(context) \
	(context->ss.ash.flavor == ARM_SAVED_STATE64 && context->ss.ash.count == ARM_SAVED_STATE64_COUNT && \
	 context->ns.nsh.flavor == ARM_NEON_SAVED_STATE64 && context->ns.nsh.count == ARM_NEON_SAVED_STATE64_COUNT)

#define ASSERT_CONTEXT_SANITY(context) \
	assert(TEST_CONTEXT32_SANITY(context) || TEST_CONTEXT64_SANITY(context))


#define COPYIN(src, dst, size)                                  \
	(PSR64_IS_KERNEL(get_saved_state_cpsr(state)))  ?   \
	        copyin_kern(src, dst, size)                     \
	:                                                       \
	        copyin(src, dst, size)

#define COPYOUT(src, dst, size)                                 \
	(PSR64_IS_KERNEL(get_saved_state_cpsr(state)))  ?   \
	        copyout_kern(src, dst, size)                    \
	:                                                       \
	        copyout(src, dst, size)

// Below is for concatenating a string param to a string literal
#define STR1(x) #x
#define STR(x) STR1(x)

void panic_with_thread_kernel_state(const char *msg, arm_saved_state_t *ss);

void sleh_synchronous_sp1(arm_context_t *, uint32_t, vm_offset_t);
void sleh_synchronous(arm_context_t *, uint32_t, vm_offset_t);
void sleh_irq(arm_saved_state_t *);
void sleh_fiq(arm_saved_state_t *);
void sleh_serror(arm_context_t *context, uint32_t esr, vm_offset_t far);
void sleh_invalid_stack(arm_context_t *context, uint32_t esr, vm_offset_t far);

static void sleh_interrupt_handler_prologue(arm_saved_state_t *, unsigned int type);
static void sleh_interrupt_handler_epilogue(void);

static void handle_svc(arm_saved_state_t *);
static void handle_mach_absolute_time_trap(arm_saved_state_t *);
static void handle_mach_continuous_time_trap(arm_saved_state_t *);

static void handle_msr_trap(arm_saved_state_t *state, uint32_t iss);

extern kern_return_t arm_fast_fault(pmap_t, vm_map_address_t, vm_prot_t, boolean_t);

static void handle_uncategorized(arm_saved_state_t *, boolean_t);
static void handle_breakpoint(arm_saved_state_t *);

typedef void (*abort_inspector_t)(uint32_t, fault_status_t *, vm_prot_t *);
static void inspect_instruction_abort(uint32_t, fault_status_t *, vm_prot_t *);
static void inspect_data_abort(uint32_t, fault_status_t *, vm_prot_t *);

static int is_vm_fault(fault_status_t);
static int is_translation_fault(fault_status_t);
static int is_alignment_fault(fault_status_t);

typedef void (*abort_handler_t)(arm_saved_state_t *, uint32_t, vm_offset_t, fault_status_t, vm_prot_t, vm_offset_t);
static void handle_user_abort(arm_saved_state_t *, uint32_t, vm_offset_t, fault_status_t, vm_prot_t, vm_offset_t);
static void handle_kernel_abort(arm_saved_state_t *, uint32_t, vm_offset_t, fault_status_t, vm_prot_t, vm_offset_t);

static void handle_pc_align(arm_saved_state_t *ss);
static void handle_sp_align(arm_saved_state_t *ss);
static void handle_sw_step_debug(arm_saved_state_t *ss);
static void handle_wf_trap(arm_saved_state_t *ss);

static void handle_watchpoint(vm_offset_t fault_addr);

static void handle_abort(arm_saved_state_t *, uint32_t, vm_offset_t, vm_offset_t, abort_inspector_t, abort_handler_t);

static void handle_user_trapped_instruction32(arm_saved_state_t *, uint32_t esr);

static void handle_simd_trap(arm_saved_state_t *, uint32_t esr);

extern void mach_kauth_cred_uthread_update(void);
void   mach_syscall_trace_exit(unsigned int retval, unsigned int call_number);

extern int proc_selfpid(void);
extern void proc_selfname(char * buf, int size);
extern arm_saved_state_t *get_user_regs(thread_t);

void op2_log_user_state(const char *prefix, int pid, const char *comm);
boolean_t op2_crash_budget(const char *comm);

/*
 * ---- AES instruction emulation (MSM8916) ------------------------------
 *
 * This Cortex-A53 reports AES=0 in ID_AA64ISAR0_EL1: Qualcomm implemented
 * the ARMv8 crypto extensions on MSM8994 (Snapdragon 810) but not on
 * MSM8916 (Snapdragon 410). Every Apple ARM64 part has them, so iOS
 * binaries emit AESE/AESD/AESMC/AESIMC unconditionally.
 *
 * Without this, iOS 12 launchd dies on its first corecrypto call:
 *   USER_BAD_INSTR pc=... code=0x4e284887   (AESE V7.16B, V4.16B)
 *   -> libcorecrypto.dylib + 0x16624
 *
 * The exception vector's SAVE_ALL already stores q0-q31, FPSR and FPCR into
 * arm_context_t.ns, and RESTORE_ALL puts them back on the way out. So the
 * operand state is captured for us: we only rewrite the destination vector
 * and step the PC past the 4-byte instruction.
 *
 * Operand layout follows the ARM ARM: the 128-bit vector is a 4x4 byte
 * matrix in column-major order, so state[row][col] lives at col*4 + row.
 *
 *   AESE   Vd, Vn : Vd = ShiftRows(SubBytes(Vd EOR Vn))
 *   AESD   Vd, Vn : Vd = InvShiftRows(InvSubBytes(Vd EOR Vn))
 *   AESMC  Vd, Vn : Vd = MixColumns(Vn)
 *   AESIMC Vd, Vn : Vd = InvMixColumns(Vn)
 *
 * The XOR comes FIRST, before SubBytes, and Vd is an input as well as the
 * destination. This is the ARM "AddRoundKey first" convention: one AESE
 * followed by one AESMC is exactly one FIPS-197 round. The reason ARM can
 * expand keys with `aese key, zero` is precisely that the XOR is a no-op
 * against a zero operand -- under an XOR-after convention that idiom would
 * produce nonsense.
 *
 * This detail was wrong in the first version of this code, which XORed after
 * ShiftRows. The self-test passed anyway because its expected values came
 * from the same wrong model, and cc_fips_test caught it:
 *
 *   FIPSPOST_USER ... fipspost_post_aes_ecb:37: FAILED: encrypt
 *
 * The self-test below is now a full FIPS-197 C.1 AES-128 ECB encryption, so
 * it cannot pass unless the convention is right.
 */
#define OP2_AESE_BASE    0x4e284800u
#define OP2_AESD_BASE    0x4e285800u
#define OP2_AESMC_BASE   0x4e286800u
#define OP2_AESIMC_BASE  0x4e287800u
#define OP2_AES_MASK     0xfffffc00u

static const uint8_t op2_aes_sbox[256] = {
	0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5,
	0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
	0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0,
	0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
	0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc,
	0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
	0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a,
	0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
	0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0,
	0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
	0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b,
	0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
	0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85,
	0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
	0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5,
	0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
	0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17,
	0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
	0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88,
	0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
	0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c,
	0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
	0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9,
	0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
	0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6,
	0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
	0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e,
	0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
	0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94,
	0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
	0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68,
	0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
};

static const uint8_t op2_aes_inv_sbox[256] = {
	0x52, 0x09, 0x6a, 0xd5, 0x30, 0x36, 0xa5, 0x38,
	0xbf, 0x40, 0xa3, 0x9e, 0x81, 0xf3, 0xd7, 0xfb,
	0x7c, 0xe3, 0x39, 0x82, 0x9b, 0x2f, 0xff, 0x87,
	0x34, 0x8e, 0x43, 0x44, 0xc4, 0xde, 0xe9, 0xcb,
	0x54, 0x7b, 0x94, 0x32, 0xa6, 0xc2, 0x23, 0x3d,
	0xee, 0x4c, 0x95, 0x0b, 0x42, 0xfa, 0xc3, 0x4e,
	0x08, 0x2e, 0xa1, 0x66, 0x28, 0xd9, 0x24, 0xb2,
	0x76, 0x5b, 0xa2, 0x49, 0x6d, 0x8b, 0xd1, 0x25,
	0x72, 0xf8, 0xf6, 0x64, 0x86, 0x68, 0x98, 0x16,
	0xd4, 0xa4, 0x5c, 0xcc, 0x5d, 0x65, 0xb6, 0x92,
	0x6c, 0x70, 0x48, 0x50, 0xfd, 0xed, 0xb9, 0xda,
	0x5e, 0x15, 0x46, 0x57, 0xa7, 0x8d, 0x9d, 0x84,
	0x90, 0xd8, 0xab, 0x00, 0x8c, 0xbc, 0xd3, 0x0a,
	0xf7, 0xe4, 0x58, 0x05, 0xb8, 0xb3, 0x45, 0x06,
	0xd0, 0x2c, 0x1e, 0x8f, 0xca, 0x3f, 0x0f, 0x02,
	0xc1, 0xaf, 0xbd, 0x03, 0x01, 0x13, 0x8a, 0x6b,
	0x3a, 0x91, 0x11, 0x41, 0x4f, 0x67, 0xdc, 0xea,
	0x97, 0xf2, 0xcf, 0xce, 0xf0, 0xb4, 0xe6, 0x73,
	0x96, 0xac, 0x74, 0x22, 0xe7, 0xad, 0x35, 0x85,
	0xe2, 0xf9, 0x37, 0xe8, 0x1c, 0x75, 0xdf, 0x6e,
	0x47, 0xf1, 0x1a, 0x71, 0x1d, 0x29, 0xc5, 0x89,
	0x6f, 0xb7, 0x62, 0x0e, 0xaa, 0x18, 0xbe, 0x1b,
	0xfc, 0x56, 0x3e, 0x4b, 0xc6, 0xd2, 0x79, 0x20,
	0x9a, 0xdb, 0xc0, 0xfe, 0x78, 0xcd, 0x5a, 0xf4,
	0x1f, 0xdd, 0xa8, 0x33, 0x88, 0x07, 0xc7, 0x31,
	0xb1, 0x12, 0x10, 0x59, 0x27, 0x80, 0xec, 0x5f,
	0x60, 0x51, 0x7f, 0xa9, 0x19, 0xb5, 0x4a, 0x0d,
	0x2d, 0xe5, 0x7a, 0x9f, 0x93, 0xc9, 0x9c, 0xef,
	0xa0, 0xe0, 0x3b, 0x4d, 0xae, 0x2a, 0xf5, 0xb0,
	0xc8, 0xeb, 0xbb, 0x3c, 0x83, 0x53, 0x99, 0x61,
	0x17, 0x2b, 0x04, 0x7e, 0xba, 0x77, 0xd6, 0x26,
	0xe1, 0x69, 0x14, 0x63, 0x55, 0x21, 0x0c, 0x7d,
};

static uint8_t
op2_aes_xtime(uint8_t x)
{
	return (uint8_t)((uint8_t)(x << 1) ^ ((x & 0x80) ? 0x1b : 0x00));
}

static void
op2_aes_sub_bytes(uint8_t *s, const uint8_t *box)
{
	for (int i = 0; i < 16; i++) {
		s[i] = box[s[i]];
	}
}

static void
op2_aes_shift_rows(uint8_t *s, boolean_t inverse)
{
	uint8_t t[16];

	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			int srcc = inverse ? ((c - r + 4) & 3) : ((c + r) & 3);
			t[c * 4 + r] = s[srcc * 4 + r];
		}
	}
	for (int i = 0; i < 16; i++) {
		s[i] = t[i];
	}
}

static void
op2_aes_mix_columns(uint8_t *s)
{
	for (int c = 0; c < 4; c++) {
		uint8_t *col = s + c * 4;
		uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
		uint8_t t = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);

		col[0] = (uint8_t)(a0 ^ t ^ op2_aes_xtime((uint8_t)(a0 ^ a1)));
		col[1] = (uint8_t)(a1 ^ t ^ op2_aes_xtime((uint8_t)(a1 ^ a2)));
		col[2] = (uint8_t)(a2 ^ t ^ op2_aes_xtime((uint8_t)(a2 ^ a3)));
		col[3] = (uint8_t)(a3 ^ t ^ op2_aes_xtime((uint8_t)(a3 ^ a0)));
	}
}

static void
op2_aes_inv_mix_columns(uint8_t *s)
{
	for (int c = 0; c < 4; c++) {
		uint8_t *col = s + c * 4;
		uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
		uint8_t u = op2_aes_xtime(op2_aes_xtime((uint8_t)(a0 ^ a2)));
		uint8_t v = op2_aes_xtime(op2_aes_xtime((uint8_t)(a1 ^ a3)));

		col[0] = (uint8_t)(a0 ^ u);
		col[1] = (uint8_t)(a1 ^ v);
		col[2] = (uint8_t)(a2 ^ u);
		col[3] = (uint8_t)(a3 ^ v);
	}
	op2_aes_mix_columns(s);
}

/*
 * One AESE or AESD. Shared by the emulator and the self-test so the two can
 * never disagree about the convention.
 */
static void
op2_aes_round(boolean_t inverse, uint8_t *vd, const uint8_t *vn)
{
	uint8_t t[16];

	for (int i = 0; i < 16; i++) {
		t[i] = (uint8_t)(vd[i] ^ vn[i]);
	}
	op2_aes_sub_bytes(t, inverse ? op2_aes_inv_sbox : op2_aes_sbox);
	op2_aes_shift_rows(t, inverse);
	for (int i = 0; i < 16; i++) {
		vd[i] = t[i];
	}
}

/*
 * One-shot self-test: a broken emulation must fail loudly on the first AES
 * trap rather than silently hand corecrypto wrong plaintext. Expected values
 * were generated independently from the FIPS-197 definitions.
 */
static boolean_t op2_aes_selftest_done = FALSE;

/*
 * Full AES-128 ECB encryption of the FIPS-197 Appendix C.1 vector, built out
 * of the same op2_aes_round()/op2_aes_mix_columns() the emulator uses. The
 * previous version of this test checked SubBytes/ShiftRows/MixColumns
 * individually against vectors derived from the same model as the emulator,
 * so it happily passed while AESE XORed in the wrong place. Encrypting a real
 * block end to end is the only check that cannot be fooled that way.
 *
 * Key expansion here is the textbook one (SubWord/RotWord through the S-box)
 * rather than the `aese key, zero` trick, so a failure points at the round
 * function instead of at the expansion.
 */
static void
op2_aes_selftest(void)
{
	static const uint8_t key[16] = {
		0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
	};
	static const uint8_t pt[16] = {
		0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
		0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff
	};
	static const uint8_t expect[16] = {
		0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30,
		0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a
	};
	uint8_t rk[11][16];
	uint8_t s[16];
	uint8_t rc = 0x01;
	int bad = 0;

	for (int i = 0; i < 16; i++) {
		rk[0][i] = key[i];
	}
	for (int r = 1; r <= 10; r++) {
		uint8_t t[4];

		t[0] = (uint8_t)(op2_aes_sbox[rk[r - 1][13]] ^ rc);
		t[1] = op2_aes_sbox[rk[r - 1][14]];
		t[2] = op2_aes_sbox[rk[r - 1][15]];
		t[3] = op2_aes_sbox[rk[r - 1][12]];
		for (int i = 0; i < 4; i++) {
			rk[r][i] = (uint8_t)(rk[r - 1][i] ^ t[i]);
		}
		for (int i = 4; i < 16; i++) {
			rk[r][i] = (uint8_t)(rk[r - 1][i] ^ rk[r][i - 4]);
		}
		rc = op2_aes_xtime(rc);
	}

	for (int i = 0; i < 16; i++) {
		s[i] = pt[i];
	}
	for (int r = 0; r < 9; r++) {
		op2_aes_round(FALSE, s, rk[r]);
		op2_aes_mix_columns(s);
	}
	op2_aes_round(FALSE, s, rk[9]);
	for (int i = 0; i < 16; i++) {
		s[i] ^= rk[10][i];
	}

	for (int i = 0; i < 16; i++) {
		if (s[i] != expect[i]) {
			bad = 1;
		}
	}

	printf("OP2 AES: FIPS-197 C.1 self-test %s\n", bad ? "FAILED" : "PASSED");
}

/*
 * TRUE means "this was an AES op, emulated, PC advanced". FALSE means "not
 * ours" -- fall through to the normal EXC_BAD_INSTRUCTION path.
 */
static boolean_t
op2_aes_emulate(arm_context_t *context, uint32_t instr)
{
	arm_saved_state_t *state = &context->ss;
	uint8_t tmp[16];
	uint8_t *vd, *vn;
	uint32_t base = instr & OP2_AES_MASK;
	uint32_t d = instr & 0x1f;
	uint32_t n = (instr >> 5) & 0x1f;

	if (!PSR64_IS_USER(get_saved_state_cpsr(state))) {
		return FALSE;
	}
	if (base != OP2_AESE_BASE && base != OP2_AESD_BASE &&
	    base != OP2_AESMC_BASE && base != OP2_AESIMC_BASE) {
		return FALSE;
	}

	if (!op2_aes_selftest_done) {
		op2_aes_selftest_done = TRUE;
		op2_aes_selftest();
	}

	vd = (uint8_t *)&context->ns.ns_64.v.q[d];
	vn = (uint8_t *)&context->ns.ns_64.v.q[n];

	for (int i = 0; i < 16; i++) {
		tmp[i] = vn[i];
	}

	if (base == OP2_AESMC_BASE) {
		op2_aes_mix_columns(tmp);
		for (int i = 0; i < 16; i++) {
			vd[i] = tmp[i];
		}
	} else if (base == OP2_AESIMC_BASE) {
		op2_aes_inv_mix_columns(tmp);
		for (int i = 0; i < 16; i++) {
			vd[i] = tmp[i];
		}
	} else {
		/* AESE/AESD take Vd as an operand and write it back. */
		op2_aes_round(base == OP2_AESD_BASE, vd, vn);
	}

	set_saved_state_pc(state, get_saved_state_pc(state) + 4);
	return TRUE;
}

/*
 * ---- SHA-1 / SHA-2 instruction emulation (MSM8916) --------------------
 *
 * Same story as AES above, one step further along. Cortex-A53 on this part
 * reports SHA1=0, SHA2=0 and CRC32=0 in ID_AA64ISAR0_EL1, so the whole
 * ARMv8 crypto extension set is missing. iOS 12 launchd got past the AES
 * trap and then died in cc_fips_test:
 *
 *   USER_BAD_INSTR pid=11[cc_fips_test] code=0x5e044272
 *   -> SHA256H V18.4S, V19.4S, V4.4S
 *
 * Encodings were taken from the ARM ARM and confirmed by assembling each
 * mnemonic with llvm-mc. Semantics are transcribed from QEMU's
 * target/arm/tcg/crypto_helper.c, which models these for TCG, and the port
 * is fuzz-verified against a reference reimplementation over 20k random
 * vectors per instruction plus a full SHA-256("abc") compression built only
 * out of these instructions (tools/sha-emu-test.c). Keep that harness in
 * sync if these ever change.
 *
 * Two encoding groups:
 *
 *   0x5e000000 | op<<12   three-register, Rm 20:16, Rn 9:5, Rd 4:0
 *                         SHA1C SHA1P SHA1M SHA1SU0 SHA256H SHA256H2
 *                         SHA256SU1
 *   0x5e280800 + ...      two-register, Rn 9:5, Rd 4:0
 *                         SHA1H SHA1SU1 SHA256SU0
 *
 * Neither SHA256H nor SHA256H2 writes its Vn, so callers snapshot ABCD
 * before the pair. That is why SHA256H2 exists at all.
 */
/*
 * ARMv8 crypto SHA-1/SHA-2 instruction emulation core.
 *
 * Portable C, no kernel dependencies. Included verbatim into
 * xnu/osfmk/arm64/sleh.c and also compiled by tools/sha-emu-test.c so the
 * semantics can be fuzzed against QEMU's reference implementation on the
 * host before a single byte reaches the phone.
 *
 * Register layout: a 128-bit vector is four little-endian 32-bit words,
 * word 0 = bits 31:0. That is the AArch64 view and matches QEMU's
 * CR_ST_WORD(state, i) == state.words[i] on a little-endian host.
 */

#define OP2_SHA1C_BASE      0x5e000000u
#define OP2_SHA1P_BASE      0x5e001000u
#define OP2_SHA1M_BASE      0x5e002000u
#define OP2_SHA1SU0_BASE    0x5e003000u
#define OP2_SHA256H_BASE    0x5e004000u
#define OP2_SHA256H2_BASE   0x5e005000u
#define OP2_SHA256SU1_BASE  0x5e006000u
#define OP2_SHA3REG_MASK    0xffe0fc00u

#define OP2_SHA1H_BASE      0x5e280800u
#define OP2_SHA1SU1_BASE    0x5e281800u
#define OP2_SHA256SU0_BASE  0x5e282800u
#define OP2_SHA2REG_MASK    0xfffffc00u

#define OP2_ROL32(x, n)  (((x) << (n)) | ((x) >> (32 - (n))))
#define OP2_ROR32(x, n)  (((x) >> (n)) | ((x) << (32 - (n))))

/* QEMU: cho(x,y,z) = (x & (y ^ z)) ^ z */
static inline uint32_t op2_cho(uint32_t x, uint32_t y, uint32_t z)
{
	return (x & (y ^ z)) ^ z;
}

/* QEMU: par(x,y,z) = x ^ y ^ z */
static inline uint32_t op2_par(uint32_t x, uint32_t y, uint32_t z)
{
	return x ^ y ^ z;
}

/* QEMU: maj(x,y,z) = (x & y) | ((x | y) & z) */
static inline uint32_t op2_maj(uint32_t x, uint32_t y, uint32_t z)
{
	return (x & y) | ((x | y) & z);
}

static inline uint32_t op2_big_s0(uint32_t x)
{
	return OP2_ROR32(x, 2) ^ OP2_ROR32(x, 13) ^ OP2_ROR32(x, 22);
}

static inline uint32_t op2_big_s1(uint32_t x)
{
	return OP2_ROR32(x, 6) ^ OP2_ROR32(x, 11) ^ OP2_ROR32(x, 25);
}

static inline uint32_t op2_small_s0(uint32_t x)
{
	return OP2_ROR32(x, 7) ^ OP2_ROR32(x, 18) ^ (x >> 3);
}

static inline uint32_t op2_small_s1(uint32_t x)
{
	return OP2_ROR32(x, 17) ^ OP2_ROR32(x, 19) ^ (x >> 10);
}

/* SHA1C/P/M: one round of the SHA-1 working state, four times.
 *
 * d[0]=A d[1]=B d[2]=C d[3]=D, and n[0]=E is carried in the low word of
 * Vn. Vn is read but NOT written back; only Vd is. */
static void
op2_sha1_3reg(uint32_t d[4], const uint32_t n_in[4], const uint32_t m[4],
    int which)
{
	uint32_t n0 = n_in[0];

	for (int i = 0; i < 4; i++) {
		uint32_t f;
		uint32_t t;

		switch (which) {
		case 0:  f = op2_cho(d[1], d[2], d[3]); break;
		case 1:  f = op2_par(d[1], d[2], d[3]); break;
		default: f = op2_maj(d[1], d[2], d[3]); break;
		}

		t = f + OP2_ROL32(d[0], 5) + n0 + m[i];

		n0   = d[3];
		d[3] = d[2];
		d[2] = OP2_ROR32(d[1], 2);
		d[1] = d[0];
		d[0] = t;
	}
}

/* SHA256H: rounds 0..3 of a compression using Vn as {E,F,G,H}. */
static void
op2_sha256h(uint32_t d[4], uint32_t n[4], const uint32_t m[4])
{
	for (int i = 0; i < 4; i++) {
		uint32_t t = op2_cho(n[0], n[1], n[2]) + n[3] +
		    op2_big_s1(n[0]) + m[i];

		n[3] = n[2];
		n[2] = n[1];
		n[1] = n[0];
		n[0] = d[3] + t;

		t += op2_maj(d[0], d[1], d[2]) + op2_big_s0(d[0]);

		d[3] = d[2];
		d[2] = d[1];
		d[1] = d[0];
		d[0] = t;
	}
}

/* SHA256H2: the same rounds, but the outgoing E is seeded from Vn, which
 * makes it the "second half" form that folds in a saved hash. */
static void
op2_sha256h2(uint32_t d[4], const uint32_t n[4], const uint32_t m[4])
{
	for (int i = 0; i < 4; i++) {
		uint32_t t = op2_cho(d[0], d[1], d[2]) + d[3] +
		    op2_big_s1(d[0]) + m[i];

		d[3] = d[2];
		d[2] = d[1];
		d[1] = d[0];
		d[0] = n[3 - i] + t;
	}
}

/* SHA1SU0: XOR of the two 64-bit halves. Spelled word-wise; the pairing is
 * what makes it a 64-bit operation (see QEMU crypto_sha1su0). */
static void
op2_sha1su0(uint32_t d[4], const uint32_t n[4], const uint32_t m[4])
{
	uint32_t w0 = d[2] ^ d[0] ^ m[0];
	uint32_t w1 = d[3] ^ d[1] ^ m[1];
	uint32_t w2 = n[0] ^ d[2] ^ m[2];
	uint32_t w3 = n[1] ^ d[3] ^ m[3];

	d[0] = w0;
	d[1] = w1;
	d[2] = w2;
	d[3] = w3;
}

/* SHA1H: rotate the low word right by 2 and zero the rest. */
static void
op2_sha1h(uint32_t d[4], const uint32_t n[4])
{
	d[0] = OP2_ROR32(n[0], 2);
	d[1] = 0;
	d[2] = 0;
	d[3] = 0;
}

/* SHA1SU1: note d[3] consumes the *new* d[0], so the order matters. */
static void
op2_sha1su1(uint32_t d[4], const uint32_t n[4])
{
	d[0] = OP2_ROL32(d[0] ^ n[1], 1);
	d[1] = OP2_ROL32(d[1] ^ n[2], 1);
	d[2] = OP2_ROL32(d[2] ^ n[3], 1);
	d[3] = OP2_ROL32(d[3] ^ d[0], 1);
}

/* SHA256SU0: two rounds of the sigma0 half of the message schedule. */
static void
op2_sha256su0(uint32_t d[4], const uint32_t n[4])
{
	d[0] += op2_small_s0(d[1]);
	d[1] += op2_small_s0(d[2]);
	d[2] += op2_small_s0(d[3]);
	d[3] += op2_small_s0(n[0]);
}

/* SHA256SU1: the sigma1 half. d[2] and d[3] read the freshly written d[0]
 * and d[1], so this must stay in order. */
static void
op2_sha256su1(uint32_t d[4], const uint32_t n[4], const uint32_t m[4])
{
	d[0] += op2_small_s1(m[2]) + n[1];
	d[1] += op2_small_s1(m[3]) + n[2];
	d[2] += op2_small_s1(d[0]) + n[3];
	d[3] += op2_small_s1(d[1]) + m[0];
}

/*
 * Vector <-> word-array helpers. Written byte-wise so the layout is
 * endian-explicit and no strict-aliasing assumption is needed.
 */
static void
op2_sha_load(const uint8_t *q, uint32_t w[4])
{
	for (int i = 0; i < 4; i++) {
		w[i] = (uint32_t)q[i * 4] |
		    ((uint32_t)q[i * 4 + 1] << 8) |
		    ((uint32_t)q[i * 4 + 2] << 16) |
		    ((uint32_t)q[i * 4 + 3] << 24);
	}
}

static void
op2_sha_store(uint8_t *q, const uint32_t w[4])
{
	for (int i = 0; i < 4; i++) {
		q[i * 4]     = (uint8_t)w[i];
		q[i * 4 + 1] = (uint8_t)(w[i] >> 8);
		q[i * 4 + 2] = (uint8_t)(w[i] >> 16);
		q[i * 4 + 3] = (uint8_t)(w[i] >> 24);
	}
}

/*
 * Classify and execute one SHA instruction against 16-byte register
 * images. Returns 1 if the encoding was ours and *vd was updated, 0
 * otherwise. Pure: no PC or thread state involved, so the host harness
 * can drive it directly.
 */
static int
op2_sha_exec(unsigned char *vd, const unsigned char *vn,
    const unsigned char *vm, uint32_t instr)
{
	uint32_t d[4], n[4], m[4];
	uint32_t base3 = instr & OP2_SHA3REG_MASK;
	uint32_t base2 = instr & OP2_SHA2REG_MASK;
	int hit = 0;

	op2_sha_load(vd, d);
	op2_sha_load(vn, n);
	op2_sha_load(vm, m);

	if (base3 == OP2_SHA1C_BASE) {
		op2_sha1_3reg(d, n, m, 0);
		hit = 1;
	} else if (base3 == OP2_SHA1P_BASE) {
		op2_sha1_3reg(d, n, m, 1);
		hit = 1;
	} else if (base3 == OP2_SHA1M_BASE) {
		op2_sha1_3reg(d, n, m, 2);
		hit = 1;
	} else if (base3 == OP2_SHA1SU0_BASE) {
		op2_sha1su0(d, n, m);
		hit = 1;
	} else if (base3 == OP2_SHA256H_BASE) {
		op2_sha256h(d, n, m);
		hit = 1;
	} else if (base3 == OP2_SHA256H2_BASE) {
		op2_sha256h2(d, n, m);
		hit = 1;
	} else if (base3 == OP2_SHA256SU1_BASE) {
		op2_sha256su1(d, n, m);
		hit = 1;
	} else if (base2 == OP2_SHA1H_BASE) {
		op2_sha1h(d, n);
		hit = 1;
	} else if (base2 == OP2_SHA1SU1_BASE) {
		op2_sha1su1(d, n);
		hit = 1;
	} else if (base2 == OP2_SHA256SU0_BASE) {
		op2_sha256su0(d, n);
		hit = 1;
	}

	if (hit) {
		op2_sha_store(vd, d);
	}
	return hit;
}

/*
 * TRUE means "this was a SHA op, emulated, PC advanced". FALSE means "not
 * ours" -- fall through to the normal EXC_BAD_INSTRUCTION path.
 */
static boolean_t
op2_sha_emulate(arm_context_t *context, uint32_t instr)
{
	arm_saved_state_t *state = &context->ss;
	uint8_t *vd, *vn, *vm;

	if (!PSR64_IS_USER(get_saved_state_cpsr(state))) {
		return FALSE;
	}

	/*
	 * Decode the register fields even though only some forms use all
	 * three. The masks inside op2_sha_exec() decide whether the encoding
	 * is ours, so nothing is written unless it matches.
	 */
	vd = (uint8_t *)&context->ns.ns_64.v.q[instr & 0x1f];
	vn = (uint8_t *)&context->ns.ns_64.v.q[(instr >> 5) & 0x1f];
	vm = (uint8_t *)&context->ns.ns_64.v.q[(instr >> 16) & 0x1f];

	if (!op2_sha_exec(vd, vn, vm, instr)) {
		return FALSE;
	}

	set_saved_state_pc(state, get_saved_state_pc(state) + 4);
	return TRUE;
}


/*
 * ---- PMULL / PMULL2 emulation (MSM8916) -------------------------------
 *
 * Same missing extension. PMULL is the carry-less multiply that GHASH is
 * built from, so it is the next thing corecrypto reaches for after the AES
 * and SHA-2 POSTs pass. cc_fips_test got through aes_ecb, aes_cbc and
 * aes_ccm, then died here:
 *
 *   USER_BAD_INSTR pid=11[cc_fips_test] code=0x4ee2e001
 *   -> PMULL2 V1.1Q, V0.2D, V2.2D
 *
 * Four encodings, two shapes:
 *
 *   0x0ee0e000  PMULL  Vd.1Q, Vn.1D,  Vm.1D    64x64 -> 128, low half
 *   0x4ee0e000  PMULL2 Vd.1Q, Vn.2D,  Vm.2D    64x64 -> 128, high half
 *   0x0e20e000  PMULL  Vd.8H, Vn.8B,  Vm.8B    8x independent 8x8 -> 16
 *   0x4e20e000  PMULL2 Vd.8H, Vn.16B, Vm.16B   same, upper 8 bytes
 *
 * The mask leaves Rm[20:16], Rn[9:5] and Rd[4:0] free; all four bases are
 * distinct under it.
 */
#define OP2_PMULL_1Q_BASE   0x0ee0e000u
#define OP2_PMULL2_1Q_BASE  0x4ee0e000u
#define OP2_PMULL_8H_BASE   0x0e20e000u
#define OP2_PMULL2_8H_BASE  0x4e20e000u
#define OP2_PMULL_MASK      0xffe0fc00u

/* Carry-less multiply over GF(2)[x]: no carries, just XOR of shifted terms. */
static void
op2_clmul64(uint64_t a, uint64_t b, uint64_t *lo, uint64_t *hi)
{
	uint64_t l = 0;
	uint64_t h = 0;

	for (int i = 0; i < 64; i++) {
		if ((b >> i) & 1) {
			l ^= (i ? (a << i) : a);
			h ^= (i ? (a >> (64 - i)) : 0);
		}
	}
	*lo = l;
	*hi = h;
}

static uint16_t
op2_clmul8(uint8_t a, uint8_t b)
{
	uint16_t r = 0;

	for (int i = 0; i < 8; i++) {
		if ((b >> i) & 1) {
			r ^= (uint16_t)((uint16_t)a << i);
		}
	}
	return r;
}

static uint64_t
op2_ld64le(const uint8_t *p)
{
	uint64_t v = 0;

	for (int i = 7; i >= 0; i--) {
		v = (v << 8) | p[i];
	}
	return v;
}

static void
op2_st64le(uint8_t *p, uint64_t v)
{
	for (int i = 0; i < 8; i++) {
		p[i] = (uint8_t)(v >> (i * 8));
	}
}

/*
 * TRUE means "this was a PMULL, emulated, PC advanced".
 */
static boolean_t
op2_pmull_emulate(arm_context_t *context, uint32_t instr)
{
	arm_saved_state_t *state = &context->ss;
	const uint8_t *vn;
	const uint8_t *vm;
	uint8_t *vd;
	uint8_t out[16];
	uint32_t base;

	if (!PSR64_IS_USER(get_saved_state_cpsr(state))) {
		return FALSE;
	}

	base = instr & OP2_PMULL_MASK;
	if (base != OP2_PMULL_1Q_BASE && base != OP2_PMULL2_1Q_BASE &&
	    base != OP2_PMULL_8H_BASE && base != OP2_PMULL2_8H_BASE) {
		return FALSE;
	}

	vd = (uint8_t *)&context->ns.ns_64.v.q[instr & 0x1f];
	vn = (const uint8_t *)&context->ns.ns_64.v.q[(instr >> 5) & 0x1f];
	vm = (const uint8_t *)&context->ns.ns_64.v.q[(instr >> 16) & 0x1f];

	if (base == OP2_PMULL_1Q_BASE || base == OP2_PMULL2_1Q_BASE) {
		int off = (base == OP2_PMULL2_1Q_BASE) ? 8 : 0;
		uint64_t lo, hi;

		op2_clmul64(op2_ld64le(vn + off), op2_ld64le(vm + off),
		    &lo, &hi);
		op2_st64le(out, lo);
		op2_st64le(out + 8, hi);
	} else {
		int off = (base == OP2_PMULL2_8H_BASE) ? 8 : 0;

		for (int i = 0; i < 8; i++) {
			uint16_t r = op2_clmul8(vn[off + i], vm[off + i]);

			out[i * 2] = (uint8_t)r;
			out[i * 2 + 1] = (uint8_t)(r >> 8);
		}
	}

	for (int i = 0; i < 16; i++) {
		vd[i] = out[i];
	}

	set_saved_state_pc(state, get_saved_state_pc(state) + 4);
	return TRUE;
}

/*
 * Single entry point for the whole emulated crypto set. Keeping the order
 * explicit matters: AES encodings live in a different 0x4e28_xxxx block so
 * the two never overlap, but routing through one function makes that
 * obvious instead of implied by the caller.
 */
static boolean_t
op2_crypto_emulate(arm_context_t *context, uint32_t instr)
{
	if (op2_aes_emulate(context, instr)) {
		return TRUE;
	}
	if (op2_sha_emulate(context, instr)) {
		return TRUE;
	}
	return op2_pmull_emulate(context, instr);
}

/* Latest crash regs, consumed by the exit ring (single CPU: no locking). */
uint64_t op2_crash_pc = 0, op2_crash_lr = 0, op2_crash_sp = 0, op2_crash_x0 = 0;
uint64_t op2_crash_stk[24] = {0};
uint64_t op2_crash_exec = 0;
boolean_t op2_crash_valid = FALSE;

/* Live-print budget: first 24 crash/exit prints per comm name. Stormers
 * (assetsd x248, dataaccessd x311) would otherwise evict the TL history
 * from the 260KB ring and rare crashers from the 256-slot exit ring.
 * The exit ring follows the same verdict (see op2_exit_ring_record):
 * first 24 per comm recorded, the rest counted as dropped. Table full
 * fails open (prints + records) so new crashers are never silent. */
#define OP2_PBUD_N 32
#define OP2_PBUD_LIM 24
/*
 * After the allowance is spent, still take one sample this often.
 *
 * A total budget alone is useless for a process that crashes from early boot:
 * lsd dies ~120 times before t=330, so its 24 prints are long gone by the time
 * the ring has anything to show, and B107 and B108 both ended with a hundred
 * "PROC_EXIT: pid=NNN[lsd] sig 11" lines and no fault address for any of them.
 * The ring only ever holds the last ~260KB, so what matters is not how many
 * samples a process gets but *when* it gets them.
 *
 * 12000 ticks is ~55 s at the ~218 Hz tick measured in B108, which puts several
 * lsd samples inside the captured window without flooding the ring.
 */
#define OP2_PBUD_REFRESH 12000
static struct {
	char     comm[16];
	int      n;
	uint64_t last_tick;     /* tick of the last print we allowed */
} op2_pbud[OP2_PBUD_N];
boolean_t op2_crash_quiet = FALSE;

boolean_t
op2_crash_budget(const char *comm)
{
	int      free = -1;
	uint64_t now = op2_timer_tick_count;

	for (int i = 0; i < OP2_PBUD_N; i++) {
		if (op2_pbud[i].n == 0 && free < 0) {
			free = i;
		}
		if (op2_pbud[i].n != 0 &&
		    strncmp(op2_pbud[i].comm, comm, sizeof(op2_pbud[i].comm)) == 0) {
			op2_pbud[i].n++;
			if (op2_pbud[i].n <= OP2_PBUD_LIM) {
				op2_pbud[i].last_tick = now;
				return TRUE;
			}
			if (now - op2_pbud[i].last_tick >= OP2_PBUD_REFRESH) {
				op2_pbud[i].last_tick = now;
				return TRUE;
			}
			return FALSE;
		}
	}
	if (free >= 0) {
		strlcpy(op2_pbud[free].comm, comm, sizeof(op2_pbud[free].comm));
		op2_pbud[free].n = 1;
		op2_pbud[free].last_tick = now;
		return TRUE;
	}
	return TRUE;
}

void
op2_log_user_state(const char *prefix, int pid, const char *comm)
{
	thread_t th = current_thread();
	if (!th) return;
	arm_saved_state_t *state = get_user_regs(th);
	if (!state || !is_saved_state64(state)) return;
	arm_saved_state64_t *s64 = saved_state64(state);
	op2_crash_pc = s64->pc;
	op2_crash_lr = s64->lr;
	op2_crash_sp = s64->sp;
	op2_crash_x0 = s64->x[0];
	op2_crash_exec = 0;
	{
		task_t ct = current_task();
		uint64_t info = (ct != TASK_NULL) ?
		    ct->all_image_info_addr : 0;
		uint64_t arr = 0, ex = 0;
		if (info != 0 &&
		    copyin((user_addr_t)(info + 0x8), (char *)&arr,
		    sizeof(arr)) == 0 && arr != 0 &&
		    copyin((user_addr_t)arr, (char *)&ex,
		    sizeof(ex)) == 0) {
			op2_crash_exec = ex;
		}
	}
	for (int i = 0; i < 24; i++) {
		op2_crash_stk[i] = 0;
	}
	op2_crash_valid = TRUE;
	/* Best-effort fp chain via copyin (user stack may be gone). */
	uint64_t fp = s64->fp;
	for (int i = 0; i < 24 && fp != 0; i++) {
		uint64_t frame[2] = {0, 0};
		if (copyin((user_addr_t)fp, (char *)frame, sizeof(frame)) != 0) {
			break;
		}
		if (frame[1] == 0) {
			break;
		}
		op2_crash_stk[i] = frame[1];
		if (frame[0] == 0 || frame[0] <= fp) {
			break;
		}
		fp = frame[0];
	}
	if (!op2_crash_quiet) {
		printf("%s: pid=%d[%s] pc=0x%llx lr=0x%llx sp=0x%llx x0=0x%llx x1=0x%llx x16=0x%llx\n",
		        prefix, pid, comm,
		        (unsigned long long)s64->pc, (unsigned long long)s64->lr,
		        (unsigned long long)s64->sp, (unsigned long long)s64->x[0],
		        (unsigned long long)s64->x[1], (unsigned long long)s64->x[16]);
	}
}

/*
 * OP2: recover the os_crash() message, which never reaches the kernel.
 *
 * __os_crash() is in libsystem_c, not libsystem_kernel, and issues no syscall
 * at all. Disassembly of the shipped image (libsystem_c + 0x15c40):
 *
 *     180976c50  adrp x8, 0x1b841e000
 *     180976c58  str  x0, [x8, #0x8]      ; __crashreporter_info__ = msg
 *     180976c60  ldr  x1, [__os_crash_callback]
 *     180976c64  cbnz x1, 0x180976c84
 *     180976c70  dlsym(.., "os_crash_function")
 *     180976c80  cbz  x0, 0x180976c94    ; NULL -> epilogue, RETURN
 *     180976c90  br   x1                 ; otherwise tail-call it
 *
 * Neither the callback nor the dlsym lookup is populated on this image, so
 * __os_crash() returns and its caller runs into the compiler's unreachable
 * terminator (`brk #1`). That is why abort_with_payload (521) is never entered
 * and every fatal error here is an anonymous SIGTRAP.
 *
 * The message is not lost: the store above happens before the check, into the
 * shared cache's writable data region, and the string belongs to an
 * autoreleased NSString that no pool will ever drain (we brk first). So read
 * the slot back out of the process at trap time rather than chasing a syscall
 * that does not exist.
 *
 * The address is a cache VA, so it needs the boot's dyld slide, which
 * vm_shared_region_slide() publishes as op2_sr_slide.
 */
#define OP2_CRI_CACHE_VA 0x1b841e008ULL /* &__crashreporter_info__ */

/*
 * Page-safe string read. copyin() fails if any byte of the range is unmapped,
 * so a message ending near the top of a page would be lost entirely; clamp
 * each transfer to the page boundary instead.
 */
static int
op2_copyin_str(user_addr_t ua, char *dst, size_t max)
{
	size_t done = 0;

	while (done + 1 < max) {
		size_t chunk = 0x1000 - (size_t)(ua & 0xfff);
		if (chunk > max - 1 - done) {
			chunk = max - 1 - done;
		}
		if (copyin(ua, dst + done, chunk) != 0) {
			break;
		}
		for (size_t i = 0; i < chunk; i++) {
			if (dst[done + i] == '\0') {
				return 0;
			}
		}
		done += chunk;
		ua += chunk;
	}
	dst[done] = '\0';
	return done ? 0 : -1;
}

void
op2_log_crash_msg(const char *tag)
{
	extern uint32_t op2_sr_slide;
	uint64_t slot;
	uint64_t p = 0;
	/*
	 * 512, not 192: an NSError description carries its whole UserInfo tree,
	 * and the part that actually names the failure ("Failed to copy ...",
	 * "Failed to convert legacy UIK") sits at the END of it. B159 truncated
	 * mobileactivationd's reason at "Code=-2 \"Fa" and lost exactly the
	 * useful half.
	 */
	char msg[512];

	if (op2_sr_slide == 0) {
		return;                 /* cache not slid yet: address is not valid */
	}
	slot = OP2_CRI_CACHE_VA + (uint64_t)op2_sr_slide;

	if (copyin((user_addr_t)slot, (char *)&p, sizeof(p)) != 0) {
		return;
	}
	if (p < 0x100000000ULL || p >= 0x8000000000ULL) {
		return;                 /* never set by os_crash() in this process */
	}

	msg[0] = '\0';
	if (op2_copyin_str((user_addr_t)p, msg, sizeof(msg)) != 0 || msg[0] == '\0') {
		return;
	}

	kprintf("%s OS_CRASH: \"%s\"\n", tag, msg);
}

static inline void
op2_log_user_trap(const char *tag, arm_saved_state_t *ss, uint64_t far, uint32_t esr, uint64_t code)
{
	char comm[32] = {0};
	proc_selfname(comm, sizeof(comm));
	if (!op2_crash_budget(comm)) {
		return;
	}
	kprintf("%s: pid=%d[%s] pc=0x%llx far=0x%llx esr=0x%x code=0x%llx\n",
	        tag, proc_selfpid(), comm,
	        ss ? (unsigned long long)get_saved_state_pc(ss) : 0,
	        (unsigned long long)far, esr, (unsigned long long)code);

	if (ss && is_saved_state64(ss)) {
		arm_saved_state64_t *s64 = saved_state64(ss);
		kprintf("%s REGS: x0=0x%llx x1=0x%llx x2=0x%llx x3=0x%llx x4=0x%llx x8=0x%llx fp=0x%llx lr=0x%llx sp=0x%llx x16=0x%llx\n",
		        tag,
		        (unsigned long long)s64->x[0], (unsigned long long)s64->x[1],
		        (unsigned long long)s64->x[2], (unsigned long long)s64->x[3],
		        (unsigned long long)s64->x[4], (unsigned long long)s64->x[8],
		        (unsigned long long)s64->fp,   (unsigned long long)s64->lr,
		        (unsigned long long)s64->sp,   (unsigned long long)s64->x[16]);

		if (s64->pc >= 8) {
			uint32_t instrs[4] = {0};
			if (copyin((user_addr_t)(s64->pc - 8), (char *)instrs, sizeof(instrs)) == 0) {
				kprintf("%s CODE: [-8]=0x%08x [-4]=0x%08x [pc]=0x%08x [+4]=0x%08x\n",
				        tag, instrs[0], instrs[1], instrs[2], instrs[3]);
			}
		}

		/*
		 * The reason for the fault, when the fault is os_crash(). Placed
		 * next to CODE so it sits with the rest of the trap context in
		 * the ring.
		 */
		op2_log_crash_msg(tag);

		uint64_t cur_fp = s64->fp;
		kprintf("%s STACK: pc=0x%llx lr=0x%llx", tag, (unsigned long long)s64->pc, (unsigned long long)s64->lr);
		for (int frame = 0; frame < 10 && cur_fp >= 0x100000000ULL && (cur_fp & 7) == 0; frame++) {
			uint64_t frame_data[2] = {0};
			if (copyin((user_addr_t)cur_fp, (char *)frame_data, sizeof(frame_data)) != 0) break;
			kprintf(" -> 0x%llx", (unsigned long long)frame_data[1]);
			if (frame_data[0] <= cur_fp) break;
			cur_fp = frame_data[0];
		}
		kprintf("\n");
	}

	/*
	 * A fatal abort is usually the visible end of a silent failure. B109
	 * showed lsd dying in _flockfile because _fileno was handed a NULL
	 * FILE* -- i.e. an fopen() returned NULL and nobody checked. The open
	 * that failed left no trace anywhere, so print the recent failed opens
	 * for this comm right after the fault that they caused.
	 */
	if (tag != NULL && strcmp(tag, "USER_FATAL_ABORT") == 0) {
		extern void op2_openfail_dump_for(const char *comm);
		op2_openfail_dump_for(comm);
	}
}

struct uthread;
struct proc;

extern void
unix_syscall(struct arm_saved_state * regs, thread_t thread_act,
    struct uthread * uthread, struct proc * proc);

extern void
mach_syscall(struct arm_saved_state*);

#if CONFIG_DTRACE
extern kern_return_t dtrace_user_probe(arm_saved_state_t* regs);
extern boolean_t dtrace_tally_fault(user_addr_t);

/* Traps for userland processing. Can't include bsd/sys/fasttrap_isa.h, so copy and paste the trap instructions
 *  over from that file. Need to keep these in sync! */
#define FASTTRAP_ARM32_INSTR 0xe7ffdefc
#define FASTTRAP_THUMB32_INSTR 0xdefc
#define FASTTRAP_ARM64_INSTR 0xe7eeee7e

#define FASTTRAP_ARM32_RET_INSTR 0xe7ffdefb
#define FASTTRAP_THUMB32_RET_INSTR 0xdefb
#define FASTTRAP_ARM64_RET_INSTR 0xe7eeee7d

/* See <rdar://problem/4613924> */
perfCallback tempDTraceTrapHook = NULL; /* Pointer to DTrace fbt trap hook routine */
#endif

#if CONFIG_PGTRACE
extern boolean_t pgtrace_enabled;
#endif

#if __ARM_PAN_AVAILABLE__
#ifdef CONFIG_XNUPOST
extern vm_offset_t pan_test_addr;
extern vm_offset_t pan_ro_addr;
extern volatile int pan_exception_level;
extern volatile char pan_fault_value;
#endif
#endif

#if defined(APPLECYCLONE)
#define CPU_NAME        "Cyclone"
#elif defined(APPLETYPHOON)
#define CPU_NAME        "Typhoon"
#elif defined(APPLETWISTER)
#define CPU_NAME        "Twister"
#elif defined(APPLEHURRICANE)
#define CPU_NAME        "Hurricane"
#else
#define CPU_NAME        "Unknown"
#endif

#if (CONFIG_KERNEL_INTEGRITY && defined(KERNEL_INTEGRITY_WT))
#define ESR_WT_SERROR(esr) (((esr) & 0xffffff00) == 0xbf575400)
#define ESR_WT_REASON(esr) ((esr) & 0xff)

#define WT_REASON_NONE           0
#define WT_REASON_INTEGRITY_FAIL 1
#define WT_REASON_BAD_SYSCALL    2
#define WT_REASON_NOT_LOCKED     3
#define WT_REASON_ALREADY_LOCKED 4
#define WT_REASON_SW_REQ         5
#define WT_REASON_PT_INVALID     6
#define WT_REASON_PT_VIOLATION   7
#define WT_REASON_REG_VIOLATION  8
#endif


extern vm_offset_t static_memory_end;

static inline unsigned
__ror(unsigned value, unsigned shift)
{
	return ((unsigned)(value) >> (unsigned)(shift)) |
	       (unsigned)(value) << ((unsigned)(sizeof(unsigned) * CHAR_BIT) - (unsigned)(shift));
}

static void
arm64_implementation_specific_error(arm_saved_state_t *state, uint32_t esr, vm_offset_t far)
{
#if defined(APPLE_ARM64_ARCH_FAMILY)
	uint64_t fed_err_sts, mmu_err_sts, lsu_err_sts;
#if defined(NO_ECORE)
	uint64_t l2c_err_sts, l2c_err_adr, l2c_err_inf;

	mmu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_MMU_ERR_STS));
	l2c_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_STS));
	l2c_err_adr = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_ADR));
	l2c_err_inf = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_INF));
	lsu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_LSU_ERR_STS));
	fed_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_FED_ERR_STS));

	panic_plain("Unhandled " CPU_NAME
	    " implementation specific error. state=%p esr=%#x far=%p\n"
	    "\tlsu_err_sts:%p, fed_err_sts:%p, mmu_err_sts:%p\n"
	    "\tl2c_err_sts:%p, l2c_err_adr:%p, l2c_err_inf:%p\n",
	    state, esr, (void *)far,
	    (void *)lsu_err_sts, (void *)fed_err_sts, (void *)mmu_err_sts,
	    (void *)l2c_err_sts, (void *)l2c_err_adr, (void *)l2c_err_inf);

#elif defined(HAS_MIGSTS)
	uint64_t l2c_err_sts, l2c_err_adr, l2c_err_inf, mpidr, migsts;

	mpidr = __builtin_arm_rsr64("MPIDR_EL1");
	migsts = __builtin_arm_rsr64(STR(ARM64_REG_MIGSTS_EL1));
	mmu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_MMU_ERR_STS));
	l2c_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_STS));
	l2c_err_adr = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_ADR));
	l2c_err_inf = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_INF));
	lsu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_LSU_ERR_STS));
	fed_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_FED_ERR_STS));

	panic_plain("Unhandled " CPU_NAME
	    " implementation specific error. state=%p esr=%#x far=%p p-core?%d migsts=%p\n"
	    "\tlsu_err_sts:%p, fed_err_sts:%p, mmu_err_sts:%p\n"
	    "\tl2c_err_sts:%p, l2c_err_adr:%p, l2c_err_inf:%p\n",
	    state, esr, (void *)far, !!(mpidr & MPIDR_PNE), (void *)migsts,
	    (void *)lsu_err_sts, (void *)fed_err_sts, (void *)mmu_err_sts,
	    (void *)l2c_err_sts, (void *)l2c_err_adr, (void *)l2c_err_inf);
#else // !defined(NO_ECORE) && !defined(HAS_MIGSTS)
	uint64_t llc_err_sts, llc_err_adr, llc_err_inf, mpidr;

	mpidr = __builtin_arm_rsr64("MPIDR_EL1");

	if (mpidr & MPIDR_PNE) {
		mmu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_MMU_ERR_STS));
		lsu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_LSU_ERR_STS));
		fed_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_FED_ERR_STS));
	} else {
		mmu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_E_MMU_ERR_STS));
		lsu_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_E_LSU_ERR_STS));
		fed_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_E_FED_ERR_STS));
	}

	llc_err_sts = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_STS));
	llc_err_adr = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_ADR));
	llc_err_inf = __builtin_arm_rsr64(STR(ARM64_REG_L2C_ERR_INF));

	panic_plain("Unhandled " CPU_NAME
	    " implementation specific error. state=%p esr=%#x far=%p p-core?%d\n"
	    "\tlsu_err_sts:%p, fed_err_sts:%p, mmu_err_sts:%p\n"
	    "\tllc_err_sts:%p, llc_err_adr:%p, llc_err_inf:%p\n",
	    state, esr, (void *)far, !!(mpidr & MPIDR_PNE),
	    (void *)lsu_err_sts, (void *)fed_err_sts, (void *)mmu_err_sts,
	    (void *)llc_err_sts, (void *)llc_err_adr, (void *)llc_err_inf);
#endif
#else // !defined(APPLE_ARM64_ARCH_FAMILY)
#pragma unused (state, esr, far)
	panic_plain("Unhandled implementation specific error\n");
#endif
}

#if CONFIG_KERNEL_INTEGRITY
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-parameter"
static void
kernel_integrity_error_handler(uint32_t esr, vm_offset_t far)
{
#if defined(KERNEL_INTEGRITY_WT)
#if (DEVELOPMENT || DEBUG)
	if (ESR_WT_SERROR(esr)) {
		switch (ESR_WT_REASON(esr)) {
		case WT_REASON_INTEGRITY_FAIL:
			panic_plain("Kernel integrity, violation in frame 0x%016lx.", far);
		case WT_REASON_BAD_SYSCALL:
			panic_plain("Kernel integrity, bad syscall.");
		case WT_REASON_NOT_LOCKED:
			panic_plain("Kernel integrity, not locked.");
		case WT_REASON_ALREADY_LOCKED:
			panic_plain("Kernel integrity, already locked.");
		case WT_REASON_SW_REQ:
			panic_plain("Kernel integrity, software request.");
		case WT_REASON_PT_INVALID:
			panic_plain("Kernel integrity, encountered invalid TTE/PTE while "
			    "walking 0x%016lx.", far);
		case WT_REASON_PT_VIOLATION:
			panic_plain("Kernel integrity, violation in mapping 0x%016lx.",
			    far);
		case WT_REASON_REG_VIOLATION:
			panic_plain("Kernel integrity, violation in system register %d.",
			    (unsigned) far);
		default:
			panic_plain("Kernel integrity, unknown (esr=0x%08x).", esr);
		}
	}
#else
	if (ESR_WT_SERROR(esr)) {
		panic_plain("SError esr: 0x%08x far: 0x%016lx.", esr, far);
	}
#endif
#endif
}
#pragma clang diagnostic pop
#endif

static void
arm64_platform_error(arm_saved_state_t *state, uint32_t esr, vm_offset_t far)
{
	cpu_data_t      *cdp = getCpuDatap();

#if CONFIG_KERNEL_INTEGRITY
	kernel_integrity_error_handler(esr, far);
#endif

	if (cdp->platform_error_handler != (platform_error_handler_t) NULL) {
		(*(platform_error_handler_t)cdp->platform_error_handler)(cdp->cpu_id, far);
	} else {
		arm64_implementation_specific_error(state, esr, far);
	}
}

void
panic_with_thread_kernel_state(const char *msg, arm_saved_state_t *ss)
{
	boolean_t ss_valid;

	ss_valid = is_saved_state64(ss);
	arm_saved_state64_t *state = saved_state64(ss);

	panic_plain("%s (saved state: %p%s)\n"
	    "\t  x0: 0x%016llx  x1:  0x%016llx  x2:  0x%016llx  x3:  0x%016llx\n"
	    "\t  x4: 0x%016llx  x5:  0x%016llx  x6:  0x%016llx  x7:  0x%016llx\n"
	    "\t  x8: 0x%016llx  x9:  0x%016llx  x10: 0x%016llx  x11: 0x%016llx\n"
	    "\t  x12: 0x%016llx x13: 0x%016llx  x14: 0x%016llx  x15: 0x%016llx\n"
	    "\t  x16: 0x%016llx x17: 0x%016llx  x18: 0x%016llx  x19: 0x%016llx\n"
	    "\t  x20: 0x%016llx x21: 0x%016llx  x22: 0x%016llx  x23: 0x%016llx\n"
	    "\t  x24: 0x%016llx x25: 0x%016llx  x26: 0x%016llx  x27: 0x%016llx\n"
	    "\t  x28: 0x%016llx fp:  0x%016llx  lr:  0x%016llx  sp:  0x%016llx\n"
	    "\t  pc:  0x%016llx cpsr: 0x%08x         esr: 0x%08x          far: 0x%016llx\n",
	    msg, ss, (ss_valid ? "" : " INVALID"),
	    state->x[0], state->x[1], state->x[2], state->x[3],
	    state->x[4], state->x[5], state->x[6], state->x[7],
	    state->x[8], state->x[9], state->x[10], state->x[11],
	    state->x[12], state->x[13], state->x[14], state->x[15],
	    state->x[16], state->x[17], state->x[18], state->x[19],
	    state->x[20], state->x[21], state->x[22], state->x[23],
	    state->x[24], state->x[25], state->x[26], state->x[27],
	    state->x[28], state->fp, state->lr, state->sp,
	    state->pc, state->cpsr, state->esr, state->far);
}


void
sleh_synchronous_sp1(arm_context_t *context, uint32_t esr, vm_offset_t far __unused)
{
	esr_exception_class_t   class = ESR_EC(esr);
	arm_saved_state_t       *state = &context->ss;

	switch (class) {
	case ESR_EC_UNCATEGORIZED:
	{
		uint32_t instr = *((uint32_t*)get_saved_state_pc(state));
		if (IS_ARM_GDB_TRAP(instr)) {
			DebuggerCall(EXC_BREAKPOINT, state);
		}
		// Intentionally fall through to panic if we return from the debugger
	}
	default:
		panic_with_thread_kernel_state("Synchronous exception taken while SP1 selected", state);
	}
}

void
sleh_synchronous(arm_context_t *context, uint32_t esr, vm_offset_t far)
{
	esr_exception_class_t   class = ESR_EC(esr);
	arm_saved_state_t               *state = &context->ss;
	vm_offset_t                             recover = 0, recover_saved = 0;
	thread_t                                thread = current_thread();

	ASSERT_CONTEXT_SANITY(context);

	/* Don't run exception handler with recover handler set in case of double fault */
	if (thread->recover) {
		recover = recover_saved = thread->recover;
		thread->recover = (vm_offset_t)NULL;
	}

	/* Inherit the interrupt masks from previous context */
	if (SPSR_INTERRUPTS_ENABLED(get_saved_state_cpsr(state))) {
		ml_set_interrupts_enabled(TRUE);
	}

	switch (class) {
	case ESR_EC_SVC_64:
		if (!is_saved_state64(state) || !PSR64_IS_USER(get_saved_state_cpsr(state))) {
			panic("Invalid SVC_64 context");
		}

		handle_svc(state);
		break;

	case ESR_EC_DABORT_EL0:
		handle_abort(state, esr, far, recover, inspect_data_abort, handle_user_abort);
		assert(0); /* Unreachable */

	case ESR_EC_MSR_TRAP:
		handle_msr_trap(state, ESR_ISS(esr));
		break;

	case ESR_EC_IABORT_EL0:
		handle_abort(state, esr, far, recover, inspect_instruction_abort, handle_user_abort);
		assert(0); /* Unreachable */

	case ESR_EC_IABORT_EL1:

		panic_with_thread_kernel_state("Kernel instruction fetch abort", state);

	case ESR_EC_PC_ALIGN:
		handle_pc_align(state);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_DABORT_EL1:
		handle_abort(state, esr, far, recover, inspect_data_abort, handle_kernel_abort);
		break;

	case ESR_EC_UNCATEGORIZED:
		assert(!ESR_ISS(esr));

		/*
		 * Try to emulate an ARMv8 crypto instruction before declaring
		 * the instruction illegal. MSM8916 has no crypto extensions at
		 * all (ID_AA64ISAR0_EL1 reports AES=0, SHA1=0, SHA2=0) while
		 * iOS binaries are built for parts that have them, so
		 * corecrypto's hardware path traps here for both the AES and
		 * the SHA-2 families. Only 4-byte A64 encodings are candidates.
		 */
		if (!ESR_INSTR_IS_2BYTES(esr)) {
			uint32_t insn = 0;

			COPYIN(get_saved_state_pc(state), (char *)&insn, sizeof(insn));
			if (op2_crypto_emulate(context, insn)) {
				break;
			}
		}

		handle_uncategorized(&context->ss, ESR_INSTR_IS_2BYTES(esr));
		/* TODO: Uncomment this after stackshot uses a brk instruction
		 * rather than an undefined instruction, as stackshot is the
		 * only case where we want to return to the first-level handler.
		 */
		//assert(0); /* Unreachable */
		break;

	case ESR_EC_SP_ALIGN:
		handle_sp_align(state);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_BKPT_AARCH32:
		handle_breakpoint(state);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_BRK_AARCH64:
		if (PSR64_IS_KERNEL(get_saved_state_cpsr(state))) {
			kprintf("Breakpoint instruction exception from kernel.  Hanging here (by design).\n");
			for (;;) {
				;
			}

			__unreachable_ok_push
			DebuggerCall(EXC_BREAKPOINT, &context->ss);
			break;
			__unreachable_ok_pop
		} else {
			handle_breakpoint(state);
			assert(0); /* Unreachable */
		}

	case ESR_EC_BKPT_REG_MATCH_EL0:
		if (FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			handle_breakpoint(state);
			assert(0); /* Unreachable */
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_BKPT_REG_MATCH_EL1:
		if (!PE_i_can_has_debugger(NULL) && FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			kprintf("Hardware Breakpoint Debug exception from kernel.  Hanging here (by design).\n");
			for (;;) {
				;
			}

			__unreachable_ok_push
			DebuggerCall(EXC_BREAKPOINT, &context->ss);
			break;
			__unreachable_ok_pop
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_SW_STEP_DEBUG_EL0:
		if (FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			handle_sw_step_debug(state);
			assert(0); /* Unreachable */
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_SW_STEP_DEBUG_EL1:
		if (!PE_i_can_has_debugger(NULL) && FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			kprintf("Software Step Debug exception from kernel.  Hanging here (by design).\n");
			for (;;) {
				;
			}

			__unreachable_ok_push
			DebuggerCall(EXC_BREAKPOINT, &context->ss);
			break;
			__unreachable_ok_pop
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_WATCHPT_MATCH_EL0:
		if (FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			handle_watchpoint(far);
			assert(0); /* Unreachable */
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_WATCHPT_MATCH_EL1:
		/*
		 * If we hit a watchpoint in kernel mode, probably in a copyin/copyout which we don't want to
		 * abort.  Turn off watchpoints and keep going; we'll turn them back on in return_from_exception..
		 */
		if (FSC_DEBUG_FAULT == ISS_SSDE_FSC(esr)) {
			arm_debug_set(NULL);
			break; /* return to first level handler */
		}
		panic("Unsupported Class %u event code. state=%p class=%u esr=%u far=%p",
		    class, state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;

	case ESR_EC_TRAP_SIMD_FP:
		handle_simd_trap(state, esr);
		assert(0);
		break;

	case ESR_EC_ILLEGAL_INSTR_SET:
		if (EXCB_ACTION_RERUN !=
		    ex_cb_invoke(EXCB_CLASS_ILLEGAL_INSTR_SET, far)) {
			// instruction is not re-executed
			panic("Illegal instruction set exception. state=%p class=%u esr=%u far=%p spsr=0x%x",
			    state, class, esr, (void *)far, get_saved_state_cpsr(state));
			assert(0);
		}
		// must clear this fault in PSR to re-run
		set_saved_state_cpsr(state, get_saved_state_cpsr(state) & (~PSR64_IL));
		break;

	case ESR_EC_MCR_MRC_CP15_TRAP:
	case ESR_EC_MCRR_MRRC_CP15_TRAP:
	case ESR_EC_MCR_MRC_CP14_TRAP:
	case ESR_EC_LDC_STC_CP14_TRAP:
	case ESR_EC_MCRR_MRRC_CP14_TRAP:
		handle_user_trapped_instruction32(state, esr);
		assert(0);
		break;

	case ESR_EC_WFI_WFE:
		// Use of WFI or WFE instruction when they have been disabled for EL0
		handle_wf_trap(state);
		assert(0);      /* Unreachable */
		break;

	default:
		panic("Unsupported synchronous exception. state=%p class=%u esr=%u far=%p",
		    state, class, esr, (void *)far);
		assert(0); /* Unreachable */
		break;
	}

	if (recover_saved) {
		thread->recover = recover_saved;
	}
}

/*
 * Uncategorized exceptions are a catch-all for general execution errors.
 * ARM64_TODO: For now, we assume this is for undefined instruction exceptions.
 */
static void
handle_uncategorized(arm_saved_state_t *state, boolean_t instrLen2)
{
	exception_type_t           exception = EXC_BAD_INSTRUCTION;
	mach_exception_data_type_t codes[2] = {EXC_ARM_UNDEFINED};
	mach_msg_type_number_t     numcodes = 2;
	uint32_t                   instr = 0;

	if (instrLen2) {
		uint16_t instr16 = 0;
		COPYIN(get_saved_state_pc(state), (char *)&instr16, sizeof(instr16));

		instr = instr16;
	} else {
		COPYIN(get_saved_state_pc(state), (char *)&instr, sizeof(instr));
	}

#if CONFIG_DTRACE
	if (tempDTraceTrapHook && (tempDTraceTrapHook(exception, state, 0, 0) == KERN_SUCCESS)) {
		return;
	}

	if (PSR64_IS_USER64(get_saved_state_cpsr(state))) {
		/*
		 * For a 64bit user process, we care about all 4 bytes of the
		 * instr.
		 */
		if (instr == FASTTRAP_ARM64_INSTR || instr == FASTTRAP_ARM64_RET_INSTR) {
			if (dtrace_user_probe(state) == KERN_SUCCESS) {
				return;
			}
		}
	} else if (PSR64_IS_USER32(get_saved_state_cpsr(state))) {
		/*
		 * For a 32bit user process, we check for thumb mode, in
		 * which case we only care about a 2 byte instruction length.
		 * For non-thumb mode, we care about all 4 bytes of the instructin.
		 */
		if (get_saved_state_cpsr(state) & PSR64_MODE_USER32_THUMB) {
			if (((uint16_t)instr == FASTTRAP_THUMB32_INSTR) ||
			    ((uint16_t)instr == FASTTRAP_THUMB32_RET_INSTR)) {
				if (dtrace_user_probe(state) == KERN_SUCCESS) {
					return;
				}
			}
		} else {
			if ((instr == FASTTRAP_ARM32_INSTR) ||
			    (instr == FASTTRAP_ARM32_RET_INSTR)) {
				if (dtrace_user_probe(state) == KERN_SUCCESS) {
					return;
				}
			}
		}
	}

#endif /* CONFIG_DTRACE */

	if (PSR64_IS_KERNEL(get_saved_state_cpsr(state))) {
		if (IS_ARM_GDB_TRAP(instr)) {
			boolean_t interrupt_state;
			vm_offset_t kstackptr;
			exception = EXC_BREAKPOINT;

			interrupt_state = ml_set_interrupts_enabled(FALSE);

			/* Save off the context here (so that the debug logic
			 * can see the original state of this thread).
			 */
			kstackptr = (vm_offset_t) current_thread()->machine.kstackptr;
			if (kstackptr) {
				((thread_kernel_state_t) kstackptr)->machine.ss = *state;
			}

			/* Hop into the debugger (typically either due to a
			 * fatal exception, an explicit panic, or a stackshot
			 * request.
			 */
			DebuggerCall(exception, state);

			(void) ml_set_interrupts_enabled(interrupt_state);
			return;
		} else {
			panic("Undefined kernel instruction: pc=%p instr=%x\n", (void*)get_saved_state_pc(state), instr);
		}
	}

	/*
	 * Check for GDB  breakpoint via illegal opcode.
	 */
	if (instrLen2) {
		if (IS_THUMB_GDB_TRAP(instr)) {
			exception = EXC_BREAKPOINT;
			codes[0] = EXC_ARM_BREAKPOINT;
			codes[1] = instr;
		} else {
			codes[1] = instr;
		}
	} else {
		if (IS_ARM_GDB_TRAP(instr)) {
			exception = EXC_BREAKPOINT;
			codes[0] = EXC_ARM_BREAKPOINT;
			codes[1] = instr;
		} else if (IS_THUMB_GDB_TRAP((instr & 0xFFFF))) {
			exception = EXC_BREAKPOINT;
			codes[0] = EXC_ARM_BREAKPOINT;
			codes[1] = instr & 0xFFFF;
		} else if (IS_THUMB_GDB_TRAP((instr >> 16))) {
			exception = EXC_BREAKPOINT;
			codes[0] = EXC_ARM_BREAKPOINT;
			codes[1] = instr >> 16;
		} else {
			codes[1] = instr;
		}
	}

	if (PSR64_IS_USER64(get_saved_state_cpsr(state))) {
		op2_log_user_trap("USER_BAD_INSTR", state, 0, 0, instr);
	}

	exception_triage(exception, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static void
handle_breakpoint(arm_saved_state_t *state)
{
	exception_type_t                        exception = EXC_BREAKPOINT;
	mach_exception_data_type_t      codes[2] = {EXC_ARM_BREAKPOINT};
	mach_msg_type_number_t          numcodes = 2;

	codes[1] = get_saved_state_pc(state);
	if (state && PSR64_IS_USER64(get_saved_state_cpsr(state))) {
		op2_log_user_trap("USER_BREAKPOINT", state, 0, 0, codes[0]);
	}
	exception_triage(exception, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static void
handle_watchpoint(vm_offset_t fault_addr)
{
	exception_type_t                        exception = EXC_BREAKPOINT;
	mach_exception_data_type_t      codes[2] = {EXC_ARM_DA_DEBUG};
	mach_msg_type_number_t          numcodes = 2;

	codes[1] = fault_addr;
	exception_triage(exception, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static void
handle_abort(arm_saved_state_t *state, uint32_t esr, vm_offset_t fault_addr, vm_offset_t recover,
    abort_inspector_t inspect_abort, abort_handler_t handler)
{
	fault_status_t          fault_code;
	vm_prot_t                       fault_type;

	inspect_abort(ESR_ISS(esr), &fault_code, &fault_type);
	handler(state, esr, fault_addr, fault_code, fault_type, recover);
}

static void
inspect_instruction_abort(uint32_t iss, fault_status_t *fault_code, vm_prot_t *fault_type)
{
	getCpuDatap()->cpu_stat.instr_ex_cnt++;
	*fault_code = ISS_IA_FSC(iss);
	*fault_type = (VM_PROT_READ | VM_PROT_EXECUTE);
}

static void
inspect_data_abort(uint32_t iss, fault_status_t *fault_code, vm_prot_t *fault_type)
{
	getCpuDatap()->cpu_stat.data_ex_cnt++;
	*fault_code = ISS_DA_FSC(iss);

	/* Cache operations report faults as write access. Change these to read access. */
	if ((iss & ISS_DA_WNR) && !(iss & ISS_DA_CM)) {
		*fault_type = (VM_PROT_READ | VM_PROT_WRITE);
	} else {
		*fault_type = (VM_PROT_READ);
	}
}

static void
handle_pc_align(arm_saved_state_t *ss)
{
	exception_type_t exc;
	mach_exception_data_type_t codes[2];
	mach_msg_type_number_t numcodes = 2;

	if (!PSR64_IS_USER(get_saved_state_cpsr(ss))) {
		panic_with_thread_kernel_state("PC alignment exception from kernel.", ss);
	}

	exc = EXC_BAD_ACCESS;
	codes[0] = EXC_ARM_DA_ALIGN;
	codes[1] = get_saved_state_pc(ss);

	exception_triage(exc, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static void
handle_sp_align(arm_saved_state_t *ss)
{
	exception_type_t exc;
	mach_exception_data_type_t codes[2];
	mach_msg_type_number_t numcodes = 2;

	if (!PSR64_IS_USER(get_saved_state_cpsr(ss))) {
		panic_with_thread_kernel_state("SP alignment exception from kernel.", ss);
	}

	exc = EXC_BAD_ACCESS;
	codes[0] = EXC_ARM_SP_ALIGN;
	codes[1] = get_saved_state_sp(ss);

	exception_triage(exc, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static void
handle_wf_trap(arm_saved_state_t *ss)
{
	exception_type_t exc;
	mach_exception_data_type_t codes[2];
	mach_msg_type_number_t numcodes = 2;

	exc = EXC_BAD_INSTRUCTION;
	codes[0] = EXC_ARM_UNDEFINED;
	codes[1] = get_saved_state_sp(ss);

	exception_triage(exc, codes, numcodes);
	assert(0); /* NOTREACHED */
}


static void
handle_sw_step_debug(arm_saved_state_t *state)
{
	thread_t thread = current_thread();
	exception_type_t exc;
	mach_exception_data_type_t codes[2];
	mach_msg_type_number_t numcodes = 2;

	if (!PSR64_IS_USER(get_saved_state_cpsr(state))) {
		panic_with_thread_kernel_state("SW_STEP_DEBUG exception from kernel.", state);
	}

	// Disable single step and unmask interrupts (in the saved state, anticipating next exception return)
	if (thread->machine.DebugData != NULL) {
		thread->machine.DebugData->uds.ds64.mdscr_el1 &= ~0x1;
	} else {
		panic_with_thread_kernel_state("SW_STEP_DEBUG exception thread DebugData is NULL.", state);
	}

	set_saved_state_cpsr((thread->machine.upcb),
	    get_saved_state_cpsr((thread->machine.upcb)) & ~(PSR64_SS | DAIF_IRQF | DAIF_FIQF));

	// Special encoding for gdb single step event on ARM
	exc = EXC_BREAKPOINT;
	codes[0] = 1;
	codes[1] = 0;

	exception_triage(exc, codes, numcodes);
	assert(0); /* NOTREACHED */
}

static int
is_vm_fault(fault_status_t status)
{
	switch (status) {
	case FSC_TRANSLATION_FAULT_L0:
	case FSC_TRANSLATION_FAULT_L1:
	case FSC_TRANSLATION_FAULT_L2:
	case FSC_TRANSLATION_FAULT_L3:
	case FSC_ACCESS_FLAG_FAULT_L1:
	case FSC_ACCESS_FLAG_FAULT_L2:
	case FSC_ACCESS_FLAG_FAULT_L3:
	case FSC_PERMISSION_FAULT_L1:
	case FSC_PERMISSION_FAULT_L2:
	case FSC_PERMISSION_FAULT_L3:
		return TRUE;
	default:
		return FALSE;
	}
}

static int
is_translation_fault(fault_status_t status)
{
	switch (status) {
	case FSC_TRANSLATION_FAULT_L0:
	case FSC_TRANSLATION_FAULT_L1:
	case FSC_TRANSLATION_FAULT_L2:
	case FSC_TRANSLATION_FAULT_L3:
		return TRUE;
	default:
		return FALSE;
	}
}

#if __ARM_PAN_AVAILABLE__
static int
is_permission_fault(fault_status_t status)
{
	switch (status) {
	case FSC_PERMISSION_FAULT_L1:
	case FSC_PERMISSION_FAULT_L2:
	case FSC_PERMISSION_FAULT_L3:
		return TRUE;
	default:
		return FALSE;
	}
}
#endif

static int
is_alignment_fault(fault_status_t status)
{
	return status == FSC_ALIGNMENT_FAULT;
}

static int
is_parity_error(fault_status_t status)
{
	switch (status) {
	case FSC_SYNC_PARITY:
	case FSC_ASYNC_PARITY:
	case FSC_SYNC_PARITY_TT_L1:
	case FSC_SYNC_PARITY_TT_L2:
	case FSC_SYNC_PARITY_TT_L3:
		return TRUE;
	default:
		return FALSE;
	}
}

static void
handle_user_abort(arm_saved_state_t *state, uint32_t esr, vm_offset_t fault_addr,
    fault_status_t fault_code, vm_prot_t fault_type, vm_offset_t recover)
{
	exception_type_t                exc = EXC_BAD_ACCESS;
	mach_exception_data_type_t      codes[2];
	mach_msg_type_number_t          numcodes = 2;
	thread_t                        thread = current_thread();

	(void)esr;
	(void)state;

	if (ml_at_interrupt_context()) {
		panic_with_thread_kernel_state("Apparently on interrupt stack when taking user abort!\n", state);
	}

	thread->iotier_override = THROTTLE_LEVEL_NONE; /* Reset IO tier override before handling abort from userspace */

	if (is_vm_fault(fault_code)) {
		kern_return_t   result = KERN_FAILURE;
		vm_map_t        map = thread->map;
		vm_offset_t     vm_fault_addr = fault_addr;

		assert(map != kernel_map);

		if (!(fault_type & VM_PROT_EXECUTE) && user_tbi_enabled()) {
			vm_fault_addr = tbi_clear(fault_addr);
		}

#if CONFIG_DTRACE
		if (thread->options & TH_OPT_DTRACE) {  /* Executing under dtrace_probe? */
			if (dtrace_tally_fault(vm_fault_addr)) { /* Should a user mode fault under dtrace be ignored? */
				if (recover) {
					set_saved_state_pc(state, recover);
				} else {
					boolean_t intr = ml_set_interrupts_enabled(FALSE);
					panic_with_thread_kernel_state("copyin/out has no recovery point", state);
					(void) ml_set_interrupts_enabled(intr);
				}
				return;
			} else {
				boolean_t intr = ml_set_interrupts_enabled(FALSE);
				panic_with_thread_kernel_state("Unexpected UMW page fault under dtrace_probe", state);
				(void) ml_set_interrupts_enabled(intr);
				return;
			}
		}
#else
		(void)recover;
#endif

#if CONFIG_PGTRACE
		if (pgtrace_enabled) {
			/* Check to see if trace bit is set */
			result = pmap_pgtrace_fault(map->pmap, fault_addr, state);
			if (result == KERN_SUCCESS) {
				return;
			}
		}
#endif

		/* check to see if it is just a pmap ref/modify fault */

		if ((result != KERN_SUCCESS) && !is_translation_fault(fault_code)) {
			result = arm_fast_fault(map->pmap, trunc_page(vm_fault_addr), fault_type, TRUE);
		}
		if (result != KERN_SUCCESS) {
			{
				/* We have to fault the page in */
				result = vm_fault(map, vm_fault_addr, fault_type,
				    /* change_wiring */ FALSE, VM_KERN_MEMORY_NONE, THREAD_ABORTSAFE,
				    /* caller_pmap */ NULL, /* caller_pmap_addr */ 0);
			}
		}
		if (result == KERN_SUCCESS || result == KERN_ABORTED) {
			thread_exception_return();
			/* NOTREACHED */
		}

		codes[0] = result;
	} else if (is_alignment_fault(fault_code)) {
		codes[0] = EXC_ARM_DA_ALIGN;
	} else if (is_parity_error(fault_code)) {
#if defined(APPLE_ARM64_ARCH_FAMILY)
		if (fault_code == FSC_SYNC_PARITY) {
			arm64_platform_error(state, esr, fault_addr);
			thread_exception_return();
			/* NOTREACHED */
		}
#else
		panic("User parity error.");
#endif
	} else {
		codes[0] = KERN_FAILURE;
	}

	codes[1] = fault_addr;
	op2_log_user_trap("USER_FATAL_ABORT", state, fault_addr, esr, codes[0]);
	exception_triage(exc, codes, numcodes);
	assert(0); /* NOTREACHED */
}

#if __ARM_PAN_AVAILABLE__
static int
is_pan_fault(arm_saved_state_t *state, uint32_t esr, vm_offset_t fault_addr, fault_status_t fault_code)
{
	// PAN (Privileged Access Never) fault occurs for data read/write in EL1 to
	// virtual address that is readable/writeable from both EL1 and EL0

	// To check for PAN fault, we evaluate if the following conditions are true:
	// 1. This is a permission fault
	// 2. PAN is enabled
	// 3. AT instruction (on which PAN has no effect) on the same faulting address
	// succeeds

	vm_offset_t pa;

	if (!(is_permission_fault(fault_code) && get_saved_state_cpsr(state) & PSR64_PAN)) {
		return FALSE;
	}

	if (esr & ISS_DA_WNR) {
		pa = mmu_kvtop_wpreflight(fault_addr);
	} else {
		pa = mmu_kvtop(fault_addr);
	}
	return (pa)? TRUE: FALSE;
}
#endif

static void
handle_kernel_abort(arm_saved_state_t *state, uint32_t esr, vm_offset_t fault_addr,
    fault_status_t fault_code, vm_prot_t fault_type, vm_offset_t recover)
{
	thread_t                thread = current_thread();
	(void)esr;

#if CONFIG_DTRACE
	if (is_vm_fault(fault_code) && thread->options & TH_OPT_DTRACE) {       /* Executing under dtrace_probe? */
		if (dtrace_tally_fault(fault_addr)) { /* Should a fault under dtrace be ignored? */
			/*
			 * Point to next instruction, or recovery handler if set.
			 */
			if (recover) {
				set_saved_state_pc(state, recover);
			} else {
				set_saved_state_pc(state, get_saved_state_pc(state) + 4);
			}
			return;
		} else {
			boolean_t intr = ml_set_interrupts_enabled(FALSE);
			panic_with_thread_kernel_state("Unexpected page fault under dtrace_probe", state);
			(void) ml_set_interrupts_enabled(intr);
			return;
		}
	}
#endif

#if !CONFIG_PGTRACE /* This will be moved next to pgtrace fault evaluation */
	if (ml_at_interrupt_context()) {
		panic_with_thread_kernel_state("Unexpected abort while on interrupt stack.", state);
	}
#endif

	if (is_vm_fault(fault_code)) {
		kern_return_t   result = KERN_FAILURE;
		vm_map_t        map;
		int             interruptible;

		/*
		 * Ensure no faults in the physical aperture. This could happen if
		 * a page table is incorrectly allocated from the read only region
		 * when running with KTRR.
		 */


#if __ARM_PAN_AVAILABLE__ && defined(CONFIG_XNUPOST)
		if (is_permission_fault(fault_code) && !(get_saved_state_cpsr(state) & PSR64_PAN) &&
		    (pan_ro_addr != 0) && (fault_addr == pan_ro_addr)) {
			++pan_exception_level;
			// On an exception taken from a PAN-disabled context, verify
			// that PAN is re-enabled for the exception handler and that
			// accessing the test address produces a PAN fault.
			pan_fault_value = *(char *)pan_test_addr;
			set_saved_state_pc(state, get_saved_state_pc(state) + 4);
			return;
		}
#endif

		if (fault_addr >= gVirtBase && fault_addr < static_memory_end) {
			panic_with_thread_kernel_state("Unexpected fault in kernel static region\n", state);
		}

		if (VM_KERNEL_ADDRESS(fault_addr) || thread == THREAD_NULL) {
			map = kernel_map;
			interruptible = THREAD_UNINT;
		} else {
			map = thread->map;
			interruptible = THREAD_ABORTSAFE;
		}

#if CONFIG_PGTRACE
		if (pgtrace_enabled) {
			/* Check to see if trace bit is set */
			result = pmap_pgtrace_fault(map->pmap, fault_addr, state);
			if (result == KERN_SUCCESS) {
				return;
			}
		}

		if (ml_at_interrupt_context()) {
			panic_with_thread_kernel_state("Unexpected abort while on interrupt stack.", state);
		}
#endif

		/* check to see if it is just a pmap ref/modify fault */
		if (!is_translation_fault(fault_code)) {
			result = arm_fast_fault(map->pmap, trunc_page(fault_addr), fault_type, FALSE);
			if (result == KERN_SUCCESS) {
				return;
			}
		}

		if (result != KERN_PROTECTION_FAILURE) {
			/*
			 *  We have to "fault" the page in.
			 */
			result = vm_fault(map, fault_addr, fault_type,
			    /* change_wiring */ FALSE, VM_KERN_MEMORY_NONE, interruptible,
			    /* caller_pmap */ NULL, /* caller_pmap_addr */ 0);
		}

		if (result == KERN_SUCCESS) {
			return;
		}

		/*
		 *  If we have a recover handler, invoke it now.
		 */
		if (recover) {
			set_saved_state_pc(state, recover);
			return;
		}

#if __ARM_PAN_AVAILABLE__
		if (is_pan_fault(state, esr, fault_addr, fault_code)) {
#ifdef CONFIG_XNUPOST
			if ((pan_test_addr != 0) && (fault_addr == pan_test_addr)) {
				++pan_exception_level;
				// read the user-accessible value to make sure
				// pan is enabled and produces a 2nd fault from
				// the exception handler
				if (pan_exception_level == 1) {
					pan_fault_value = *(char *)pan_test_addr;
				}
				// this fault address is used for PAN test
				// disable PAN and rerun
				set_saved_state_cpsr(state,
				    get_saved_state_cpsr(state) & (~PSR64_PAN));
				return;
			}
#endif
			panic_with_thread_kernel_state("Privileged access never abort.", state);
		}
#endif

#if CONFIG_PGTRACE
	} else if (ml_at_interrupt_context()) {
		panic_with_thread_kernel_state("Unexpected abort while on interrupt stack.", state);
#endif
	} else if (is_alignment_fault(fault_code)) {
		panic_with_thread_kernel_state("Unaligned kernel data abort.", state);
	} else if (is_parity_error(fault_code)) {
#if defined(APPLE_ARM64_ARCH_FAMILY)
		if (fault_code == FSC_SYNC_PARITY) {
			arm64_platform_error(state, esr, fault_addr);
			return;
		}
#else
		panic_with_thread_kernel_state("Kernel parity error.", state);
#endif
	} else {
		kprintf("Unclassified kernel abort (fault_code=0x%x)\n", fault_code);
	}

	panic_with_thread_kernel_state("Kernel data abort.", state);
}

extern void syscall_trace(struct arm_saved_state * regs);

static void
handle_svc(arm_saved_state_t *state)
{
	int trap_no = get_saved_state_svc_number(state);
	thread_t thread = current_thread();
	struct proc *p;

#define handle_svc_kprintf(x...) /* kprintf("handle_svc: " x) */

#define TRACE_SYSCALL 1
#if TRACE_SYSCALL
	syscall_trace(state);
#endif

	thread->iotier_override = THROTTLE_LEVEL_NONE; /* Reset IO tier override before handling SVC from userspace */

	if (trap_no == (int)PLATFORM_SYSCALL_TRAP_NO) {
		platform_syscall(state);
		panic("Returned from platform_syscall()?");
	}

	mach_kauth_cred_uthread_update();

	if (trap_no < 0) {
		if (trap_no == -3) {
			handle_mach_absolute_time_trap(state);
			return;
		} else if (trap_no == -4) {
			handle_mach_continuous_time_trap(state);
			return;
		}

		/* Counting perhaps better in the handler, but this is how it's been done */
		thread->syscalls_mach++;
		mach_syscall(state);
	} else {
		/* Counting perhaps better in the handler, but this is how it's been done */
		thread->syscalls_unix++;
		p = get_bsdthreadtask_info(thread);

		assert(p);

		unix_syscall(state, thread, (struct uthread*)thread->uthread, p);
	}
}

static void
handle_mach_absolute_time_trap(arm_saved_state_t *state)
{
	uint64_t now = mach_absolute_time();
	saved_state64(state)->x[0] = now;
}

static void
handle_mach_continuous_time_trap(arm_saved_state_t *state)
{
	uint64_t now = mach_continuous_time();
	saved_state64(state)->x[0] = now;
}

static void
handle_msr_trap(arm_saved_state_t *state, uint32_t iss)
{
	exception_type_t           exception = EXC_BAD_INSTRUCTION;
	mach_exception_data_type_t codes[2] = {EXC_ARM_UNDEFINED};
	mach_msg_type_number_t     numcodes = 2;
	uint32_t                   instr = 0;

	(void)iss;

	if (!is_saved_state64(state)) {
		panic("MSR/MRS trap (EC 0x%x) from 32-bit state\n", ESR_EC_MSR_TRAP);
	}

	if (PSR64_IS_KERNEL(get_saved_state_cpsr(state))) {
		panic("MSR/MRS trap (EC 0x%x) from kernel\n", ESR_EC_MSR_TRAP);
	}

	COPYIN(get_saved_state_pc(state), (char *)&instr, sizeof(instr));
	codes[1] = instr;

	exception_triage(exception, codes, numcodes);
}

static void
handle_user_trapped_instruction32(arm_saved_state_t *state, uint32_t esr)
{
	exception_type_t           exception = EXC_BAD_INSTRUCTION;
	mach_exception_data_type_t codes[2] = {EXC_ARM_UNDEFINED};
	mach_msg_type_number_t     numcodes = 2;
	uint32_t                   instr = 0;

	if (is_saved_state64(state)) {
		panic("ESR (0x%x) for instruction trapped from U32, but saved state is 64-bit.", esr);
	}

	if (PSR64_IS_KERNEL(get_saved_state_cpsr(state))) {
		panic("ESR (0x%x) for instruction trapped from U32, actually came from kernel?", esr);
	}

	COPYIN(get_saved_state_pc(state), (char *)&instr, sizeof(instr));
	codes[1] = instr;

	exception_triage(exception, codes, numcodes);
}

static void
handle_simd_trap(arm_saved_state_t *state, uint32_t esr)
{
	exception_type_t           exception = EXC_BAD_INSTRUCTION;
	mach_exception_data_type_t codes[2] = {EXC_ARM_UNDEFINED};
	mach_msg_type_number_t     numcodes = 2;
	uint32_t                   instr = 0;

	if (PSR64_IS_KERNEL(get_saved_state_cpsr(state))) {
		panic("ESR (0x%x) for SIMD trap from userland, actually came from kernel?", esr);
	}

	COPYIN(get_saved_state_pc(state), (char *)&instr, sizeof(instr));
	codes[1] = instr;

	exception_triage(exception, codes, numcodes);
}

void
sleh_irq(arm_saved_state_t *state)
{
	uint64_t     timestamp            = 0;
	uint32_t     old_entropy_data     = 0;
	uint32_t *   old_entropy_data_ptr = NULL;
	uint32_t *   new_entropy_data_ptr = NULL;
	cpu_data_t * cdp                  = getCpuDatap();
#if DEVELOPMENT || DEBUG
	int preemption_level = get_preemption_level();
#endif

/*
 * MSM8916 uses the same in-line GICv2 dispatch as MSM8994.
 *
 * The generic path below calls cdp->interrupt_handler() unconditionally, and
 * nothing installs one here: ml_install_interrupt_handler() is a platform
 * driver entry point, called from IOKit once the interrupt-controller nub
 * matches -- which is long after kernel_bootstrap. This port, however, enables
 * the GIC and arms CNTV from pe_arm_init_interrupts(), i.e. far earlier, so the
 * first vtimer interrupt arrives while interrupt_handler is still NULL. The
 * blr lands on address 0 and the kernel takes an instruction fetch abort:
 *
 *   panic(cpu 0): Kernel instruction fetch abort
 *     pc: 0x0  esr: 0x86000005  far: 0x0  lr: sleh_irq+0x44
 *
 * which is exactly what happened right after "kernel_bootstrap_thread:
 * sched_startup". Reading GICC_IAR ourselves and handling the vtimer in place
 * keeps the clock running without depending on a driver that does not exist.
 */
#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
	if (op2_gic_cpu_base != 0) {
		volatile uint32_t *gicc = (volatile uint32_t *)op2_gic_cpu_base;
		uint32_t iar = gicc[0x000c / 4]; // GICC_IAR
		bool is_aiar = false;
		if ((iar & 0x3ff) == 1022) {
			iar = gicc[0x0020 / 4]; // GICC_AIAR (Aliased IAR for Group 0 in NS view)
			is_aiar = true;
		}
		uint32_t intid = iar & 0x3ff;

		static int op2_irq_dbg = 0;
		if (op2_irq_dbg++ < 20) {
			kprintf("[sleh_irq: iar=0x%x intid=%u vtimer=%u aiar=%d]\n", iar, intid, op2_vtimer_intid, (int)is_aiar);
		}

		if (intid >= 1020 && intid <= 1023) {
			return; // Spurious interrupt
		}

		if (intid == op2_vtimer_intid) {
			sleh_interrupt_handler_prologue(state, DBG_INTR_TYPE_TIMER);
			cdp->cpu_decrementer = -1; // Large

			op2_timer_tick_count++;
			/*
			 * Diagnostic rate. The old rule (first 10, then every
			 * 10000th) printed nothing at all over a 200 s run, which
			 * made "system idle" and "system wedged" look identical.
			 * A periodic tick answers two questions during the
			 * post-early-boot silence: is the timer still firing, and
			 * is storage I/O still making progress? A rising tick
			 * with frozen read counters means the system is blocked
			 * in userspace; both frozen means the CPU is wedged.
			 *
			 * Every 500th, not every 100th: at ~218 Hz that is ~2.3 s
			 * instead of ~0.46 s, which is still far finer than the
			 * questions above need. The finer rate cost 590 lines in
			 * B108's 2468-line window -- a quarter of the ring spent
			 * re-confirming that the timer was still ticking.
			 */
			if (op2_timer_tick_count <= 10 || (op2_timer_tick_count % 500) == 0) {
				extern uint64_t op2_emmc_blocks_read(void);
				extern uint64_t op2_emmc_multi_count(void);
				extern volatile int op2_progress_suppress;

				/*
				 * This print must not refresh the silence
				 * detector: it fires on a timer, so counting
				 * it as progress would mean op2_deadline could
				 * never fire and a real hang would look like
				 * a healthy boot.
				 */
				op2_progress_suppress++;
				kprintf("timer tick: %llu reads=%llu multi=%llu pc=0x%llx\n",
				    (unsigned long long)op2_timer_tick_count,
				    (unsigned long long)op2_emmc_blocks_read(),
				    (unsigned long long)op2_emmc_multi_count(),
				    (unsigned long long)get_saved_state_pc(state));
				op2_progress_suppress--;
			}

			rtclock_intr(TRUE);

			/*
			 * If CNTV_TVAL is not re-armed to a positive value by rtclock_intr,
			 * re-arm to fallback interval (10ms) so the level interrupt clears.
			 */
			int64_t tval = 0;
			__asm__ volatile("mrs %0, CNTV_TVAL_EL0" : "=r"(tval));
			if ((int32_t)tval <= 0) {
				uint32_t fallback = (uint32_t)(gPEClockFrequencyInfo.timebase_frequency_hz / 100);
				if (fallback == 0) fallback = 192000;
				__asm__ volatile("msr CNTV_TVAL_EL0, %0" : : "r"((uint64_t)fallback));
			}

			sleh_interrupt_handler_epilogue();
			if (is_aiar) {
				gicc[0x0024 / 4] = iar; // GICC_AEOIR
			} else {
				gicc[0x0010 / 4] = iar; // GICC_EOIR
			}
		} else if (intid < 16) {
			sleh_interrupt_handler_prologue(state, DBG_INTR_TYPE_IPI);
			if (is_aiar) {
				gicc[0x0024 / 4] = iar; // GICC_AEOIR
			} else {
				gicc[0x0010 / 4] = iar; // GICC_EOIR
			}
			__builtin_arm_isb(ISB_SY);
			cpu_signal_handler();
			sleh_interrupt_handler_epilogue();
		} else {
			sleh_interrupt_handler_prologue(state, DBG_INTR_TYPE_OTHER);
			if (cdp->interrupt_handler) {
				cdp->interrupt_handler(cdp->interrupt_target,
				    cdp->interrupt_refCon,
				    cdp->interrupt_nub,
				    intid);
			}
			sleh_interrupt_handler_epilogue();
			if (is_aiar) {
				gicc[0x0024 / 4] = iar; // GICC_AEOIR
			} else {
				gicc[0x0010 / 4] = iar; // GICC_EOIR
			}
		}

		/* We use interrupt timing as an entropy source. */
		timestamp = ml_get_timebase();
		old_entropy_data_ptr = EntropyData.index_ptr;
		new_entropy_data_ptr = old_entropy_data_ptr + 1;
		if (new_entropy_data_ptr >= &EntropyData.buffer[ENTROPY_BUFFER_SIZE]) {
			new_entropy_data_ptr = EntropyData.buffer;
		}
		EntropyData.index_ptr = new_entropy_data_ptr;
		old_entropy_data = *old_entropy_data_ptr;
		*old_entropy_data_ptr = (uint32_t)timestamp ^ __ror(old_entropy_data, 9);
#if DEVELOPMENT || DEBUG
		if (preemption_level != get_preemption_level()) {
			panic("irq handler intid %u changed preemption level from %d to %d", intid, preemption_level, get_preemption_level());
		}
#endif
		return;
	}
#endif

	sleh_interrupt_handler_prologue(state, DBG_INTR_TYPE_OTHER);

	/* Run the registered interrupt handler. */
	cdp->interrupt_handler(cdp->interrupt_target,
	    cdp->interrupt_refCon,
	    cdp->interrupt_nub,
	    cdp->interrupt_source);

	/* We use interrupt timing as an entropy source. */
	timestamp = ml_get_timebase();

	/*
	 * The buffer index is subject to races, but as these races should only
	 * result in multiple CPUs updating the same location, the end result
	 * should be that noise gets written into the entropy buffer.  As this
	 * is the entire point of the entropy buffer, we will not worry about
	 * these races for now.
	 */
	old_entropy_data_ptr = EntropyData.index_ptr;
	new_entropy_data_ptr = old_entropy_data_ptr + 1;

	if (new_entropy_data_ptr >= &EntropyData.buffer[ENTROPY_BUFFER_SIZE]) {
		new_entropy_data_ptr = EntropyData.buffer;
	}

	EntropyData.index_ptr = new_entropy_data_ptr;

	/* Mix the timestamp data and the old data together. */
	old_entropy_data = *old_entropy_data_ptr;
	*old_entropy_data_ptr = (uint32_t)timestamp ^ __ror(old_entropy_data, 9);

	sleh_interrupt_handler_epilogue();
#if DEVELOPMENT || DEBUG
	if (preemption_level != get_preemption_level()) {
		panic("irq handler %p changed preemption level from %d to %d", cdp->interrupt_handler, preemption_level, get_preemption_level());
	}
#endif
}

void
sleh_fiq(arm_saved_state_t *state)
{
	unsigned int type   = DBG_INTR_TYPE_UNKNOWN;
#if DEVELOPMENT || DEBUG
	int preemption_level = get_preemption_level();
#endif

#if MONOTONIC_FIQ
	uint64_t pmcr0 = 0, upmsr = 0;
#endif /* MONOTONIC_FIQ */

#if MONOTONIC_FIQ
	if (mt_pmi_pending(&pmcr0, &upmsr)) {
		type = DBG_INTR_TYPE_PMI;
	} else
#endif /* MONOTONIC_FIQ */
	if (ml_get_timer_pending()) {
		type = DBG_INTR_TYPE_TIMER;
	}

	sleh_interrupt_handler_prologue(state, type);

	static int op2_fiq_dbg = 0;
	if (op2_fiq_dbg++ < 10) {
		kprintf("[sleh_fiq: type=%u]\n", type);
	}

#if MONOTONIC_FIQ
	if (type == DBG_INTR_TYPE_PMI) {
		mt_fiq(getCpuDatap(), pmcr0, upmsr);
	} else
#endif /* MONOTONIC_FIQ */
	{
		/*
		 * We don't know that this is a timer, but we don't have insight into
		 * the other interrupts that go down this path.
		 */

		cpu_data_t *cdp = getCpuDatap();

		cdp->cpu_decrementer = -1; /* Large */

		/*
		 * ARM64_TODO: whether we're coming from userland is ignored right now.
		 * We can easily thread it through, but not bothering for the
		 * moment (AArch32 doesn't either).
		 */
		rtclock_intr(TRUE);
	}

	sleh_interrupt_handler_epilogue();
#if DEVELOPMENT || DEBUG
	if (preemption_level != get_preemption_level()) {
		panic("fiq type %u changed preemption level from %d to %d", type, preemption_level, get_preemption_level());
	}
#endif
}

void
sleh_serror(arm_context_t *context, uint32_t esr, vm_offset_t far)
{
	arm_saved_state_t               *state = &context->ss;
#if DEVELOPMENT || DEBUG
	int preemption_level = get_preemption_level();
#endif

	ASSERT_CONTEXT_SANITY(context);
	arm64_platform_error(state, esr, far);
#if DEVELOPMENT || DEBUG
	if (preemption_level != get_preemption_level()) {
		panic("serror changed preemption level from %d to %d", preemption_level, get_preemption_level());
	}
#endif
}

void
mach_syscall_trace_exit(
	unsigned int retval,
	unsigned int call_number)
{
	KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE,
	    MACHDBG_CODE(DBG_MACH_EXCP_SC, (call_number)) | DBG_FUNC_END,
	    retval, 0, 0, 0, 0);
}

__attribute__((noreturn))
void
thread_syscall_return(kern_return_t error)
{
	thread_t thread;
	struct arm_saved_state *state;

	thread = current_thread();
	state = get_user_regs(thread);

	assert(is_saved_state64(state));
	saved_state64(state)->x[0] = error;

#if DEBUG || DEVELOPMENT
	kern_allocation_name_t
	prior __assert_only = thread_get_kernel_state(thread)->allocation_name;
	assertf(prior == NULL, "thread_set_allocation_name(\"%s\") not cleared", kern_allocation_get_name(prior));
#endif /* DEBUG || DEVELOPMENT */

	if (kdebug_enable) {
		/* Invert syscall number (negative for a mach syscall) */
		mach_syscall_trace_exit(error, (-1) * get_saved_state_svc_number(state));
	}

	thread_exception_return();
}

#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
/*
 * OP2 first-spawn ring: with syscall tracing off (its spew wraps ramoops),
 * spawn visibility is lost. Remember each unique spawn/exec target path
 * (first occurrence only, bounded) and dump from the deadline panic.
 * Single CPU, syscall-entry context: no locking, no printf here.
 */
#define OP2_SPAWN_RING_N 128
static char op2_spawn_ring[OP2_SPAWN_RING_N][64];
static unsigned op2_spawn_count = 0;

static void
op2_spawn_ring_record(const char *path)
{
	for (unsigned i = 0; i < op2_spawn_count && i < OP2_SPAWN_RING_N; i++) {
		const char *a = op2_spawn_ring[i];
		const char *b = path;
		while (*a && *a == *b) {
			a++;
			b++;
		}
		if (*a == *b) {
			return;
		}
	}
	/* SMP: unique slot per writer. */
	unsigned slot = __atomic_fetch_add(&op2_spawn_count, 1, __ATOMIC_RELAXED);
	if (slot < OP2_SPAWN_RING_N) {
		char *d = op2_spawn_ring[slot];
		for (unsigned i = 0; i < sizeof(op2_spawn_ring[0]) - 1; i++) {
			d[i] = path[i];
			if (path[i] == '\0') {
				break;
			}
		}
		d[sizeof(op2_spawn_ring[0]) - 1] = '\0';
	}
}

void op2_dump_spawn_ring(void);

void
op2_dump_spawn_ring(void)
{
	kprintf("OP2 SPAWN RING: %u unique targets\n", op2_spawn_count);
	for (unsigned i = 0; i < op2_spawn_count && i < OP2_SPAWN_RING_N; i++) {
		kprintf("OP2 SPAWN #%u: '%s'\n", i, op2_spawn_ring[i]);
	}
}
#endif /* ARM64_BOARD_CONFIG_MSM8994 */

/*
 * Userland log relay.
 *
 * Nothing a daemon says has ever reached this ring. Two reasons, both
 * structural: launchd gives every job /dev/null for stdio, and syslog(3)
 * sendto()s to /var/run/syslog where no syslogd is listening. So the
 * messages are formatted and then discarded -- which is why diagnosing
 * SpringBoard has meant guessing from kernel-side counters alone.
 *
 * Copy the payload out at the syscall boundary instead, before the fd or the
 * socket decides to throw it away. Only for the two processes whose own
 * diagnostics answer "where did I stop?".
 *
 * Cost control matters: this runs on every write() and sendto() in the
 * system. The comm check is a short compare, and the line budget is hard,
 * because the ramoops ring keeps only the first ~36 KB of a boot.
 */
#define OP2_ULOG_LINES   70
#define OP2_ULOG_BYTES   200
#define OP2_ULOG_CTRL    12      /* launchd, control only */

static int op2_ulog_left = OP2_ULOG_LINES;
static int op2_ulog_ctrl_left = OP2_ULOG_CTRL;

/*
 * Counters, not lines. The ring is a 260 KB circular buffer that keeps only
 * the tail of a boot (B119's dump began at t~20 s), so an early kprintf can
 * be overwritten and look exactly like a hook that never ran. These are
 * sampled by the probe thread instead, which survives the wrap.
 */
uint32_t op2_ulog_sbw, op2_ulog_sbs;
uint32_t op2_ulog_bbw, op2_ulog_bbs;
uint32_t op2_ulog_lds;

/*
 * Third class: every other process, syslog only, complaints only.
 *
 * SpringBoard never reaches its own logging, so the useful evidence is the
 * daemon on the *other* side of the request it is waiting on. Without this,
 * "the peer refused" and "the peer never answered" look identical from
 * SpringBoard's side -- both are just a parked receive.
 */
#define OP2_ULOG_ANY 60
static int op2_ulog_any_left = OP2_ULOG_ANY;

static int
op2_ulog_bad(const char * s)
{
	static const char * kw[] = {
		"fail", "Fail", "error", "Error", "denied", "Denied",
		"timeout", "Timeout", "unable", "Unable", "refus", "invalid",
		"Invalid", "no such", "No such"
	};

	for (size_t k = 0; k < sizeof(kw) / sizeof(kw[0]); k++) {
		if (strnstr(s, kw[k], strlen(s)) != NULL) {
			return 1;
		}
	}
	return 0;
}

static void
op2_ulog_relay(struct arm_saved_state * regs, int64_t sys)
{
	extern int proc_selfpid(void);
	extern void proc_selfname(char * buf, int size);
	char comm[32] = {0};
	char lb[OP2_ULOG_BYTES];
	size_t n;
	int pid;
	int ctrl;
	int any = 0;

	proc_selfname(comm, sizeof(comm));
	/*
	 * launchd is the control, not a target: it is known to sendto() its
	 * syslog socket, so a line from it proves the hook is reachable and
	 * that a silent SpringBoard is genuinely silent.
	 */
	ctrl = (strcmp(comm, "launchd") == 0);
	if (ctrl) {
		op2_ulog_lds++;
		if (op2_ulog_ctrl_left <= 0) {
			return;
		}
	} else if (strcmp(comm, "SpringBoard") == 0) {
		if (sys == 4) {
			op2_ulog_sbw++;
		} else {
			op2_ulog_sbs++;
		}
	} else if (strcmp(comm, "backboardd") == 0) {
		if (sys == 4) {
			op2_ulog_bbw++;
		} else {
			op2_ulog_bbs++;
		}
	} else if (sys == 133 && op2_ulog_any_left > 0) {
		op2_ulog_any_left--;
		any = 1;
	} else {
		return;
	}
	/*
	 * Counted. Now decide whether this one is also worth a ring line; the
	 * budget limits output only, never the counters.
	 */
	if (!any && op2_ulog_left <= 0) {
		return;
	}
	n = (size_t)saved_state64(regs)->x[2];
	if (n == 0) {
		return;
	}
	if (n > sizeof(lb) - 1) {
		n = sizeof(lb) - 1;
	}
	if (copyin((user_addr_t)saved_state64(regs)->x[1], lb, n) != 0) {
		return;
	}
	lb[n] = '\0';
	while (n > 0 && (lb[n - 1] == '\n' || lb[n - 1] == '\r')) {
		lb[--n] = '\0';
	}
	if (n == 0) {
		return;
	}
	/*
	 * The ring is parsed as text, so a binary payload would corrupt
	 * every line after it. Keep printable ASCII and fold the rest.
	 */
	for (size_t i = 0; i < n; i++) {
		unsigned char c = (unsigned char)lb[i];
		if (c < 0x20 || c > 0x7e) {
			lb[i] = (c == '\t') ? ' ' : '.';
		}
	}
	if (any) {
		if (!op2_ulog_bad(lb)) {
			return;
		}
		kprintf("ULOG!: p=%d[%s] %s\n", proc_selfpid(), comm, lb);
		return;
	}
	pid = proc_selfpid();
	if (ctrl) {
		op2_ulog_ctrl_left--;
	}
	op2_ulog_left--;
	kprintf("ULOG: p=%d[%s] %s=%lld: %s\n", pid, comm,
	    (sys == 4) ? "wr" : "sd",
	    (long long)saved_state64(regs)->x[0], lb);
}

/*
 * Which Mach service is SpringBoard talking to?
 *
 * B116 left it idle in an XPC-style receive (MACH_RCV_LARGE |
 * MACH_RCV_LARGE_IDENTITY | MACH_RCV_SYNC_WAIT) with only two threads and no
 * keybag call yet, so it is waiting for a reply that never comes. The send
 * half of that exchange is the evidence: msgh_remote_port is the destination
 * port name and msgh_id identifies the routine. Log the sends only, so a
 * receive that blocks forever cannot hide the last thing it asked for.
 */
#define OP2_SBMM_LINES 40

static int op2_sbmm_left = OP2_SBMM_LINES;
/*
 * Header lines are capped at OP2_SBMM_LINES, but the name scan must outlive
 * them: the interesting XPC connection is created after the notify_register
 * burst, so stopping both at 40 sends would stop scanning exactly where it
 * starts to matter.
 */
static int op2_sbmm_calls = 200;

/*
 * Port names are per-task integers, so `rmt=1799` is not an answer. The
 * service name is though, and for a MIG request like bootstrap_look_up2 it
 * travels inline in the message body (mig passes `in string_t` by value).
 * Scan the body for reverse-DNS names rather than trusting msgh_size, which
 * reads as nonsense on several of these messages.
 *
 * Printing only runs that start with "com." keeps binary descriptor noise
 * out, and the last-name check collapses the repeats: SpringBoard re-sends
 * the same name on every retry.
 */
static void
op2_sbmm_strings(user_addr_t msg)
{
	static char seen[16][48];
	static int nseen;
	char body[256];
	char nm[64];

	/*
	 * Walk the whole message in chunks rather than one 224-byte window:
	 * B119's narrow scan only reached the notify_register names, which are
	 * the first thing SpringBoard does. A bootstrap look_up2 body carries
	 * the service name inline, so scanning further in is what names the
	 * XPC connection. Each chunk is copied separately so a fault near the
	 * end cannot cost us the names already found.
	 */
	for (int c = 0; c < 4; c++) {
		if (copyin(msg + 24 + (user_addr_t)c * sizeof(body), body,
		    sizeof(body)) != 0) {
			return;
		}
		for (size_t i = 0; i + 4 < sizeof(body); i++) {
			if (body[i] != 'c' || body[i + 1] != 'o' ||
			    body[i + 2] != 'm' || body[i + 3] != '.') {
				continue;
			}
			size_t j = i;
			while (j < sizeof(body) && body[j] >= 0x20 &&
			    body[j] <= 0x7e) {
				j++;
			}
			size_t k = j - i;
			if (k >= 8) {
				int dup = 0;
				if (k > sizeof(nm) - 1) {
					k = sizeof(nm) - 1;
				}
				memcpy(nm, body + i, k);
				nm[k] = '\0';
				for (int s = 0; s < nseen; s++) {
					if (strcmp(seen[s], nm) == 0) {
						dup = 1;
						break;
					}
				}
				if (!dup && nseen < 16) {
					strlcpy(seen[nseen++], nm,
					    sizeof(seen[0]));
					kprintf("OP2 SBSTR: %s\n", nm);
				}
			}
			i = j;
		}
	}
}

/*
 * Same scan as op2_sbmm_strings(), but it stores the last name it finds into
 * `out` instead of printing, so the send ring can carry it.
 *
 * This is what names the *destination* of a send. A bootstrap look_up2 request
 * carries the service name inline, and the very next XPC request goes to the
 * port launchd returned for it -- so the name recorded on the bootstrap send
 * is the service that the following send talks to. That is the link the port
 * numbers alone can never provide, because port names are per-task integers.
 */
static void
op2_sb_capture_name(user_addr_t msg, char *out, int outn)
{
	char body[256];

	out[0] = '\0';
	for (int c = 0; c < 4; c++) {
		if (copyin(msg + 24 + (user_addr_t)c * sizeof(body), body,
		    sizeof(body)) != 0) {
			return;
		}
		for (size_t i = 0; i + 4 < sizeof(body); i++) {
			size_t j, k;

			if (body[i] != 'c' || body[i + 1] != 'o' ||
			    body[i + 2] != 'm' || body[i + 3] != '.') {
				continue;
			}
			j = i;
			while (j < sizeof(body) && body[j] >= 0x20 &&
			    body[j] <= 0x7e) {
				j++;
			}
			k = j - i;
			if (k >= 8) {
				if (k > (size_t)outn - 1) {
					k = (size_t)outn - 1;
				}
				memcpy(out, body + i, k);
				out[k] = '\0';
			}
			i = j;
		}
	}
}

/*
 * The most recent messages SpringBoard sent, as a small ring.
 *
 * Kept outside op2_sbmm_trace's print budget on purpose. The budget exists to
 * protect the 256 KB ramoops ring, and it runs out after ~40 messages, which
 * is long before SpringBoard blocks. The *last* sends are the only ones that
 * explain the block, so they are recorded on every send and printed later by
 * op2_dump_one_task() right next to the port the thread is parked on.
 *
 * A ring rather than one slot, because a block is a request/reply pair: the
 * message that is never answered is not necessarily the last one sent (a
 * caller can send more before parking). The dump prints the whole ring with
 * each destination resolved to an owner, and the port the thread waits on
 * carries its own name (imq_receiver_name), so the unanswered request is the
 * ring entry whose `loc` equals that name.
 */
#define OP2_SB_RING 8

/*
 * Who owns the port a send is addressed to, captured *at send time*.
 *
 * This is the one moment the answer exists. By the time the task dump runs,
 * the peer that SpringBoard is blocked on is already dead and its IPC space
 * has no task left to name (B133: `owner=[?]`, nothing to scan). Capturing the
 * owner here costs one locked lookup on SpringBoard's own space -- about 80
 * times per boot -- and makes the dump able to say "the request that is being
 * waited on went to [X]".
 *
 * Locking: this runs in SpringBoard's own syscall context holding nothing, so
 * taking its space read-lock is safe. The owner task is referenced under that
 * lock and named after dropping it, because proc_name_kdp() takes proc locks
 * and mixing the two lock orders is how a diagnostic becomes a deadlock.
 */
/*
 * Port -> last known owner name.
 *
 * B157 showed the limit of naming at send time. SpringBoard's parked request
 * goes to a port whose receiver space has no task left in the task list, so
 * op2_name_space_task() can only report <gone>: the corpse had already been
 * reaped. The name did exist earlier -- the port was alive when SpringBoard
 * first obtained a send right to it -- but the ring only holds 8 sends and the
 * last live send to that port is older than that.
 *
 * So remember the owner for every port a send resolved successfully, keyed on
 * the port *pointer*. The pointer is stable for the life of the port; the
 * mach port name is not, because names are reused after deallocation. When a
 * later send to the same port finds no task, report <was:NAME> from here.
 *
 * 24 slots is comfortably more than the number of distinct services
 * SpringBoard sends to in a boot, and a hit refreshes in place so a
 * long-lived correspondent cannot be evicted by a chatty one.
 */
#define OP2_SB_OC 24
static volatile uint64_t op2_sb_oc_port[OP2_SB_OC];
static volatile char     op2_sb_oc_name[OP2_SB_OC][24];
static volatile uint32_t op2_sb_oc_pos;

static void
op2_sb_oc_put(uint64_t portp, const char *nm)
{
	uint32_t i, p;

	if (portp == 0 || nm == NULL || nm[0] == '\0' || nm[0] == '<') {
		return;
	}
	for (i = 0; i < OP2_SB_OC; i++) {
		if (op2_sb_oc_port[i] == portp) {
			strlcpy((char *)op2_sb_oc_name[i], nm,
			    sizeof(op2_sb_oc_name[i]));
			return;
		}
	}
	p = op2_sb_oc_pos;
	if (p >= OP2_SB_OC) {
		p = 0;
	}
	strlcpy((char *)op2_sb_oc_name[p], nm, sizeof(op2_sb_oc_name[p]));
	op2_sb_oc_port[p] = portp;
	op2_sb_oc_pos = (p + 1) % OP2_SB_OC;
}

static const char *
op2_sb_oc_get(uint64_t portp)
{
	uint32_t i;

	for (i = 0; i < OP2_SB_OC; i++) {
		if (op2_sb_oc_port[i] == portp && op2_sb_oc_name[i][0] != '\0') {
			return (const char *)op2_sb_oc_name[i];
		}
	}
	return NULL;
}

static void
op2_sb_capture_dst(uint32_t rmt, char *out, int outn)
{
	extern void proc_name_kdp(task_t t, char *buf, int size);
	extern void op2_name_space_task_extern(ipc_space_t is, char *nm, int n);
	task_t self, owner = TASK_NULL;
	ipc_space_t rcv_space = IS_NULL;
	ipc_entry_t e;
	uint64_t portp = 0;

	out[0] = '\0';
	if (rmt == 0 || rmt == MACH_PORT_NULL) {
		return;
	}
	self = current_task();
	if (self == TASK_NULL) {
		return;
	}
	is_read_lock(self->itk_space);
	e = ipc_entry_lookup(self->itk_space, (mach_port_name_t)rmt);
	if (e != IE_NULL && e->ie_object != IO_NULL) {
		ipc_port_t pp = (ipc_port_t)e->ie_object;

		portp = (uint64_t)(uintptr_t)pp;
		/*
		 * e->ie_object is only an ipc_port when the object really is a
		 * live port. It is not always one: a send-time port pointer can
		 * be stale or recycled, and then every field past ip_object is
		 * arbitrary data rather than a space pointer.
		 *
		 * B181 took a kernel data abort exactly here -- pp->ip_receiver
		 * (offset 0x60) read back as 0xfffffff000000d97, and the next
		 * instruction, pp->ip_receiver->is_task (offset 0x28), faulted
		 * in the unmapped hole below the kernel base. The three
		 * comparisons below are all against constants, so none of them
		 * can reject a garbage value; they simply fall through to the
		 * dereference. Test the object first, the same way
		 * op2_port_report() already does before reading a port.
		 */
		if (!io_active(&pp->ip_object) ||
		    io_otype(&pp->ip_object) != IOT_PORT) {
			strlcpy(out, "<nonport>", outn);
		} else if (pp->ip_receiver == IS_NULL) {
			strlcpy(out, "<dead>", outn);
		} else if (pp->ip_receiver == ipc_space_kernel) {
			strlcpy(out, "<kspace>", outn);
		} else if (pp->ip_receiver == ipc_space_reply) {
			strlcpy(out, "<rspace>", outn);
		} else if (pp->ip_receiver->is_task != TASK_NULL) {
			owner = pp->ip_receiver->is_task;
			task_reference(owner);
		} else {
			/*
			 * is_task is cleared while the owning task is torn
			 * down, but its space is still unique and the task is
			 * still on the task list until it is reaped. Hand the
			 * space out and resolve it after dropping the space
			 * lock, so this never nests the space lock inside
			 * tasks_threads_lock (or the reverse).
			 *
			 * This is the case that made every B15x dump say
			 * dstowner=[]: the peer SpringBoard is waiting on has
			 * already exited by the time the send is traced, so
			 * the name was never recoverable from is_task alone.
			 */
			rcv_space = pp->ip_receiver;
		}
	}
	is_read_unlock(self->itk_space);

	if (owner != TASK_NULL) {
		proc_name_kdp(owner, out, outn);
		task_deallocate(owner);
	} else if (rcv_space != IS_NULL) {
		op2_name_space_task_extern(rcv_space, out, outn);
	}

	/*
	 * A real name refreshes the cache. Anything else -- empty, <dead>,
	 * <gone>, <kspace> -- is upgraded to the last name this port was seen
	 * under, if one was ever recorded. That is what turns an unnameable
	 * destination into "the service that used to own this port".
	 */
	if (out[0] != '\0' && out[0] != '<') {
		op2_sb_oc_put(portp, out);
	} else if (portp != 0) {
		const char *was = op2_sb_oc_get(portp);

		if (was != NULL) {
			snprintf(out, outn, "<was:%s>", was);
		} else if (out[0] == '\0') {
			strlcpy(out, "<gone>", outn);
		}
	}
}

volatile uint32_t op2_sb_ring_rmt[OP2_SB_RING];
volatile uint32_t op2_sb_ring_loc[OP2_SB_RING];
volatile uint32_t op2_sb_ring_id[OP2_SB_RING];
volatile uint32_t op2_sb_ring_sz[OP2_SB_RING];
volatile uint32_t op2_sb_ring_bits[OP2_SB_RING];
volatile char     op2_sb_ring_name[OP2_SB_RING][48];
volatile char     op2_sb_ring_dst[OP2_SB_RING][24];
/*
 * Did this send's destination equal the sender's own bootstrap port?
 *
 * B172 shows SpringBoard sending a 224-byte message to a launchd-owned port
 * and then parking on the *same* reply port after an XPC handshake to a
 * different port. That 224-byte message is almost certainly the bootstrap
 * lookup -- the size is right for an inline 128-byte name_t -- but "almost
 * certainly" is what B164's wrong AttentionAwareness attribution was built
 * on. This flag replaces the inference with a fact, and it costs one pointer
 * compare inside a block that already holds the entry.
 */
volatile uint32_t op2_sb_ring_isboot[OP2_SB_RING];
volatile uint32_t op2_sb_ring_pos;
volatile uint32_t op2_sb_ring_seq;

/*
 * The most recent *request-style* send, kept outside the ring above.
 *
 * B145 showed why the ring alone cannot answer the question it was built for:
 * all 8 surviving entries were loc=0 self-sends to one of SpringBoard's own
 * ports, so the `loc == reply_nm` match that is supposed to identify the
 * unanswered request matched nothing. SpringBoard had stopped sending by the
 * time the first dump ran, so the request whose reply it is still parked on
 * had already been overwritten 90 s earlier.
 *
 * A request is a send that carries a reply port (msgh_local_port != 0). Those
 * are rare -- SpringBoard made ~125 sends in the whole boot -- so keeping only
 * the last one in a dedicated slot means it survives until another request
 * replaces it, however long ago it happened.
 *
 * sendsz is the syscall's own send_size (x2), which is recorded separately
 * from the header's msgh_size on purpose: every ring entry in B145 reported
 * sz=2, which is impossible for a valid mach_msg_header_t. Comparing the two
 * decides whether the header really is malformed or the trace is reading the
 * wrong structure -- and that has to be settled before any fix is built on it.
 */
volatile uint32_t op2_sb_req_rmt;
volatile uint32_t op2_sb_req_loc;
volatile uint32_t op2_sb_req_id;
volatile uint32_t op2_sb_req_sz;
volatile uint32_t op2_sb_req_sendsz;
volatile uint32_t op2_sb_req_seq;
/*
 * Who owned the destination *at send time*.
 *
 * This is the one piece of the request that cannot be recovered later. B150
 * read the message body out of the stuck queue and it turned out to be an XPC
 * message ("CPX@" magic), not a bootstrap lookup, so the service name is not a
 * plain C string in it and the owner task is gone by the time the dump runs.
 * op2_sb_capture_dst() already resolves a port name to its owning task for the
 * ring; doing the same here records the name while it still exists.
 */
volatile char     op2_sb_req_dst[24];
/*
 * Why the destination resolved the way it did, and the port object itself.
 *
 * B151 recorded only the owner name and got an empty string. That is not the
 * same as "no entry": op2_sb_capture_dst() leaves the buffer empty when the
 * entry lookup finds an entry whose ie_object is IO_NULL, which in Mach means
 * a **dead name** -- the send right outlived the receive right. The send to it
 * fails with MACH_SEND_INVALID_DEST, which is why SpringBoard's messages_sent
 * counter is frozen while its receive counter keeps climbing.
 *
 * The name alone cannot express that, so record the status explicitly, and
 * keep the port pointer for the live case (st==1) so the dump can report the
 * peer's queue without going back through a name that may since be recycled.
 *
 *   0 = not recorded        1 = live port (pointer valid)
 *   2 = no such name        3 = dead name (ie_object == IO_NULL)
 *   4 = dead port (ip_receiver == IS_NULL)
 */
volatile uint32_t op2_sb_req_status;
volatile uint64_t op2_sb_req_dstp;

/*
 * Reply port -> destination map.
 *
 * Both of the structures above answer the wrong question, and three boots
 * proved it in three different ways:
 *
 *   B163  the parked reply port was not in the 8-slot ring at all.
 *   B164  it was -- by luck, loc == nm -- and the entry named a real
 *         dependency. That made the "last request" slot look reliable.
 *   B165  it was not. SpringBoard kept doing notifyd round-trips after
 *         parking, so the single slot held a healthy notifyd call (live
 *         peer, queue drained) and the parked port nm=4099 was never
 *         named by anything.
 *
 * What is actually needed is "the request that used *this* reply port", and
 * that request can be arbitrarily old. So index by the reply port name
 * itself: direct-mapped, no eviction policy, one index to look up. A repeat
 * loc overwrites itself (the common case, one reply port per outstanding
 * call); two locs colliding just lose the older entry, and 64 slots against
 * roughly ten live reply ports makes that rare. op2_rp_coll counts it, so a
 * MISS can be distinguished from eviction without guessing.
 *
 * Deliberately does NOT store the destination port pointer. The ring and the
 * request slot both keep one, but they are read within seconds of the send;
 * a map entry can be minutes old, and by then the port may have been
 * destroyed and its zone slot reused. op2_kva_ok() checks the address range,
 * not the object, so dereferencing it later is a use-after-free waiting for a
 * teardown. The owner *name* resolved at send time is the durable fact, and
 * it is the one that answers the question.
 */
#define OP2_RPMAP 64
/* Must match OP2_RPMAP in op2_probe.c, which indexes it. */
volatile uint32_t op2_rp_loc[OP2_RPMAP];
volatile uint32_t op2_rp_id[OP2_RPMAP];
volatile uint32_t op2_rp_status[OP2_RPMAP];
volatile uint32_t op2_rp_seq[OP2_RPMAP];
volatile char     op2_rp_dst[OP2_RPMAP][24];
volatile char     op2_rp_body[OP2_RPMAP][48];
/*
 * Destination state sampled at send time.
 *
 * B166 printed the parked request's destination as
 * `is=0xfffffff05b46aaa0 owner=[?] sp=NOTASK q=1/6 nm=0` -- and the same
 * address appeared in the same dump as a *live port object* belonging to
 * launchd. An address cannot be both an ipc_space and an ipc_port, so one of
 * those two reads was of freed memory. That is the whole reason these exist:
 * everything below is copied out while the entry is still looked up and the
 * object is still referenced by it, and the dump never dereferences the port
 * again.
 *
 * The point of interest is IE_BITS_TYPE(ie_bits), which says what kind of
 * right SpringBoard held: SEND, SEND_ONCE, or DEAD_NAME. Those three have
 * completely different meanings for "why is there no reply", and the port
 * pointer alone cannot distinguish them.
 */
volatile uint32_t op2_rp_bits[OP2_RPMAP];
volatile uint32_t op2_rp_sor[OP2_RPMAP];
volatile uint32_t op2_rp_ms[OP2_RPMAP];
volatile uint32_t op2_rp_q[OP2_RPMAP];
volatile uint32_t op2_rp_ql[OP2_RPMAP];
volatile uint32_t op2_rp_rnm[OP2_RPMAP];
/*
 * The destination port *object* at send time, kept alongside rnm.
 *
 * rnm alone cannot name the destination of a blocked call: when a service's
 * receive right is released the port goes to limbo and ip_receiver_name is
 * cleared (ipc_port.c:610), so the most interesting case reads `rnm=0`. The
 * address still identifies the port, and the bootstrap hook keys its
 * name table on it, so the two together can name a port that has no name.
 *
 * Used as a key only -- never dereferenced at dump time, which is the rule
 * B166 forced.
 */
volatile uint64_t op2_rp_dstp[OP2_RPMAP];
volatile uint32_t op2_rp_total;
volatile uint32_t op2_rp_coll;

/*
 * Bootstrap protocol hook: name the port, not the message.
 *
 * Everything above is indexed by a port *number*, and port numbers are
 * per-task integers, so `nm=3079` is not an answer to "which service is
 * nobody claiming". B164 tried to answer it by scanning the message body for
 * a `com.` string and got `com.apple.AttentionAwareness` -- which was padding
 * on an unrelated message, and cost a whole boot (B165) to disprove.
 *
 * The name is genuinely available, just somewhere else. libxpc's
 * `xpc_connection_create_mach_service` does exactly two things in order, on
 * one thread:
 *
 *   1. `bootstrap_look_up*` to the task's bootstrap port, with the service
 *      name inline in the request body as a MIG string;
 *   2. a handshake -- msgh_id 0x77303074 ("w00t"), 68 bytes -- to the port
 *      the lookup returned.
 *
 * So step 1 yields the name and step 2 identifies the port object. Recording
 * the port's `imq_receiver_name` at step 2 joins them, and that number is the
 * same one `op2_port_report` and OP2 RPMAP print. That is the link the last
 * five boots could not make.
 *
 * Identification of step 1 does not guess at MIG routine ids. A message is a
 * bootstrap request iff its destination port object is literally
 * `task->itk_bootstrap` -- the same pointer `task_set_bootstrap_port` stored,
 * no heuristic about qlimit or traffic volume.
 *
 * Attribution is deliberately strict: a name is bound to a port only at the
 * handshake, never at an arbitrary send. A thread that looks up a name and
 * then talks to notifyd before connecting would otherwise label notifyd's
 * port with the service name. The cost of strictness is that a port reached
 * without a lookup stays unnamed, which is reported (op2_bs_unres) rather
 * than papered over.
 */
#define OP2_BSMAP   128         /* nm -> service name slots */
#define OP2_BSN     64          /* service name length */
#define OP2_BSPEND  24          /* per-thread "last lookup" slots */
#define OP2_BSRING  96          /* last N distinct lookups, see op2_bs_ring_* */
#define OP2_BSPORT  48          /* port object -> service name slots */
#define OP2_BS_ID   0x77303074  /* libxpc handshake msgh_id */

struct op2_bs_pend {
	uintptr_t th;           /* owner thread; 0 = unused */
	uint32_t  used;         /* this lookup has been consumed */
	uint32_t  rseq;         /* ring sequence this lookup occupies */
	char      name[OP2_BSN];
};

static struct op2_bs_pend op2_bs_pend[OP2_BSPEND];

/*
 * The last OP2_BSRING bootstrap lookups.
 *
 * B170 printed the *first* 200 events and the budget ran out at log line 925,
 * while SpringBoard's task dump does not start until line 1650. Every lookup
 * SpringBoard made -- the only ones that matter, because SpringBoard is the
 * thread that parks -- was therefore invisible, and the log looked like
 * SpringBoard never looked anything up at all. Same trap as the send ring:
 * the messages that explain a block are the last ones, so keep the tail and
 * print it at dump time instead of streaming the head.
 *
 * nm is filled in later, at the handshake, which is the only point where the
 * port number is known. rseq guards that write: if the ring slot has since
 * been reused, the nm is dropped rather than written onto a newer entry.
 *
 * Deduplicated against the newest entry, because B171 showed a 32-slot ring
 * is not enough: three pids retrying `com.apple.audio.AudioSession` filled 66
 * of the 32 slots at the t=60 sample and had pushed SpringBoard out entirely
 * by t=240. A retry loop is one fact, not sixty-six, so a repeat of the same
 * (pid, name) increments a counter instead of taking a slot.
 */
volatile uint32_t op2_bs_ring_pid[OP2_BSRING];
volatile uint32_t op2_bs_ring_loc[OP2_BSRING];
volatile uint32_t op2_bs_ring_id[OP2_BSRING];
volatile uint32_t op2_bs_ring_nm[OP2_BSRING];
volatile uint32_t op2_bs_ring_seq[OP2_BSRING];
volatile uint32_t op2_bs_ring_rep[OP2_BSRING];
volatile char     op2_bs_ring_name[OP2_BSRING][OP2_BSN];
volatile uint32_t op2_bs_ring_pos;
volatile uint32_t op2_bs_ring_gen;

volatile uint32_t op2_bs_nm_key[OP2_BSMAP];
volatile uint32_t op2_bs_nm_pid[OP2_BSMAP];
volatile char     op2_bs_nm_name[OP2_BSMAP][OP2_BSN];

/*
 * Port *object* -> service name.
 *
 * The nm table cannot help the case that matters. When a service's receive
 * right is released the port goes to limbo -- ipc_port.c:608-612, "make port
 * be in limbo" -- which clears ip_receiver_name and ip_mscount but leaves
 * ip_receiver valid. Such a port has no name to look up, ever again: B170's
 * parked request reads exactly that, `st=1 rnm=0 ms=0`. ipc_kmsg.c:692 calls
 * the same state "in-transit".
 *
 * The name is still knowable, just not from the port. It is recorded here at
 * the handshake, keyed by the object's address, so a later dump can name a
 * port that has since lost its name. The pointer is only used as a key -- it
 * is never dereferenced, so a recycled address costs a wrong label on one
 * line, not a fault.
 */
volatile uint64_t op2_bs_port_ptr[OP2_BSPORT];
volatile char     op2_bs_port_name[OP2_BSPORT][OP2_BSN];

/*
 * Reply port -> the service name looked up on it.
 *
 * This is the join that names the parked call. libxpc looks a service up and
 * then connects on the *same* reply port, so when SpringBoard parks waiting
 * for a reply on port N, the name it looked up on port N is the service it is
 * waiting for. B172 shows exactly that shape: one send on loc=3843 to a
 * launchd-owned port, then the parked send on loc=3843 to a port that is in
 * limbo.
 *
 * Keyed by the reply port name because that is the only identifier the parked
 * thread and the lookup share -- the destination port number differs (that is
 * the whole point of a lookup) and the destination object has lost its name
 * by the time anyone asks.
 */
#define OP2_BSLOC   64
volatile uint32_t op2_bs_loc_key[OP2_BSLOC];
volatile uint32_t op2_bs_loc_pid[OP2_BSLOC];
volatile char     op2_bs_loc_name[OP2_BSLOC][OP2_BSN];

/*
 * SpringBoard's bootstrap lookups, kept separately and never evicted.
 *
 * B173 proved the hook sees SpringBoard: its send ring entry carries `BOOT`,
 * meaning that send's destination was literally `task->itk_bootstrap`. But
 * the record still did not survive, because ~2100 lookups a boot wrap both
 * the 96-entry ring and the 64-slot loc table -- SpringBoard looks up early
 * and everything after it overwrites the evidence.
 *
 * So the subset that matters gets its own storage, exactly as backboardd's
 * image list does. This is not a heuristic about which lookups are
 * interesting: SpringBoard is the process that parks, so its lookups are the
 * only ones that can name the call it parks on.
 */
#define OP2_BSSB    16
volatile uint32_t op2_bs_sb_pid[OP2_BSSB];
volatile uint32_t op2_bs_sb_loc[OP2_BSSB];
volatile uint32_t op2_bs_sb_sz[OP2_BSSB];
volatile uint32_t op2_bs_sb_seq[OP2_BSSB];
volatile char     op2_bs_sb_name[OP2_BSSB][OP2_BSN];
volatile uint32_t op2_bs_sb_pos;
volatile uint32_t op2_bs_sb_gen;
volatile uint32_t op2_bs_sb_total;

volatile uint32_t op2_bs_lookups;  /* requests seen on itk_bootstrap */
volatile uint32_t op2_bs_hand;     /* handshakes seen */
volatile uint32_t op2_bs_attrib;   /* nm -> name bindings made */
volatile uint32_t op2_bs_unres;    /* handshakes with no name to bind */
volatile uint32_t op2_bs_limbo;    /* handshakes to an unnamed port */
volatile uint32_t op2_bs_pbind;    /* port object -> name bindings */

/*
 * Print budget for the streaming lines. Deliberately small now that the ring
 * above carries the durable record: the streaming copy exists to show the
 * early boot in order, and it must not crowd out the ring.
 */
static int op2_bs_left = 60;

static void
op2_bs_trace(struct arm_saved_state * regs)
{
	extern int proc_selfpid(void);
	struct {
		uint32_t bits, size, remote, local;
		uint32_t voucher;
		int32_t id;
	} h;
	task_t self;
	ipc_port_t boot;
	ipc_entry_t e;
	uintptr_t th;
	struct op2_bs_pend *pd;
	char name[OP2_BSN];
	uint64_t dport = 0;
	uint32_t dnm = 0;
	uint32_t pid;
	int is_boot = 0, live = 0;

	if (__improbable((saved_state64(regs)->x[1] & 0x1) == 0)) {
		return;
	}
	if (__improbable(copyin((user_addr_t)saved_state64(regs)->x[0], &h,
	    sizeof(h)) != 0)) {
		return;
	}
	if (h.remote == 0) {
		return;
	}
	self = current_task();
	if (self == TASK_NULL) {
		return;
	}
	boot = self->itk_bootstrap;
	if (boot == IP_NULL) {
		/* Before launchd hands us a bootstrap port: nothing to hook. */
		return;
	}

	/*
	 * Everything is copied out under the space lock. `pp` must not escape
	 * it: the entry is the only thing referencing the port here, so a
	 * later dereference is the same use-after-free that made B166 print
	 * one address as both an ipc_space and an ipc_port.
	 */
	is_read_lock(self->itk_space);
	e = ipc_entry_lookup(self->itk_space, (mach_port_name_t)h.remote);
	if (e != IE_NULL && e->ie_object != IO_NULL) {
		ipc_port_t p = (ipc_port_t)e->ie_object;

		if (p == boot) {
			is_boot = 1;
		} else {
			dport = (uint64_t)(uintptr_t)p;
			if (p->ip_receiver != IS_NULL) {
				dnm = p->ip_messages.imq_receiver_name;
				live = 1;
			}
		}
	}
	is_read_unlock(self->itk_space);

	th = (uintptr_t)current_thread();
	pd = &op2_bs_pend[(th >> 6) % OP2_BSPEND];
	if (pd->th != th) {
		/* Fresh thread, or a recycled pointer: drop stale state. */
		pd->th = th;
		pd->used = 1;
		pd->rseq = 0;
		pd->name[0] = '\0';
	}

	if (is_boot) {
		uint32_t ri;
		uint32_t gen;
		int repeat = 0;

		op2_bs_lookups++;
		op2_sb_capture_name((user_addr_t)saved_state64(regs)->x[0],
		    name, sizeof(name));
		pid = (uint32_t)proc_selfpid();
		/*
		 * Collapse a retry loop into one slot. The pending name still
		 * has to be armed below, so only the slot allocation is
		 * skipped here.
		 */
		if (op2_bs_ring_pos > 0) {
			uint32_t last = (op2_bs_ring_pos - 1) % OP2_BSRING;

			if (op2_bs_ring_pid[last] == pid &&
			    strcmp((const char *)op2_bs_ring_name[last],
			    name) == 0) {
				op2_bs_ring_rep[last]++;
				op2_bs_ring_loc[last] = h.local;
				gen = op2_bs_ring_seq[last];
				repeat = 1;
			}
		}
		if (!repeat) {
			/*
			 * Record unconditionally, before any budget: the ring
			 * is the record and a gap in it is worse than a
			 * missing print.
			 */
			ri = op2_bs_ring_pos % OP2_BSRING;
			gen = ++op2_bs_ring_gen;
			op2_bs_ring_pid[ri] = pid;
			op2_bs_ring_loc[ri] = h.local;
			op2_bs_ring_id[ri] = (uint32_t)h.id;
			op2_bs_ring_nm[ri] = 0;
			op2_bs_ring_rep[ri] = 1;
			strlcpy((char *)op2_bs_ring_name[ri], name, OP2_BSN);
			/* Publish the slot last, keyed by gen. */
			op2_bs_ring_seq[ri] = gen;
			op2_bs_ring_pos = ri + 1;
		}

		if (name[0] != '\0') {
			uint32_t lk = h.local % OP2_BSLOC;

			strlcpy(pd->name, name, sizeof(pd->name));
			pd->used = 0;
			pd->rseq = gen;
			/*
			 * Remember it against the reply port too, so the dump
			 * can name the service a thread is parked on without
			 * needing the destination to still have a name.
			 */
			if (h.local != 0) {
				op2_bs_loc_pid[lk] = pid;
				strlcpy((char *)op2_bs_loc_name[lk], name,
				    OP2_BSN);
				op2_bs_loc_key[lk] = h.local;  /* key last */
			}
			{
				extern void proc_selfname(char * buf, int size);
				char cbuf[32] = {0};

				proc_selfname(cbuf, sizeof(cbuf));
				if (strcmp(cbuf, "SpringBoard") == 0) {
					uint32_t si = op2_bs_sb_pos %
					    OP2_BSSB;

					op2_bs_sb_total++;
					op2_bs_sb_pid[si] = pid;
					op2_bs_sb_loc[si] = h.local;
					op2_bs_sb_sz[si] = h.size;
					strlcpy((char *)op2_bs_sb_name[si],
					    name, OP2_BSN);
					op2_bs_sb_seq[si] = ++op2_bs_sb_gen;
					op2_bs_sb_pos = si + 1;
				}
			}
			if (op2_bs_left > 0) {
				op2_bs_left--;
				kprintf("OP2 BSTRAP: pid=%u id=0x%x loc=%u "
				    "sz=%u name=%s [%d]\n", pid,
				    (uint32_t)h.id, h.local, h.size, name,
				    op2_bs_left);
			}
		} else {
			/*
			 * A lookup we could not parse must invalidate the
			 * pending name, not leave the previous one armed: the
			 * handshake that follows would otherwise be bound to
			 * whichever service this thread looked up last.
			 */
			pd->name[0] = '\0';
			pd->used = 1;
			pd->rseq = 0;
		}
		return;
	}

	if ((uint32_t)h.id != OP2_BS_ID) {
		return;
	}
	op2_bs_hand++;
	/*
	 * Re-check the owner: on two CPUs another thread can hash to this
	 * slot between the test above and here. Binding a stranger's name to
	 * our port is precisely the class of confident wrong answer this
	 * probe exists to avoid, so an unexpected owner loses the name
	 * instead of borrowing one.
	 */
	if (pd->th != th || pd->used || pd->name[0] == '\0') {
		op2_bs_unres++;
		return;
	}
	pd->used = 1;
	pid = (uint32_t)proc_selfpid();

	/*
	 * Bind by object identity first: this survives the port losing its
	 * name, which is the whole limbo case.
	 */
	if (dport != 0) {
		uint32_t pk = (uint32_t)((dport >> 4) % OP2_BSPORT);

		strlcpy((char *)op2_bs_port_name[pk], pd->name, OP2_BSN);
		op2_bs_port_ptr[pk] = dport;   /* publish the key last */
		op2_bs_pbind++;
	}

	/* Backfill the ring entry so the lookup and its port sit together. */
	if (pd->rseq != 0) {
		int s;

		for (s = 0; s < OP2_BSRING; s++) {
			if (op2_bs_ring_seq[s] == pd->rseq) {
				op2_bs_ring_nm[s] = dnm;
				break;
			}
		}
	}

	if (dnm != 0) {
		uint32_t k = dnm % OP2_BSMAP;

		if (op2_bs_nm_key[k] != dnm ||
		    strcmp((const char *)op2_bs_nm_name[k], pd->name) != 0) {
			op2_bs_nm_pid[k] = pid;
			strlcpy((char *)op2_bs_nm_name[k], pd->name, OP2_BSN);
			/* Publish the key last: readers gate on it. */
			op2_bs_nm_key[k] = dnm;
			op2_bs_attrib++;
			if (op2_bs_left > 0) {
				op2_bs_left--;
				kprintf("OP2 BSNAME: nm=%u pid=%u name=%s "
				    "[%d]\n", dnm, pid, pd->name,
				    op2_bs_left);
			}
		}
	} else {
		/*
		 * No name on the port: it is in limbo (or never had a receive
		 * right). The name is still known from the lookup, so say so
		 * -- this is the line that names a service nobody can reach.
		 */
		op2_bs_limbo++;
		if (op2_bs_left > 0) {
			op2_bs_left--;
			kprintf("OP2 BSLIMBO: pid=%u port=0x%llx loc=%u "
			    "live=%d name=%s [%d]\n", pid,
			    (unsigned long long)dport, h.local, live,
			    pd->name, op2_bs_left);
		}
	}
}

static void
op2_sbmm_trace(struct arm_saved_state * regs)
{
	extern int proc_selfpid(void);
	extern void proc_selfname(char * buf, int size);
	struct {
		uint32_t bits, size, remote, local;
		uint32_t voucher;
		int32_t id;
	} h;
	char comm[32] = {0};

	if (__improbable(op2_sbmm_calls <= 0)) {
		return;
	}
	proc_selfname(comm, sizeof(comm));
	if (strcmp(comm, "SpringBoard") != 0) {
		return;
	}
	/* Only a send carries a meaningful destination port. */
	if ((saved_state64(regs)->x[1] & 0x1) == 0) {
		return;
	}
	if (copyin((user_addr_t)saved_state64(regs)->x[0], &h,
	    sizeof(h)) != 0) {
		return;
	}
	/* Record before the budget check: see the comment on op2_sb_ring_* */
	{
		uint32_t p = op2_sb_ring_pos;

		if (p >= OP2_SB_RING) {
			p = 0;
		}
		op2_sb_ring_rmt[p] = h.remote;
		op2_sb_ring_loc[p] = h.local;
		op2_sb_ring_id[p] = (uint32_t)h.id;
		op2_sb_ring_sz[p] = h.size;
		op2_sb_ring_bits[p] = h.bits;
		op2_sb_ring_name[p][0] = '\0';
		op2_sb_capture_name((user_addr_t)saved_state64(regs)->x[0],
		    (char *)op2_sb_ring_name[p],
		    (int)sizeof(op2_sb_ring_name[p]));
		op2_sb_ring_dst[p][0] = '\0';
		op2_sb_capture_dst(h.remote, (char *)op2_sb_ring_dst[p],
		    (int)sizeof(op2_sb_ring_dst[p]));
		op2_sb_ring_isboot[p] = 0;
		{
			task_t self0 = current_task();
			ipc_entry_t e0;

			if (self0 != TASK_NULL && self0->itk_bootstrap != IP_NULL) {
				is_read_lock(self0->itk_space);
				e0 = ipc_entry_lookup(self0->itk_space,
				    (mach_port_name_t)h.remote);
				if (e0 != IE_NULL && e0->ie_object != IO_NULL &&
				    (ipc_port_t)e0->ie_object ==
				    self0->itk_bootstrap) {
					op2_sb_ring_isboot[p] = 1;
				}
				is_read_unlock(self0->itk_space);
			}
		}
		op2_sb_ring_pos = (p + 1) % OP2_SB_RING;
		op2_sb_ring_seq++;
	}
	/*
	 * A reply port in the header means this send expects an answer, which
	 * makes it a candidate for the request SpringBoard is parked on. See
	 * the comment on op2_sb_req_* for why this lives outside the ring.
	 */
	if (h.local != 0) {
		uint32_t rk = h.local % OP2_RPMAP;

		op2_sb_req_rmt = h.remote;
		op2_sb_req_loc = h.local;
		op2_sb_req_id = (uint32_t)h.id;
		op2_sb_req_sz = h.size;
		op2_sb_req_sendsz = (uint32_t)saved_state64(regs)->x[2];
		op2_sb_req_dst[0] = '\0';
		op2_sb_capture_dst(h.remote, (char *)op2_sb_req_dst,
		    (int)sizeof(op2_sb_req_dst));
		op2_sb_req_status = 0;
		op2_sb_req_dstp = 0;
		op2_rp_bits[rk] = 0;
		op2_rp_sor[rk] = 0;
		op2_rp_ms[rk] = 0;
		op2_rp_q[rk] = 0;
		op2_rp_ql[rk] = 0;
		op2_rp_rnm[rk] = 0;
		{
			task_t self = current_task();

			if (self != TASK_NULL) {
				ipc_entry_t e;

				is_read_lock(self->itk_space);
				e = ipc_entry_lookup(self->itk_space,
				    (mach_port_name_t)h.remote);
				if (e == IE_NULL) {
					op2_sb_req_status = 2;
				} else if (e->ie_object == IO_NULL) {
					op2_sb_req_status = 3;
				} else {
					ipc_port_t pp = (ipc_port_t)e->ie_object;

					op2_sb_req_dstp =
					    (uint64_t)(uintptr_t)pp;
					op2_sb_req_status =
					    (pp->ip_receiver == IS_NULL) ? 4 : 1;
					/*
					 * Sample the destination now, while
					 * the entry still references it.
					 * Nothing here is safe to read
					 * later: by dump time the name
					 * may have been recycled and the
					 * port freed, which is exactly the
					 * ambiguity B166 hit.
					 */
					op2_rp_bits[rk] =
					    (uint32_t)IE_BITS_TYPE(e->ie_bits);
					op2_rp_sor[rk] = pp->ip_sorights;
					op2_rp_ms[rk] = pp->ip_mscount;
					op2_rp_q[rk] =
					    pp->ip_messages.imq_msgcount;
					op2_rp_ql[rk] =
					    pp->ip_messages.imq_qlimit;
					op2_rp_rnm[rk] =
					    pp->ip_messages.imq_receiver_name;
				}
				is_read_unlock(self->itk_space);
			}
		}
		op2_sb_req_seq++;
		/*
		 * Mirror it into the reply-port map. Everything here was just
		 * resolved, so this costs one index and two copies -- and it
		 * survives the send that replaces op2_sb_req_*, which is the
		 * whole reason it exists.
		 */
		{
			uint32_t k = rk;

			if (op2_rp_loc[k] != 0 && op2_rp_loc[k] != h.local) {
				op2_rp_coll++;
			}
			op2_rp_id[k] = (uint32_t)h.id;
			op2_rp_status[k] = op2_sb_req_status;
			op2_rp_seq[k] = op2_sb_req_seq;
			op2_rp_dstp[k] = op2_sb_req_dstp;
			strlcpy((char *)op2_rp_dst[k],
			    (const char *)op2_sb_req_dst,
			    sizeof(op2_rp_dst[k]));
			op2_sb_capture_name(
			    (user_addr_t)saved_state64(regs)->x[0],
			    (char *)op2_rp_body[k],
			    (int)sizeof(op2_rp_body[k]));
			/*
			 * Store loc last: the dump treats a non-zero loc as
			 * "this slot is populated", so setting it first would
			 * publish a half-written entry to a concurrent dump.
			 */
			op2_rp_loc[k] = h.local;
			op2_rp_total++;
		}
	}
	op2_sbmm_calls--;
	if (op2_sbmm_left > 0) {
		op2_sbmm_left--;
		kprintf("OP2 SBMSG: bits=0x%x rmt=%u loc=%u sz=%u id=0x%x "
		    "[%d]\n", h.bits, h.remote, h.local, h.size, h.id,
		    op2_sbmm_left);
	}
	op2_sbmm_strings((user_addr_t)saved_state64(regs)->x[0]);
}

void
syscall_trace(
	struct arm_saved_state * regs)
{
#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
	static int op2_trace_announced = 0;
	static int trace_syscalls = -1;
	if (__improbable(!op2_trace_announced)) {
		op2_trace_announced = 1;
		kprintf("OP2 TRACE: syscall_trace live\n");
	}
	/*
	 * Set once launchd opens /System/Library/NanoLaunchDaemons, which is the
	 * last thing it does before going quiet. From there on its Mach traffic is
	 * worth seeing: if xpcproxy is parked on its reply port, the question
	 * becomes whether launchd ever received the request and replied, and only
	 * launchd's own mach_msg calls can answer that.
	 */
	static int op2_launchd_late = 0;
	if (__improbable(trace_syscalls == -1)) {
		trace_syscalls = 0;
		PE_parse_boot_argn("trace_syscalls", &trace_syscalls, sizeof(trace_syscalls));
	}
	{
		int64_t sys = (int64_t)saved_state64(regs)->x[16];
		if (__improbable(sys == 244 || sys == 59)) {
			user_addr_t upath = (sys == 244) ?
			    (user_addr_t)saved_state64(regs)->x[1] :
			    (user_addr_t)saved_state64(regs)->x[0];
			char pbuf[64] = {0};
			vm_size_t len = 0;
			if (copyinstr(upath, pbuf, sizeof(pbuf) - 1, &len) == 0) {
				op2_spawn_ring_record(pbuf);
			}
		}
		/*
		 * Deliberately outside the trace_syscalls gate below: that
		 * boot-arg is not in the cmdline any more (it did not fit),
		 * which is why B116 has zero p= lines and no userland text
		 * at all. These two hooks key off the syscall number first,
		 * so they cost two compares per syscall.
		 */
		if (__improbable(sys == 4 || sys == 133)) {
			op2_ulog_relay(regs, sys);
		} else if (__improbable(sys == -31)) {
			/*
			 * B118 flashed an image that provably contains the
			 * SBMSG format string and produced not one line,
			 * while B117 produced 37 from the same hook. So the
			 * question is no longer "what is SpringBoard doing"
			 * but "is this path even entered, and under which
			 * comm". Announce the first entry, then name the
			 * first few senders.
			 */
			static int op2_mmany_left = 6;
			if (__improbable(op2_mmany_left > 0)) {
				extern void proc_selfname(char * buf, int size);
				char c2[32] = {0};
				proc_selfname(c2, sizeof(c2));
				op2_mmany_left--;
				kprintf("OP2 MMANY: [%s] opt=0x%llx\n", c2,
				    (unsigned long long)saved_state64(regs)->x[1]);
			}
			op2_sbmm_trace(regs);
			/*
			 * Not gated on comm: the unclaimed port is launchd's,
			 * and the client that got stuck on it is not
			 * necessarily SpringBoard. Keying on the syscall
			 * number and the task's own bootstrap port keeps this
			 * to a handful of compares for everyone else.
			 */
			op2_bs_trace(regs);
		}
	}
	if (__improbable(trace_syscalls > 0)) {
		int64_t sys = (int64_t)saved_state64(regs)->x[16];
		extern int proc_selfpid(void);
		extern void proc_selfname(char * buf, int size);
		int pid = proc_selfpid();
		char comm[32] = {0};
		proc_selfname(comm, sizeof(comm));

		if (sys == 244) { /* posix_spawn */
			char pbuf[64] = {0};
			vm_size_t len = 0;
			copyinstr((user_addr_t)saved_state64(regs)->x[1], pbuf, sizeof(pbuf) - 1, &len);
			kprintf("p=%d[%s] spawn: '%s'\n", pid, comm, pbuf);
			/*
			 * Arm the late trace at the spawn, not at the
			 * NanoLaunchDaemons open. B71 showed launchd's last
			 * mach_msg comes *before* this spawn and the
			 * NanoLaunchDaemons probe comes after it, so arming on
			 * the latter starts the trace too late to see the
			 * handoff it is meant to observe.
			 */
			if (pid == 1 && !op2_launchd_late &&
			    strnstr(pbuf, "xpcproxy", sizeof(pbuf)) != NULL) {
				op2_launchd_late = 1;
			}
		} else if (sys == 59) { /* execve */
			char pbuf[64] = {0};
			vm_size_t len = 0;
			copyinstr((user_addr_t)saved_state64(regs)->x[0], pbuf, sizeof(pbuf) - 1, &len);
			kprintf("p=%d[%s] execve: '%s'\n", pid, comm, pbuf);
		} else if (sys == 1 || sys == 521 || sys == 520) { /* exit, abort_with_payload, terminate_with_payload */
			kprintf("p=%d[%s] exit/abort (sys %lld, arg0=%llu) lr=0x%llx\n", pid, comm, sys,
			        (unsigned long long)saved_state64(regs)->x[0],
			        (unsigned long long)saved_state64(regs)->lr);
		} else if (sys == 37) { /* kill(pid, sig) */
			kprintf("p=%d[%s] kill(target=%lld, sig=%lld) lr=0x%llx\n", pid, comm,
			        (long long)saved_state64(regs)->x[0],
			        (long long)saved_state64(regs)->x[1],
			        (unsigned long long)saved_state64(regs)->lr);
		} else if (sys == 328) { /* __pthread_kill(thread, sig) */
			long long ksig = (long long)saved_state64(regs)->x[1];
			kprintf("p=%d[%s] pthread_kill(sig=%lld) lr=0x%llx\n", pid, comm,
			        ksig,
			        (unsigned long long)saved_state64(regs)->lr);
			/*
			 * A self-inflicted SIGABRT is the only explanation a daemon
			 * ever gives for giving up: no panic string, no exit
			 * reason, just sig 6. Dump the userspace stack here so the
			 * abort site can be symbolicated against the dyld shared
			 * cache.
			 *
			 * This exists for SpringBoard. It aborts 26 times with an
			 * identical lr each time, while every daemon around it --
			 * accountsd, dmd, backboardd, notifyd, securityd,
			 * cfprefsd -- runs cleanly on the same rootfs. With the
			 * full rootfs now staged, staging is ruled out as the
			 * cause, so we need the actual call chain rather than
			 * another guess.
			 */
			if (ksig == 6) {
				op2_log_user_trap("ABORT_STACK", regs, 0, 0, (uint64_t)ksig);
			}
		} else if (sys == 167) { /* mount */
			char pbuf[64] = {0};
			vm_size_t len = 0;
			copyinstr((user_addr_t)saved_state64(regs)->x[1], pbuf, sizeof(pbuf) - 1, &len);
			kprintf("p=%d[%s] mount: on '%s'\n", pid, comm, pbuf);
		} else if (pid == 1 && (sys == 5 || sys == 398 || sys == 33)) {
			/*
			 * B68 used 41 of the previous 50-probe budget before the
			 * stall, so the cap was about to start hiding launchd
			 * exactly when it went quiet -- which would have looked
			 * like launchd stopping dead. Raised well clear of the
			 * observed rate; the ring drops the oldest lines anyway.
			 */
			static int pid1_file_probes = 0;
			char pbuf[64] = {0};
			vm_size_t len = 0;
			copyinstr((user_addr_t)saved_state64(regs)->x[0],
			    pbuf, sizeof(pbuf) - 1, &len);
			/* Arm the Mach trace before the budget check: the marker
			 * must not be lost just because the probe budget ran out. */
			if (sys == 5 && strnstr(pbuf, "NanoLaunchDaemons",
			    sizeof(pbuf)) != NULL) {
				op2_launchd_late = 1;
			}
			if (pid1_file_probes < 250) {
				pid1_file_probes++;
				kprintf("p=1[launchd] sys %lld '%s'\n", sys, pbuf);
			}
		} else if (op2_launchd_late && pid == 1 && sys == -31) {
			/*
			 * launchd's own mach_msg calls after the last file probe.
			 * A receive shows up as opt with MACH_RCV_MSG (0x2) and the
			 * header's msgh_id naming the request; a reply shows as
			 * MACH_SEND_MSG (0x1) with msgh_remote_port set. If launchd
			 * never logs a send after xpcproxy's request arrives, it
			 * never replied.
			 */
			static int msg_budget = 30;
			if (msg_budget > 0) {
				struct {
					uint32_t bits, size, remote, local;
					uint32_t voucher;
					int32_t id;
				} h;
				if (copyin((user_addr_t)saved_state64(regs)->x[0],
				    &h, sizeof(h)) == 0) {
					msg_budget--;
					kprintf("p=1[launchd] mach_msg opt=0x%llx id=0x%x rmt=%u loc=%u sz=%u\n",
					    (unsigned long long)saved_state64(regs)->x[1],
					    h.id, h.remote, h.local, h.size);
				}
			}
		} else if (pid == 1 && sys == -31) {
			/*
			 * Unconditional launchd mach_msg trace.
			 *
			 * B70 gated this behind a flag armed by launchd opening
			 * NanoLaunchDaemons, and it produced zero lines -- but a
			 * zero could equally mean "the flag never armed" or
			 * "launchd never traps mach_msg", and those two need
			 * opposite fixes. Trace every launchd mach_msg instead so
			 * the presence of ANY line proves the mechanism works.
			 * 200 lines x ~60 B is 12 KB against a 256 KiB ring.
			 */
			static int msg_all_budget = 40;
			if (msg_all_budget > 0) {
				struct {
					uint32_t bits, size, remote, local;
					uint32_t voucher;
					int32_t id;
				} h;
				if (copyin((user_addr_t)saved_state64(regs)->x[0],
				    &h, sizeof(h)) == 0) {
					msg_all_budget--;
					kprintf("p=1[launchd] MM opt=0x%llx id=0x%x rmt=%u loc=%u sz=%u [%d left]\n",
					    (unsigned long long)saved_state64(regs)->x[1],
					    h.id, h.remote, h.local, h.size,
					    msg_all_budget);
				}
			}
		} else if (pid == 1 && sys == 133) {
			/*
			 * launchd logs to syslog, not the console, so every
			 * complaint it makes about a job it refuses to start goes
			 * to a socket with no syslogd behind it. That is the most
			 * likely reason it starts one of its forty RunAtLoad jobs
			 * and then goes quiet with nothing on the console. Echo
			 * the payload to kprintf so the message becomes visible.
			 */
			static int syslog_budget = 80;
			if (syslog_budget > 0) {
				/*
				 * 384, not 160. B80 reached real userspace and
				 * the launchd messages that matter were cut off
				 * exactly where the useful part starts:
				 * "Could not find and/or execute program
				 * specified by service: 2: No such file or
				 * directory: /S..." -- the path we need was the
				 * part that got truncated.
				 */
				char lb[384];
				size_t n = (size_t)saved_state64(regs)->x[2];

				if (n > sizeof(lb) - 1) {
					n = sizeof(lb) - 1;
				}
				if (n > 0 &&
				    copyin((user_addr_t)saved_state64(regs)->x[1],
				    lb, n) == 0) {
					lb[n] = '\0';
					while (n > 0 && (lb[n - 1] == '\n' ||
					    lb[n - 1] == '\r')) {
						lb[--n] = '\0';
					}
					/*
					 * B74 burned its whole budget on the plist
					 * lint pass and expired exactly at the
					 * xpcproxy spawn, which is where the boot
					 * stops. Everything after that spawn is worth
					 * keeping; before it, keep only complaints,
					 * so the lint noise cannot crowd out the
					 * failure.
					 */
					if (n > 0 && (op2_launchd_late ||
					    strnstr(lb, "Could not", sizeof(lb)) ||
					    strnstr(lb, "failed", sizeof(lb)) ||
					    strnstr(lb, "Unable", sizeof(lb)) ||
					    strnstr(lb, "denied", sizeof(lb)) ||
					    strnstr(lb, "Error", sizeof(lb)) ||
					    strnstr(lb, "error", sizeof(lb)))) {
						syslog_budget--;
						kprintf("p=1[launchd] SYSLOG: %s\n", lb);
					}
				}
			}
		} else if (op2_launchd_late && pid == 1) {
			/*
			 * Everything launchd does after spawning xpcproxy, except
			 * the cases already handled above (file probes and
			 * mach_msg). B71 showed launchd falls silent after the
			 * spawn, so the question is no longer "what is it
			 * waiting on" but "is it looping at all". A repeating
			 * 375/368/410 pattern here means the event loop is
			 * healthy and the message is simply never delivered; a
			 * single entry that never repeats means it blocked on
			 * its first post-spawn call.
			 */
			static int late_budget = 40;
			if (late_budget > 0) {
				late_budget--;
				kprintf("p=1[launchd] LATE sys %lld x0=0x%llx x1=0x%llx [%d]\n",
				    sys,
				    (unsigned long long)saved_state64(regs)->x[0],
				    (unsigned long long)saved_state64(regs)->x[1],
				    late_budget);
			}
		} else if ((sys == 5 || sys == 398 || sys == 33) &&
		    strncmp(comm, "xpcproxy", sizeof("xpcproxy") - 1) == 0) {
			/*
			 * xpcproxy is the trampoline launchd spawns to exec a
			 * service. The current stall is xpcproxy blocked in
			 * mach_msg_trap while launchd idles in kevent_id, so
			 * trace what it touches before it blocks. Bounded
			 * because this shares ramoops with everything else.
			 */
			static int xpcproxy_probes = 0;
			if (xpcproxy_probes < 40) {
				xpcproxy_probes++;
				char pbuf[64] = {0};
				vm_size_t len = 0;
				copyinstr((user_addr_t)saved_state64(regs)->x[0],
				    pbuf, sizeof(pbuf) - 1, &len);
				kprintf("p=%d[xpcproxy] sys %lld '%s'\n",
				    pid, sys, pbuf);
			}
		} else if (trace_syscalls > 1) {
			kprintf("p=%d[%s] sys %lld\n", pid, comm, sys);
		}
	}
#endif
}

static void
sleh_interrupt_handler_prologue(arm_saved_state_t *state, unsigned int type)
{
	uint64_t     is_user = PSR64_IS_USER(get_saved_state_cpsr(state));

	uint64_t pc = is_user ? get_saved_state_pc(state) :
	    VM_KERNEL_UNSLIDE(get_saved_state_pc(state));

	KDBG_RELEASE(MACHDBG_CODE(DBG_MACH_EXCP_INTR, 0) | DBG_FUNC_START,
	    0, pc, is_user, type);

#if CONFIG_TELEMETRY
	if (telemetry_needs_record) {
		telemetry_mark_curthread((boolean_t)is_user, FALSE);
	}
#endif /* CONFIG_TELEMETRY */
}

static void
sleh_interrupt_handler_epilogue(void)
{
#if KPERF
	kperf_interrupt();
#endif /* KPERF */
	KDBG_RELEASE(MACHDBG_CODE(DBG_MACH_EXCP_INTR, 0) | DBG_FUNC_END);
}

void
sleh_invalid_stack(arm_context_t *context, uint32_t esr __unused, vm_offset_t far __unused)
{
	thread_t thread = current_thread();
	vm_offset_t kernel_stack_bottom, sp;

	sp = get_saved_state_sp(&context->ss);
	kernel_stack_bottom = round_page(thread->machine.kstackptr) - KERNEL_STACK_SIZE;

	if ((sp < kernel_stack_bottom) && (sp >= (kernel_stack_bottom - PAGE_SIZE))) {
		panic_with_thread_kernel_state("Invalid kernel stack pointer (probable overflow).", &context->ss);
	}

	panic_with_thread_kernel_state("Invalid kernel stack pointer (probable corruption).", &context->ss);
}
