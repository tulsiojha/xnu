/*
 * Board configuration for vivo Y21L (Qualcomm MSM8916 / Snapdragon 410).
 * Derived from the reference MSM8994 header; all addresses are from vivo.dtb.
 */

#ifndef _PEXPERT_ARM_MSM8916_H
#define _PEXPERT_ARM_MSM8916_H

#ifdef MSM8916
#include "arm64_common.h"
#endif

/* Bare-metal entry in EL1, AArch64 (stock LK performs the TZ SMC switch).
 * No Apple-proprietary system registers on Cortex-A53. */
#define NO_MONITOR 1
#define NO_ECORE 1

#ifndef ASSEMBLER

#define MSM8916_VTIMER_INTID            19      /* arch timer PPI 3 (virt) */
#define MSM8916_PTIMER_INTID            18      /* PPI 2 (phys) */
#define MSM8916_TIMEBASE_FREQ           19200000

/* vivo.dtb: interrupt-controller@b000000, reg = <b000000 1000 b002000 1000> */
#define MSM8916_GICD_BASE               0x0b000000UL
#define MSM8916_GICC_BASE               0x00b002000UL
#define MSM8916_GICC_IAR_OFFSET         0x000c
#define MSM8916_GICC_EOIR_OFFSET        0x0010

/* vivo.dtb: sdhci@07824000 */
#define MSM8916_SDHCI_BASE              0x07824900UL
#define MSM8916_SDHCI_CORE_BASE         0x07824000UL

/* vivo.dtb: cont_splash_mem @0x83000000, 480x854, stride 1920, 32bpp */
#define MSM8916_FB_BASE                 0x83000000UL
#define MSM8916_FB_WIDTH                480
#define MSM8916_FB_HEIGHT               854
#define MSM8916_FB_STRIDE               1920

/* Safe RAM window for the relocated kernel (see docs/00-device-analysis.md). */
#define MSM8916_KERNEL_PHYS_BASE        0x90000000UL
#define MSM8916_KERNEL_MEM_SIZE         0x30000000UL

/* Persistent log buffer (matches shim/vivo.h). */
#define PLATFORM_PANIC_LOG_PADDR        0xbfe00000UL
#define PLATFORM_PANIC_LOG_SIZE         0x00100000UL
#define RAMOOPS_CONSOLE_PADDR           0xbff00000UL
#define RAMOOPS_CONSOLE_SIZE            0x00040000UL

#include <stdint.h>
#include <mach/vm_types.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Reuse Veer's OP2 GIC/timer runtime state: pe_identify_machine.c defines
 * these globals for both board classes, so the existing ADT-based GICv2
 * mapping and timer code work unchanged on MSM8916. */
#define msm8916_gic_dist_base   op2_gic_dist_base
#define msm8916_gic_cpu_base    op2_gic_cpu_base
#define msm8916_vtimer_intid    op2_vtimer_intid

extern vm_offset_t op2_gic_dist_base;
extern vm_offset_t op2_gic_cpu_base;
extern uint32_t    op2_vtimer_intid;

#define msm8916_vtimer_set_decrementer op2_vtimer_set_decrementer
#define msm8916_vtimer_get_decrementer op2_vtimer_get_decrementer
#define msm8916_vtimer_enable          op2_vtimer_enable

void op2_vtimer_set_decrementer(uint32_t dec_value);
uint32_t op2_vtimer_get_decrementer(void);
void op2_vtimer_enable(void);

#ifdef __cplusplus
}
#endif

#endif /* !ASSEMBLER */

#endif /* !_PEXPERT_ARM_MSM8916_H */
