/*
 * OP2GPU8916.cpp - Adreno 306 (a3xx) bring-up for MSM8916 / vivo Y21L.
 *
 *   stage A  power the domain, ungate the clocks, read identity   [done, silicon]
 *   stage B  program VBIF/RBBM/CP, load CP microcode              [this file]
 *   stage C  IOMMU + ringbuffer + CP_ME_INIT + a submission        [not yet]
 *
 * Sequence and register choices, and where each comes from
 * -------------------------------------------------------
 * 1. GCC oxili page (0x01859000). The GPU's power domain and all three of its
 *    branch clocks live in GCC on this SoC, at byte offsets that mainline
 *    drivers/clk/qcom/gcc-msm8916.c states outright:
 *
 *        oxili_gdsc           .gdscr      = 0x5901c
 *        gcc_oxili_gfx3d_clk  .enable_reg = 0x59020   (core)
 *        gcc_oxili_gmem_clk   .enable_reg = 0x59024   (GMEM, unused: sysmem)
 *        gcc_oxili_ahb_clk    .enable_reg = 0x59028   (register access)
 *        gfx3d_clk_src        .cmd_rcgr   = 0x59000   (rate: GPLL0_AUX etc.)
 *
 *    and vivo.dtb names the same domain as qcom,gdsc@185901c with
 *    regulator-name "gdsc_oxili_gx" -- GCC 0x1800000 + 0x5901c. Two
 *    independent sources agreeing is why this file may write that register.
 *
 * 2. GDSCR semantics (drivers/clk/qcom/gdsc.c): bit 0 = SW_COLLAPSE, clear it
 *    to power up; bit 31 = PWR_ON, poll it. A collapsed domain never sets
 *    PWR_ON, so a failure here is a clean timeout, not a bus stall.
 *
 * 3. Only after PWR_ON do we read the GPU. That ordering is not cosmetic: a
 *    read of a core-clocked block whose clock is off stalls the AHB, and on
 *    MSM8994 that class of write cost a whole SoC reset (docs/08 §"what
 *    killed the A430 first"). The read is what proves the block is alive, so
 *    it has to be the last thing, behind two verifiable preconditions.
 *
 * 4. The GPU's own registers are taken from Mesa's freedreno register
 *    database, whose offsets are in DWORDS (freedreno's OUT_PKT0 shifts them
 *    left by 2). Every macro below therefore multiplies by 4 in the
 *    preprocessor rather than carrying a hand-converted byte constant.
 *
 * 5. The stage B order is mainline a3xx_hw_init() (drivers/gpu/drm/msm/
 *    adreno/a3xx_gpu.c), not the a4xx driver next door. One thing that came
 *    out of reading it rather than assuming: **a306's VBIF setup is three
 *    registers**, not the fifteen-register a330 block. Writing the a330
 *    values here would be writing a different chip's tuning.
 *
 * 6. What is NOT done here, and why:
 *      - A soft reset (RBBM_SW_RESET_CMD). Tried, and it killed the boot at
 *        that instruction -- see the comment in hwInit(). The ME already reads
 *        halted, so the reset bought nothing; it is now behind op2_gpu_reset.
 *      - CP_RB_CNTL / CP_RB_BASE / CP_ME_CNTL=0 / CP_ME_INIT. The command
 *        processor fetches from CP_RB_BASE, which on this SoC is an IOVA
 *        behind gfx_iommu (vivo.dtb qcom,iommu@1f00000, secure-id 18). With
 *        no IOMMU programmed and no ring buffer, unhalting the ME would make
 *        it fetch from address 0 -- garbage opcodes, then CP_AHB_ERROR_HALT,
 *        which wedges register access to the whole GPU block. So the
 *        microcode is loaded and verified with the ME left halted. That is
 *        stage C's problem and it needs the IOMMU first.
 *      - RBBM_INT_0_MASK is written 0, where mainline writes A3XX_INT0_MASK.
 *        Nothing in this kernel services GPU interrupt SPI 33, so unmasking
 *        would only leave the line asserted with no owner. Error *reporting*
 *        (RBBM_AHB_CTL0/1) is still enabled, because that lands in
 *        RBBM_AHB_ERROR_STATUS, which we can read.
 *      - The core clock rate is read, never written. aboot already clocked
 *        the GPU for the boot splash; a wrong divider is a GPU running at the
 *        wrong speed for no benefit, and gfx3d_clk_src's parent map is not
 *        the obvious order (GPLL0_AUX is 3, not 1).
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8916)

#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <string.h>

#include "OP2GPU8916.h"
#include "OP2GPU8916Ucode.h"
#include "OP2Surface.h"

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/*
 * The probe runs once, at platform-expert start. The ramoops ring is 256 KiB
 * circular and keeps its TAIL, so a line printed at t=2 s is long gone by the
 * capture at the cap -- which would make "the GPU answered" and "the GPU was
 * never probed" look identical in the log. So the result is kept here and
 * re-printed on a timer: one late sample still covers the whole boot.
 */
static struct {
	bool     ran;
	bool     powered;
	uint32_t gdscr;
	uint32_t clockSrc, clockDiv;
	uint32_t hwVersion, hwRelease, hwConfig, status, ahbError;
	/* stage B */
	bool     hwInited;
	bool     meWasHalted;
	uint32_t meCntlBefore, meStatusBefore;
	uint32_t meCntlAfter, meStatusAfter;
	uint32_t protOk, protWant;
	uint32_t ucodeBad, ucodeWant, ucodeFirstBad;
	uint32_t qthresh, cpDebug, hwFault, protStatus;
	uint32_t resetIdleUs;
	/*
	 * Why stage B stopped, if it did. The IOLog that explains a failure is
	 * printed at t~2 s, and the ring keeps only its tail -- so by capture
	 * time the explanation is gone and all that is left is "inited=0",
	 * which is indistinguishable from "never tried". The reason therefore
	 * has to ride along into the periodic report.
	 */
	uint32_t failCode;   /* 0 none, 1 soft reset, 2 ME not halted */
} gOP2GPUResult;

/* ---- GCC, the oxili page only (0x01859000 + 0x1000) ---------------------- */
#define GCC_OXILI_PHYS          0x01859000ULL
#define GCC_OXILI_SIZE          0x1000U

#define GCC_OXILI_GDSCR         (0x01cU)   /* 0x5901c - base */
#define GCC_OXILI_GFX3D_CBCR    (0x020U)   /* 0x59020 */
#define GCC_OXILI_GMEM_CBCR     (0x024U)   /* 0x59024 */
#define GCC_OXILI_AHB_CBCR      (0x028U)   /* 0x59028 */
#define GCC_GFX3D_CMD_RCGR      (0x000U)   /* 0x59000 */

/*
 * The AXI side of the GPU is clocked from a DIFFERENT page of GCC. This is the
 * clock the device tree calls mem_iface_clk, and it is what VBIF runs on:
 *
 *     gcc_bimc_gfx_clk  .enable_reg = .halt_reg = 0x31024
 *     gcc_bimc_gpu_clk  .enable_reg = .halt_reg = 0x31040
 *
 * (drivers/clk/qcom/gcc-msm8916.c). Without it, the first VBIF register write
 * hangs the bus and kills the boot -- which is exactly what happened, three
 * times, before the DTB's six-clock list was read instead of assumed.
 */
#define GCC_BIMC_PHYS           0x01831000ULL
#define GCC_BIMC_SIZE           0x1000U
#define GCC_BIMC_GFX_CBCR       (0x024U)   /* 0x31024 */
#define GCC_BIMC_GPU_CBCR       (0x040U)   /* 0x31040 */

/*
 * The GPU's SMMU needs its own two clocks before its registers can be touched.
 * vivo.dtb names them on the qcom,iommu node as "iface_clk" and "core_clk";
 * mainline msm8916.dtsi names the same pair on gpu_iommu as GCC_SMMU_CFG_CLK
 * and GCC_GFX_TCU_CLK. In gcc-msm8916.c both are clk_branch2 with a SHARED
 * voted enable register:
 *
 *     gcc_gfx_tcu_clk   .enable_reg = 0x4500c  mask BIT(2)   .halt_reg = 0x12020
 *     gcc_smmu_cfg_clk  .enable_reg = 0x4500c  mask BIT(12)  .halt_reg = 0x12038
 *
 * So the write goes to one register for both, but each halts in its own place,
 * and clk_branch2_ops halts on bit 31. Reading a context bank with these gated
 * is what reset the SoC on b283 -- the same failure shape as VBIF before the
 * BIMC clock, which is why the DTB's clock list is read before a block is
 * touched rather than after it hangs.
 */
#define GCC_TOP_PHYS            0x01800000ULL
#define GCC_TOP_SIZE            0x60000U
#define GCC_VOTED_ENABLE        (0x4500cU)
#define GCC_GFX_TCU_MASK        (1U << 2)
#define GCC_SMMU_CFG_MASK       (1U << 12)
#define GCC_GFX_TCU_HALT        (0x12020U)
#define GCC_SMMU_CFG_HALT       (0x12038U)
#define GCC_GFX3D_CFG_RCGR      (0x004U)   /* 0x59004 = cmd_rcgr + CFG_REG(4) */

/* clk-rcg2.c: CFG_REG is at +0x4 (M/N/D are +0x8/0xc/0x10); the divider is
 * bits 0..4 and the parent select is bits 8..10. Reading +0x10 instead gets
 * D_REG, which is legitimately 0 for an even divider -- that is a silent
 * "everything looks fine" misread, so the offset is spelled out here. */
#define CFG_SRC_DIV_MASK        (0x1fU)
#define CFG_SRC_DIV_SHIFT       (0)
#define CFG_SRC_SEL_MASK        (0x07U)
#define CFG_SRC_SEL_SHIFT       (8)

#define GDSC_SW_COLLAPSE        (1U << 0)
#define GDSC_PWR_ON             (1U << 31)
#define CBCR_CLK_ENABLE         (1U << 0)
#define CBCR_HALT               (1U << 31)  /* "CLK_OFF": set = not running */

/*
 * Bits of the op2_gpu boot argument (see the note on fFlags in the header).
 * Bit 0 is "run the probe"; the other two enable the blocks that silicon
 * showed can kill the boot, so each can be isolated on its own.
 */
#define OP2_GPU_FLAG_ON     (1U << 0)   /* op2_gpu=1: run stage A+B       */
#define OP2_GPU_FLAG_TUNE   (1U << 1)   /* +2: RBBM tuning, CP_PROTECT    */
#define OP2_GPU_FLAG_VBIF   (1U << 2)   /* +4: VBIF limits / QoS          */
#define OP2_GPU_FLAG_TZ     (1U << 3)   /* +8: query TZ MP (read-only)    */
#define OP2_GPU_FLAG_SEC    (1U << 4)   /* +16: PTBL_INIT + restore_sec_cfg */
#define OP2_GPU_FLAG_CB     (1U << 5)   /* +32: read the SMMU context banks */
#define OP2_GPU_FLAG_RING   (1U << 6)   /* +64: C2 ringbuffer + first submit */
#define OP2_GPU_FLAG_IB     (1U << 7)   /* +128: C3 indirect buffer + flush  */
#define OP2_GPU_FLAG_PIPE   (1U << 8)   /* +256: 3D block reachability sweep */
#define OP2_GPU_FLAG_STATE  (1U << 9)   /* +512: C3/2b HLSQ state upload      */
#define OP2_GPU_FLAG_DRAW   (1U << 10)  /* +1024: C3/2c minimal draw state    */
#define OP2_GPU_FLAG_POINT  (1U << 11)  /* +2048: C3/2d CP_DRAW_INDX          */
/*
 * +4096: C3/2e, the sysmem draw ladder. Subsumes 2d -- its step 0 *is* 2d's
 * stream -- so the two are not meant to be enabled together: 2d runs first
 * and a wedge there would eat the ladder. b316 uses op2_gpu=6143 (everything
 * up to 2c, plus this).
 */
#define OP2_GPU_FLAG_SYSMEM (1U << 12)  /* +4096: C3/2e sysmem draw ladder   */

/* ---- Adreno 306, kgsl_3d0_reg_memory (0x01c00000 + 0x10000) -------------- */
/* vivo.dtb qcom,iommu@1f00000 qcom,iommu-secure-id; same value the reference
 * found on MSM8994, which is why its TZ sequence is the one we follow. */
#define OP2_SMMU_SEC_ID         18U

/*
 * The two GPU context banks, from vivo.dtb qcom,iommu-ctx@1f09000 (label
 * gfx3d_user, sid 0) and @1f0a000 (gfx3d_priv, sid 1). SMMUv2 context-bank
 * register offsets; SCTLR bit 0 is M (1 = translation on, 0 = bypass).
 *
 * These are only safe to read AFTER restore_sec_cfg ACKs. Before that the
 * banks are secure, and the reference measured that touching the SMMU's secure
 * space resets the SoC -- which is why this read has its own flag rather than
 * riding along with the setup.
 */
#define OP2_SMMU_CB0_PHYS       0x01f09000ULL
#define OP2_SMMU_CB1_PHYS       0x01f0a000ULL
#define OP2_SMMU_CB_SIZE        0x1000U
#define OP2_CB_SCTLR            0x000U
#define OP2_CB_TTBR0            0x020U
#define OP2_CB_FSR              0x058U
#define OP2_CB_FAR              0x060U
#define OP2_CB_SCTLR_M          (1U << 0)

#define ADRENO_PHYS             0x01c00000ULL
#define ADRENO_SIZE             0x10000U

/* a3xx.xml dword offsets; the *4 is the dword -> byte conversion. */
#define A3XX_RBBM_HW_VERSION        (0x0000U * 4)
#define A3XX_RBBM_HW_RELEASE        (0x0001U * 4)
#define A3XX_RBBM_HW_CONFIGURATION  (0x0002U * 4)
#define A3XX_RBBM_CLOCK_CTL         (0x0010U * 4)   /* 0x0040 */
#define A3XX_RBBM_SP_HYST_CNT       (0x0012U * 4)   /* 0x0048 */
#define A3XX_RBBM_SW_RESET_CMD      (0x0018U * 4)   /* 0x0060 */
#define A3XX_RBBM_AHB_CTL0          (0x0020U * 4)   /* 0x0080 */
#define A3XX_RBBM_AHB_CTL1          (0x0021U * 4)   /* 0x0084 */
#define A3XX_RBBM_AHB_ERROR_STATUS  (0x0027U * 4)
#define A3XX_RBBM_STATUS            (0x0030U * 4)   /* 0x00c0 */
#define A3XX_RBBM_WAIT_IDLE_CTL     (0x0033U * 4)   /* 0x00cc */
#define A3XX_RBBM_HANG_INT_CTL      (0x0050U * 4)   /* 0x0140 */
#define A3XX_RBBM_INT_0_MASK        (0x0063U * 4)   /* 0x018c */
/*
 * The reference's dumpState() reads this and we did not. Masking an interrupt
 * (INT_0_MASK = 0) stops it being raised; it does not stop the cause being
 * latched here, so this is a blind spot worth closing.
 */
#define A3XX_RBBM_INT_0_STATUS      (0x0064U * 4)   /* 0x0190 */
#define A3XX_RBBM_PERFCTR_CTL       (0x0080U * 4)   /* 0x0200 */
#define A3XX_RBBM_GPU_BUSY_MASKED   (0x0088U * 4)   /* 0x0220 */
#define A3XX_RBBM_RBBM_CTL          (0x0100U * 4)   /* 0x0400 */
#define A3XX_UCHE_CACHE_MODE_CTL    (0x0e82U * 4)   /* 0x3a08 */

/* a3xx.xml VBIF -- the three that a306 needs (see note 5 above). */
#define A3XX_VBIF_OUT_RD_LIM_CONF0  (0x3034U * 4)   /* 0xc0d0 */
#define A3XX_VBIF_OUT_WR_LIM_CONF0  (0x3035U * 4)   /* 0xc0d4 */
#define A3XX_VBIF_ROUND_ROBIN_QOS   (0x3049U * 4)   /* 0xc124 */
/*
 * Read-only VBIF state, for the case where the ME executes but nothing lands
 * in memory. a3xx has no XIN_HALT_CTRL (that is a4xx+), but VBIF_CLKON is the
 * same idea and VBIF_GATE_OFF_WRREQ_EN is literally about write requests --
 * a gated write port drops writes while reads keep working, which is exactly
 * the signature we have. Reading these changes nothing.
 */
#define A3XX_VBIF_CLKON             (0x3001U * 4)   /* 0xc004 */
#define A3XX_VBIF_GATE_OFF_WRREQ    (0x302aU * 4)   /* 0xc0a8 */
#define A3XX_VBIF_ARB_CTL           (0x303cU * 4)   /* 0xc0f0 */

/* a3xx.xml CP block. */
#define A3XX_CP_PFP_UCODE_ADDR      (0x01c9U * 4)   /* 0x0724 */
#define A3XX_CP_PFP_UCODE_DATA      (0x01caU * 4)   /* 0x0728 */
/*
 * CP_SCRATCH_REG0..7 (adreno_common.xml 0x0578, shared a2xx/a3xx/a4xx).
 * The CPU can both write and read these, so a packet that writes one is a
 * test of ME *execution* that never touches the memory path -- which is what
 * separates "the ME is not running" from "the write port is dropping traffic".
 */
#define A3XX_CP_SCRATCH_REG0        (0x0578U * 4)   /* 0x15e0 */
#define A3XX_CP_SCRATCH_REG0_DW     (0x0578U)       /* type-0 wants dwords */
/*
 * The PFP -> ME queue. a3xx.xml annotates it "see a3xx_snapshot_cp_meq()",
 * i.e. it is the diagnostic for "did the ME consume what the PFP fetched".
 */
#define A3XX_CP_MEQ_ADDR            (0x01daU * 4)   /* 0x0768 */
#define A3XX_CP_MEQ_DATA            (0x01dbU * 4)   /* 0x076c */
#define A3XX_CP_HW_FAULT            (0x045cU * 4)   /* 0x1170 */
#define A3XX_CP_PROTECT_CTRL        (0x045eU * 4)   /* 0x1178 */
#define A3XX_CP_PROTECT_STATUS      (0x045fU * 4)   /* 0x117c */
#define A3XX_CP_PROTECT(i)          ((0x0460U + (i)) * 4)  /* array, stride 1 */
#define A3XX_CP_PROTECT_COUNT       13U

/* adreno_common.xml CP block (shared a2xx/a3xx). */
#define AXXX_CP_RB_BASE             (0x01c0U * 4)   /* 0x0700 */
#define AXXX_CP_RB_CNTL             (0x01c1U * 4)   /* 0x0704 */
#define AXXX_CP_RB_RPTR_ADDR        (0x01c3U * 4)   /* 0x070c */
#define AXXX_CP_RB_RPTR             (0x01c4U * 4)   /* 0x0710 read-only */
#define AXXX_CP_RB_WPTR             (0x01c5U * 4)   /* 0x0714 */
#define AXXX_CP_RB_WPTR_DELAY       (0x01c6U * 4)   /* 0x0718 */
/*
 * The WRITABLE read pointer. CP_RB_RPTR (0x1c4) is a status register that
 * only the CP updates; 0x1c7 is the one the host writes, and only while
 * CP_RB_CNTL.RPTR_WR_EN (bit 31) is set. Both are in adreno_common.xml,
 * the same file CP_RB_CNTL itself comes from.
 */
#define AXXX_CP_RB_RPTR_WR          (0x01c7U * 4)   /* 0x071c */
#define CP_RB_CNTL_RPTR_WR_EN       (1U << 31)
#define AXXX_CP_QUEUE_THRESHOLDS    (0x01d5U * 4)   /* 0x0754 */
#define AXXX_CP_ME_CNTL             (0x01f6U * 4)   /* 0x07d8 */
#define AXXX_CP_ME_STATUS           (0x01f7U * 4)   /* 0x07dc */
#define AXXX_CP_ME_RAM_WADDR        (0x01f8U * 4)   /* 0x07e0 */
#define AXXX_CP_ME_RAM_RADDR        (0x01f9U * 4)   /* 0x07e4 */
#define AXXX_CP_ME_RAM_DATA         (0x01faU * 4)   /* 0x07e8 */
#define AXXX_CP_DEBUG               (0x01fcU * 4)   /* 0x07f0 */

/* CP_DEBUG bit positions from adreno_common.xml. */
#define CP_DEBUG_MIU_128BIT_WRITE   (1U << 25)
#define CP_DEBUG_DYNAMIC_CLK_DIS    (1U << 27)
/*
 * CP_ME_CNTL halt bits are 27 AND 28 (KGSL), not 28 alone. This is not a
 * detail: the reference port's early milestones "verified" CP_NOP and an IB
 * with fences while the ME was in fact never running -- the PFP still fetched,
 * so RPTR moved and ME_INIT looked accepted, but no packet executed. The
 * milestones were RPTR artefacts. Unhalting means clearing BOTH bits, and
 * "halted" means EITHER bit is set.
 */
#define CP_ME_CNTL_HALT             ((1U << 27) | (1U << 28))
/*
 * Bit 29 is BUSY, and b316 made it load-bearing: it is the one bit that says
 * whether the CP has finished with the ring before we rewrite it. "Halted" and
 * "idle" are different states -- the halt bit stops the ME, but the PFP can
 * still be fetching, and a rewind written while it is is lost.
 */
#define CP_ME_CNTL_BUSY             (1U << 29)

/*
 * Stage C2: a ringbuffer and one packet that proves the CP fetched AND
 * executed it.
 *
 * CP_RB_CNTL's BUFSZ field is log2(ring bytes / 8), i.e. log2 of the size in
 * quadwords -- taken from our own a4xx driver (OP2GPU.cpp:460 writes
 * "(12 & 0x3f)" for its 32 KiB ring), not from memory. NO_UPDATE (bit 27)
 * means the CP does not write RPTR back to memory, so RPTR is read from its
 * register instead of a shadow.
 *
 * WPTR and RPTR are in DWORDS, not bytes: OP2GPU.cpp advances fWPTR by one per
 * dword and reduces the register by OP2_GPU_RB_DWORDS.
 */
/*
 * b466 -- 64 KiB, BUFSZ 13, 16,384 dwords, and now the three constants cannot
 * disagree: A306_RB_CP_DWORDS is derived from A306_RB_BUFSZ, so a BUFSZ that
 * does not match A306_RB_BYTES is a one-line error rather than a silent one.
 *
 * b465 measured the wrap as `0.326 us x (ring dwords - wptr)` with an intercept
 * of -38 us, i.e. zero, over walks 4,742..7,088. Doubling the ring doubles every
 * pad, so this boot is the far end of that line: it tests the zero intercept at
 * 3.2x the walk b465 measured. Predicted pads 16,384 - 2,996 = 13,388 and
 * 16,384 - 1,104 = 15,280, predicted 4,364 and 4,982 us.
 *
 * b461's comment below is kept as the record of the arithmetic error: it wrote
 * BUFSZ 14 for a 64 KiB allocation, which tells the CP 128 KiB.
 *
 * The pad does not grow with the ring, because op2_c3_ensure_room's 768-dword
 * reserve wraps whenever `wptr + 768 > ring`. Pads stay 0..767 dwords whatever
 * the ring size, so a bigger ring is fewer wraps at the same pad cost: 828
 * dwords a frame, so a wrap every 9.9 frames at 8,192 and every 19.8 at 16,384.
 * At b465's 2,111 us a frame that is +12.6 -> +6.3 us amortised.
 */
#define A306_RB_BYTES               (64U * 1024U)
#define A306_RB_DWORDS              (A306_RB_BYTES / 4)
#define A306_RB_BUFSZ               (13U)   /* log2(quadwords) -> 16,384 dwords */
/*
 * The ring the CP believes in -- and b465 corrects it by a factor of two.
 *
 * CP_RB_CNTL.RB_BUFSZ is log2 of the size in QUADWORDS, not dwords. The
 * reference driver says so in one line (OP2GPU.cpp:460, programRingBuffer):
 *
 *     // size = log2(quadwords); bit 27 = no RPTR shadow (read the register)
 *     writeGPU(A4XX_CP_RB_CNTL, (12 & 0x3f) | (1U << 27));
 *
 * and its OP2_GPU_RB_SIZE is 32 KiB with OP2_GPU_RB_DWORDS 8192, so BUFSZ 12
 * is 2^12 quadwords = 32 KiB = 8192 dwords.
 *
 *   BUFSZ 12 ->   4096 quadwords =  32768 B =  8192 dwords
 *   BUFSZ 13 ->   8192 quadwords =  65536 B = 16384 dwords
 *   BUFSZ 14 ->  16384 quadwords = 131072 B = 32768 dwords
 *
 * This constant was `1U << BUFSZ` = 4096, so the driver bounded the ring at
 * half of what the CP addresses and wrapped at half of what it allocated.
 * Nothing was broken by that -- wrapping early is safe -- but it doubled the
 * wrap rate for the whole project. b465 fixed it to `1U << (BUFSZ + 1U)` and
 * measured an 8,192-dword ring; b466 raises BUFSZ to 13 and the allocation to
 * 64 KiB, and because the constant is now derived, the two cannot disagree.
 *
 * It also explains b461-b463, which were recorded as "the ring cannot grow"
 * and were really an arithmetic error of mine: b461 allocated 64 KiB and wrote
 * BUFSZ 14, which tells the CP 128 KiB. RPTR stopped at 16,416 dwords =
 * 65,664 bytes, 128 bytes past the end of the allocation. The CP walked memory
 * the CPU had never allocated. Nothing about drawState was involved.
 *
 * b462's finding is independent and stands: CP_RB_RPTR_WR is ignored, so
 * op2_gpu_rewind has never rewound anything.
 */
#define A306_RB_CP_DWORDS           (1U << (A306_RB_BUFSZ + 1U))
#define CP_RB_CNTL_NO_UPDATE        (1U << 27)

/* PM4 type-3 headers. Same encoding as OP2GPU.h, spelled out here so this
 * file does not depend on the a4xx driver's header. */
#define CP_TYPE3_PKT                (3U << 30)
#define cp_type3_packet(op, cnt) \
	(CP_TYPE3_PKT | (((cnt) - 1) << 16) | (((op) & 0xffU) << 8))
#define CP_NOP_OP                   0x10U
#define CP_MEM_WRITE_OP             0x3dU
/*
 * b352: adreno_pm4.xml, adreno_pm4_type3_packets --
 *   <value name="CP_ME_INIT" value="0x48"/>
 *   <doc>initialize CP's micro-engine</doc>
 * 17 payload dwords on a3xx (mainline a3xx_gpu.c:91, OUT_PKT3(ring,
 * CP_ME_INIT, 17)).
 */
#define CP_ME_INIT_OP               0x48U
/*
 * adreno_pm4.xml: CP_DRAW_INDX is 0x22 and takes three payload dwords --
 * viz-query info, VGT_DRAW_INITIATOR, vertex count (freedreno_draw.h:92 emits
 * exactly that, and fd3_gmem.c:929 the same shape for its dummy draw).
 */
#define CP_DRAW_INDX_OP             0x22U
/*
 * b362 -- CP_DRAW_INDX_2 (0x36) is the variant that carries its vertices in
 * the ring instead of an index buffer: adreno_pm4.xml:769 gives it
 * [VIZ_QUERY, vgt_draw_initiator, NUM_INDICES] "followed by NUM_INDICES
 * indices". fd3 uses it for the one draw in its clear path that needs no
 * vertex shader at all (fd3_gmem.c:283).
 */
#define CP_DRAW_INDX_2_OP           0x36U

/*
 * The value the GPU writes. Not 0 and not 0xffffffff: the ring is pre-filled
 * with 0xaa and the status page with 0, so the magic has to be distinguishable
 * from both a stale read and a stray fetch.
 */
#define A306_MAGIC                  0xc0ffee01U
/* Second probe target: inside the ring, past the two packets (dword 16). */
#define A306_MAGIC2                 0xbeef1234U
#define A306_RB_PROBE_OFF           64U
/*
 * Status-page pre-fill, and the value the 32-bit-form probe writes. Three
 * distinguishable outcomes, which is the point:
 *   MAGIC  -> the 64-bit form is right and the write path works
 *   FILL   -> nothing was written at all
 *   0      -> a write happened but with the wrong address format
 */
#define A306_FILL                   0xdeadbeefU
#define A306_MAGIC3                 0xbeef5678U

/*
 * Stage C3: the indirect buffer, and the one packet that makes the CP talk to
 * the 3D front end.
 *
 * CP_INDIRECT_BUFFER is opcode 0x3f on a3xx. adreno_pm4.xml lists 0x3f twice:
 * once as CP_INDIRECT_BUFFER (all gens) and once as CP_INDIRECT_BUFFER_PFE
 * (A5XX only) -- so the a4xx driver's choice of "PFE" is the same opcode on
 * our chip, and copying it is safe for the right reason rather than by luck.
 * The payload is two dwords: a 32-bit physical address and the size IN
 * DWORDS. Two independent sources: freedreno's __OUT_IB passes
 * (ib->size / 4), and the reference's submitIndirectBuffer passes `words`
 * for that field. Sizes in bytes would make the CP read 4x too far and
 * execute 0xaa filler as opcodes, so this is a field worth being sure about.
 *
 * CP_EVENT_WRITE + CACHE_FLUSH_TS is the 3D-pipe liveness probe, and the
 * reason is mechanical rather than hopeful: the CP issues a cache flush,
 * waits for UCHE to acknowledge it, and only then writes the value. So a
 * landing value means the CP completed a handshake with a 3D block. The
 * reference also measured the failure mode on a4xx -- once CACHE_FLUSH_TS
 * was issued before the 3D blocks were up, no later memory write ever
 * landed. Hence: it goes LAST, and a CP_MEM_WRITE follows it, so "flush
 * retired" and "flush wedged the CP" are different log lines.
 *
 * UCHE_CACHE_INVALIDATE0/1 are adjacent registers (a3xx.xml dwords 0x0ea0
 * and 0x0ea1, i.e. bytes 0x3a80/0x3a84), so one type-0 packet of 2 dwords
 * writes both. freedreno's fd3_emit_cache_flush does exactly that: on a3xx
 * a cache flush is a register write, not a PM4 event.
 */
#define CP_INDIRECT_BUFFER_OP       0x3fU
#define CP_WAIT_FOR_IDLE_OP         0x26U
#define CP_EVENT_WRITE_OP           0x46U
#define CP_EVENT_CACHE_FLUSH_TS     4U

#define A3XX_UCHE_CACHE_INVALIDATE0 (0x0ea0U * 4)   /* 0x3a80 */
#define A3XX_UCHE_CACHE_INVALIDATE1 (0x0ea1U * 4)   /* 0x3a84 */
#define A3XX_UCHE_INV1_OPCODE_INVALIDATE (1U << 28)  /* field [29:28] = 1 */
#define A3XX_UCHE_INV1_ENTIRE_CACHE      (1U << 31)

/*
 * One value per question, so a partial result is still readable: if the boot
 * dies after the flush, whatever landed in the page names how far the CP got.
 */
#define A306_C3_SCRATCH             0xc3ffee03U   /* ME ran inside the IB   */
#define A306_C3_PRE                 0xc3000001U   /* IB parsed, write works */
#define A306_C3_FLUSH               0xc300000fU   /* the flush's own value  */
#define A306_C3_POST                0xc3000002U   /* the flush retired      */
#define A306_C3_ALIVE               0xc3000003U   /* CP alive after flush   */
#define A306_C3_RINGTAIL            0xc3000004U   /* ring ran past the IB   */
#define A306_C3_FILL                0xc3c3c3c3U   /* page pre-fill          */


/* CP_QUEUE_THRESHOLDS fields: CSQ_IB1_START low 0, IB2_START low 8,
 * ST_START low 16, each 4 bits wide (adreno_common.xml). a306 uses the
 * 16/16/32/64-byte ROQ sizes, i.e. 2 / 6 / 14. */
#define CP_QT_IB1(v)                (((v) & 0xfU) << 0)
#define CP_QT_IB2(v)                (((v) & 0xfU) << 8)
#define CP_QT_ST(v)                 (((v) & 0xfU) << 16)
#define A306_CP_QUEUE_THRESHOLDS \
	(CP_QT_IB1(2) | CP_QT_IB2(6) | CP_QT_ST(14))

/*
 * RBBM_STATUS (0x0030), bit for bit from mesa 25.0.7's
 * registers/adreno/a3xx.xml. NOT the "always on / block / AHB" grouping this
 * file used to carry, which was wrong in a way that cost two boots of reading:
 *
 *   bit 0  HI_BUSY         bit 16 TSE            bit 24 SP
 *   bit 1  CP_ME_BUSY      bit 17 RAS            bit 25 TPL1
 *   bit 2  CP_PFP_BUSY     bit 18 RB             bit 26 MARB
 *   bit 14 CP_NRT_BUSY     bit 19 PC_DCALL       bit 27 VSC
 *   bit 15 VBIF_BUSY       bit 20 PC_VSD         bit 28 ARB
 *                          bit 21 VFD            bit 29 HLSQ
 *                          bit 22 VPC            bit 30 GPU_BUSY_NOHC
 *                          bit 23 UCHE           bit 31 GPU_BUSY
 *
 * The old comment called bit 0 "always on (idle)" and bits 16..21 "the AHB
 * side of the same". Bit 0 is HI_BUSY and bit 19 is PC_DCALL, so the F4b line
 * printed `idle=1 ... ahb=0x08` for a GPU that was busy in its draw-call front
 * end -- the opposite of what it said. b505 is the boot that showed it: the
 * named set is `HI,CP_ME,CP_NRT,PC_DCALL,GPU_NOHC,GPU` with RB, SP, VSC and
 * HLSQ all clear, i.e. a draw call that never retired and nothing downstream
 * even working.
 */
#define RBBM_STATUS_HI_BUSY         (1U << 0)
#define RBBM_STATUS_CP_ME_BUSY      (1U << 1)
#define RBBM_STATUS_CP_PFP_BUSY     (1U << 2)
#define RBBM_STATUS_CP_NRT_BUSY     (1U << 14)
#define RBBM_STATUS_VBIF_BUSY       (1U << 15)
#define RBBM_STATUS_TSE_BUSY        (1U << 16)
#define RBBM_STATUS_RAS_BUSY        (1U << 17)
#define RBBM_STATUS_RB_BUSY         (1U << 18)
#define RBBM_STATUS_PC_DCALL_BUSY   (1U << 19)
#define RBBM_STATUS_PC_VSD_BUSY     (1U << 20)
#define RBBM_STATUS_VFD_BUSY        (1U << 21)
#define RBBM_STATUS_VPC_BUSY        (1U << 22)
#define RBBM_STATUS_UCHE_BUSY       (1U << 23)
#define RBBM_STATUS_SP_BUSY         (1U << 24)
#define RBBM_STATUS_TPL1_BUSY       (1U << 25)
#define RBBM_STATUS_MARB_BUSY       (1U << 26)
#define RBBM_STATUS_VSC_BUSY        (1U << 27)
#define RBBM_STATUS_ARB_BUSY        (1U << 28)
#define RBBM_STATUS_HLSQ_BUSY       (1U << 29)
#define RBBM_STATUS_GPU_BUSY_NOHC   (1U << 30)
#define RBBM_STATUS_GPU_BUSY        (1U << 31)

/* The old names, pointed at what the bits actually are. */
#define RBBM_STATUS_ALWAYS_ON       RBBM_STATUS_HI_BUSY
#define RBBM_STATUS_AHB_TXFR_ERROR  RBBM_STATUS_PC_VSD_BUSY

/*
 * The busy set, named. A register decoded by hand is a register read wrong --
 * twice in this file's history (0xFF0000FF "red", 0xc0080001 "busy") -- so the
 * names come from the same table as the macros above and the line prints them.
 */
static const char *
op2_rbbm_bit_name(uint32_t bit)
{
	static const char *const kNames[32] = {
		"HI", "CP_ME", "CP_PFP", NULL, NULL, NULL, NULL, NULL,
		NULL, NULL, NULL, NULL, NULL, NULL, "CP_NRT", "VBIF",
		"TSE", "RAS", "RB", "PC_DCALL", "PC_VSD", "VFD", "VPC", "UCHE",
		"SP", "TPL1", "MARB", "VSC", "ARB", "HLSQ", "GPU_NOHC", "GPU",
	};

	return (bit < 32U && kNames[bit] != NULL) ? kNames[bit] : "?";
}

static void
op2_rbbm_busy_names(uint32_t st, char *buf, size_t len)
{
	size_t at = 0;
	uint32_t b;

	if (len == 0U) {
		return;
	}
	buf[0] = '\0';
	for (b = 0; b < 32U; b++) {
		const char *nm;
		size_t i;

		if ((st & (1U << b)) == 0U) {
			continue;
		}
		nm = op2_rbbm_bit_name(b);
		if (at != 0U && at + 1U < len) {
			buf[at++] = ',';
			buf[at] = '\0';
		}
		for (i = 0; nm[i] != '\0' && at + 1U < len; i++) {
			buf[at++] = nm[i];
		}
		buf[at] = '\0';
	}
	if (at == 0U && len > 5U) {
		buf[0] = 'n'; buf[1] = 'o'; buf[2] = 'n'; buf[3] = 'e';
		buf[4] = '\0';
	}
}

/*
 * b528 -- declared here because three of the eight publish sites are above its
 * definition. The body is next to op2_gpu_ring_append, which is the function
 * that decides whether a publish can happen at all.
 */
static void op2_ring_publish(volatile uint32_t *gpu, uint32_t w,
    const char *who);


/*
 * The 13 CP access-protection windows, verbatim from a3xx_hw_init(). Each
 * value is itself a register address in dword units with permission bits on
 * top, which is a free cross-check on the offsets above:
 *     0x610007d8 >> 2 = 0x1f6 = CP_ME_CNTL
 *     0x61001178 >> 2 = 0x45e = CP_PROTECT_CTRL
 *     0x64001180 >> 2 = 0x460 = CP_PROTECT(0)
 * Three independent agreements with the register database.
 */
static const uint32_t kOP2CpProtect[A3XX_CP_PROTECT_COUNT] = {
	0x63000040, 0x62000080, 0x600000cc, 0x60000108, 0x64000140,
	0x66000400, 0x65000700, 0x610007d8, 0x620007e0, 0x61001178,
	0x64001180, 0x60003300, 0x6b00c000
};


/*
 * ---- TrustZone: can we talk to TZ MP at all? -----------------------------
 *
 * The GPU's SMMU is TZ-owned (vivo.dtb qcom,iommu@1f00000,
 * qcom,iommu-secure-id = 18), so its page tables cannot be built from the
 * non-secure side: TZ must be asked, through SCM, to set up a pool and
 * restore each context bank's secure config. The reference port needed
 * exactly this, in this order, once per boot:
 *
 *     TZ MP feature version -> SET_CP_POOL_SIZE -> PTBL_SIZE -> PTBL_INIT
 *     -> restore_sec_cfg(18, ctx 0) and (18, ctx 1)
 *
 * This file does ONLY the read-only part for now. That is deliberate:
 *   - The SMMU's *global* register space is secure, and reading it resets the
 *     SoC (reference, measured). So the obvious recon step -- "peek at the
 *     IOMMU to see if aboot left it set up" -- is the one thing not to do.
 *   - Everything downstream of here changes state that only a power cycle
 *     reliably clears. Proving the SCM channel answers first means a later
 *     failure is about the sequence, not about whether SMC works at all.
 *
 * The SMC convention is the one OP2CPU.cpp and OP2GPU.cpp already use:
 * SMCCC 32-bit SIP, x0 = fn, x1 = arginfo, x2.. args; x0 = status.
 * SCM_INTERRUPTED (1) is retried, bounded.
 */
static int32_t
op2_scm(uint32_t fn_id, uint32_t arginfo, uint32_t a0, uint32_t a1,
    uint32_t a2, uint32_t *ret0, uint32_t *ret1)
{
	register uint32_t r0 __asm__("w0");
	register uint32_t r1 __asm__("w1");
	register uint32_t r2 __asm__("w2");
	register uint32_t r3 __asm__("w3");
	register uint32_t r4 __asm__("w4");
	register uint32_t r5 __asm__("w5");
	register uint32_t r6 __asm__("w6");
	uint32_t tries = 0;

	do {
		r0 = fn_id;
		r1 = arginfo;
		r2 = a0;
		r3 = a1;
		r4 = a2;
		r5 = 0;
		r6 = 0;
		__asm__ volatile(
			"smc #0\n"
			: "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3)
			: "r"(r4), "r"(r5), "r"(r6)
			: "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14",
			  "x15", "x16", "x17", "cc", "memory");
	} while ((int32_t)r0 == 1 && ++tries < 1000);

	if (ret0) *ret0 = r1;
	if (ret1) *ret1 = r2;
	return (int32_t)r0;
}

/* SCM_SIP_FNID(svc, cmd) = 0x02000000 | svc << 8 | cmd */
#define OP2_SCM_FN(svc, cmd)   (0x02000000U | ((svc) << 8) | (cmd))
#define OP2_SCM_SVC_INFO       0x6U
#define OP2_SCM_SVC_MP         0xCU
#define OP2_SCM_MAKE_VERSION(a, b, c) \
	((((a) & 0x3ffU) << 22) | (((b) & 0x3ffU) << 12) | ((c) & 0xfffU))

/* Results kept for the periodic report: an early line would be lost. */
static struct {
	bool     ran;
	int32_t  rcAvail;
	uint32_t avail;
	int32_t  rcVer;
	uint32_t ver;
	int32_t  rcPtbl;
	uint32_t ptblSize, ptblStatus;
	/* state-changing steps (op2_gpu bit 4) */
	bool     secRan;
	uint32_t poolPhys, poolSize;
	int32_t  rcInit;
	uint32_t initRet;
	int32_t  rcSec[2];
	uint32_t secRet[2];
	/* context-bank read (op2_gpu bit 5) */
	bool     cbRan;
	uint32_t cbSctlr[2], cbTtbr0[2], cbFsr[2], cbFar[2];
} gOP2TZ;

/*
 * Stage C2 results, same reason as above: the ring keeps only its tail, so a
 * one-shot line from t=5 s is gone by the time the capture runs. Reported
 * every 60 s with everything else.
 */
static struct {
	bool     ran;          /* the sequence was attempted               */
	bool     allocated;    /* ring + status page came back contiguous  */
	uint32_t ringPhys, ringBytes;
	uint32_t statusPhys;
	uint32_t rbBase, rbCntl, rptr, wptr;   /* as read back after setup */
	uint32_t meCntlBefore, meCntlAfter;
	uint32_t meStatusBefore, meStatusAfter;
	bool     submitted;
	uint32_t statusWord;   /* what the status page actually holds     */
	bool     magicSeen;    /* statusWord == A306_MAGIC                */
	uint32_t rptrBefore, rptrAfter, wptrAfter;
	uint32_t rbStatus, hwFault;
	/*
	 * CP_MEQ is the queue between the PFP and the ME. If a packet sits in
	 * it after the submit, the PFP fetched and the ME never drained it --
	 * which is the one measurement that separates "ME not running" from
	 * "write went astray", and neither RPTR nor the absence of a fault can
	 * tell those apart.
	 */
	uint32_t meqAddr, meqData;
	uint32_t ahbError;
	/*
	 * The same two words read through an uncached mapping. ml_io_map gives
	 * device memory, so this bypasses the CPU cache entirely -- the only
	 * way to tell "the GPU never wrote" from "the GPU wrote and our cached
	 * read was stale".
	 */
	uint32_t statusUncached;
	uint32_t statusWord2, statusUncached2;
	/*
	 * The execution-vs-memory discriminator: a type-0 register write to
	 * CP_SCRATCH_REG0, read back by the CPU. If this lands and the memory
	 * writes do not, the ME runs and the write port is the problem.
	 */
	uint32_t scratchValue;
	bool     scratchOk;
	uint32_t vbifClkon, vbifGateOffWr, vbifArbCtl;
	uint32_t intStatus;
} gOP2C2;


/*
 * Stage C3. Same shape as C2 -- a page of distinguishable values rather than
 * a single pass/fail -- because the interesting outcomes are the partial ones:
 * "the IB parsed but the flush wedged" is a completely different next step
 * from "the IB never parsed".
 */
static struct {
	bool     ran;
	bool     allocated;
	uint32_t ibPhys, ibDwords;
	uint32_t statusPhys;
	uint32_t ringTail;          /* where in the ring C2 left the CP    */
	uint32_t scratch;           /* CP_SCRATCH_REG0 after the IB        */
	uint32_t pre, flush, post, alive, ringTailWord;
	uint32_t rptr, wptr, rbStatus, hwFault, intStatus, ahbError;
	/*
	 * The CPU-side UCHE invalidate. Kept separate from the CP's flush on
	 * purpose: this one proves the UCHE block answers register writes at
	 * all, which is a weaker but independent fact.
	 */
	uint32_t ucheInv0Before, ucheInv1Before;
	uint32_t ucheInv0After, ucheInv1After;
	uint32_t ucheModeCtl;
} gOP2C3;

/*
 * Read-only probe. Two queries and no state change:
 *   1. INFO/GET_FEAT_VERSION: is the MP feature-version call available, and
 *      which TZ MP version is this? The reference needed >= 1.1.1 before
 *      SET_CP_POOL_SIZE would be accepted.
 *   2. MP/PTBL_SIZE: how large a page-table pool TZ wants. Asks; allocates
 *      nothing.
 * Logged separately so a failure points at one call, not the pair.
 */
static void
op2_gpu8916_probe_tz(void)
{
	uint32_t avail = 0, ver = 0, size = 0, status = 0;

	gOP2TZ.rcAvail = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_INFO, 1), 1,
	    OP2_SCM_FN(OP2_SCM_SVC_INFO, 3), 0, 0, &avail, NULL);
	gOP2TZ.avail = avail;

	gOP2TZ.rcVer = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_INFO, 3), 1,
	    OP2_SCM_SVC_MP, 0, 0, &ver, NULL);
	gOP2TZ.ver = ver;

	gOP2TZ.rcPtbl = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_MP, 3), 1, 0, 0, 0,
	    &size, &status);
	gOP2TZ.ptblSize = size;
	gOP2TZ.ptblStatus = status;
	gOP2TZ.ran = true;

	IOLog("OP2 GPU8916: TZ GET_FEAT_VERSION available=%u rc=%d\n",
	    avail, gOP2TZ.rcAvail);
	IOLog("OP2 GPU8916: TZ MP version=0x%08x (%u.%u.%u) rc=%d need>=%u.%u.%u\n",
	    ver, ver >> 22, (ver >> 12) & 0x3ffU, ver & 0xfffU, gOP2TZ.rcVer,
	    1, 1, 1);
	IOLog("OP2 GPU8916: TZ PTBL_SIZE=%u status=%u rc=%d\n",
	    size, status, gOP2TZ.rcPtbl);

	/*
	 * The version is not a pass/fail: it selects the sequence. The reference
	 * only issues SET_CP_POOL_SIZE when TZ MP >= 1.1.1, so a 1.1.0 answer
	 * means that call is not required and PTBL_INIT follows PTBL_SIZE
	 * directly. Measured here: 1.1.0 and a 92 KiB pool request.
	 */
	if (gOP2TZ.rcVer != 0) {
		IOLog("OP2 GPU8916: TZ MP query failed (rc=%d) - SMMU setup needs a "
		    "different path\n", gOP2TZ.rcVer);
	} else if (ver >= OP2_SCM_MAKE_VERSION(1, 1, 1)) {
		IOLog("OP2 GPU8916: TZ MP %u.%u.%u >= 1.1.1: SET_CP_POOL_SIZE is "
		    "required before PTBL_INIT\n",
		    ver >> 22, (ver >> 12) & 0x3ffU, ver & 0xfffU);
	} else {
		IOLog("OP2 GPU8916: TZ MP %u.%u.%u < 1.1.1: SET_CP_POOL_SIZE NOT "
		    "required, so PTBL_INIT(%u bytes) is the next step\n",
		    ver >> 22, (ver >> 12) & 0x3ffU, ver & 0xfffU, size);
	}
}


/*
 * Clean to the point of coherency, as OP2GPU.cpp does it. TZ reads the pool
 * through its own mapping, so any dirty line left in our cache is a page table
 * TZ would read stale -- and a stale page table here is not a wrong pixel, it
 * is the GPU walking arbitrary memory.
 */
static inline void
op2_flush_dcache(vm_offset_t va, vm_size_t size)
{
	vm_offset_t addr = va & ~63ULL;
	vm_offset_t end = (va + size + 63ULL) & ~63ULL;

	__asm__ volatile("dsb sy" ::: "memory");
	while (addr < end) {
		__asm__ volatile("dc civac, %0" : : "r"(addr) : "memory");
		addr += 64;
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

/*
 * Hand TZ a page-table pool, then ask it to restore the secure config of the
 * GPU's two context banks.
 *
 * This is the first step in the whole port that changes state in the secure
 * world, so it is behind its own flag (op2_gpu bit 4) and every call is logged
 * separately: if it goes wrong, the last line says which call did it.
 *
 * The pool is never freed. Once PTBL_INIT succeeds TZ owns that memory, and
 * releasing it back to the allocator would hand TZ's page tables to the next
 * caller. The reference leaks it for the same reason.
 *
 * Context 0 = gfx3d_user (sid 0), context 1 = gfx3d_priv (sid 1), from
 * vivo.dtb's qcom,iommu-ctx@1f09000 / @1f0a000.
 */
static void
op2_gpu8916_sec_setup(void)
{
	gOP2TZ.secRan = true;

	if (!gOP2TZ.ran) {
		IOLog("OP2 GPU8916: TZ setup without a prior probe - not attempted\n");
		return;
	}
	if (gOP2TZ.rcVer != 0) {
		IOLog("OP2 GPU8916: TZ MP query failed earlier (rc=%d); not "
		    "attempting PTBL_INIT\n", gOP2TZ.rcVer);
		return;
	}

	/*
	 * SET_CP_POOL_SIZE only exists from TZ MP 1.1.1. On this device (1.1.0)
	 * the pool is sized by PTBL_SIZE alone, which already answered.
	 */
	if (gOP2TZ.ver >= OP2_SCM_MAKE_VERSION(1, 1, 1)) {
		uint32_t r = 0;
		int32_t rc = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_MP, 5), 2,
		    300U << 20, 0, 0, &r, NULL);
		IOLog("OP2 GPU8916: SMC SET_CP_POOL_SIZE(300 MB) rc=%d ret=%u\n",
		    rc, r);
		if (rc != 0) {
			return;
		}
	}

	uint32_t size = gOP2TZ.ptblSize;
	if (gOP2TZ.rcPtbl != 0 || gOP2TZ.ptblStatus != 0 || size == 0 ||
	    size > (16U << 20)) {
		IOLog("OP2 GPU8916: PTBL_SIZE unusable (rc=%d status=%u size=%u); "
		    "not allocating\n", gOP2TZ.rcPtbl, gOP2TZ.ptblStatus, size);
		return;
	}

	uint32_t alloc = (size + 0xffffU) & ~0xffffU;
	IOPhysicalAddress phys = 0;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
	void *pool = IOMallocContiguous(alloc, 0x10000, &phys);
#pragma clang diagnostic pop
	if (pool == NULL) {
		IOLog("OP2 GPU8916: cannot allocate %u bytes for TZ page tables\n",
		    alloc);
		return;
	}
	bzero(pool, alloc);
	op2_flush_dcache((vm_offset_t)pool, alloc);
	gOP2TZ.poolPhys = (uint32_t)phys;
	gOP2TZ.poolSize = size;

	/*
	 * arginfo 0x23 = SCM_ARGS(3, SCM_RW, SCM_VAL, SCM_VAL) = 3 | (2 << 4):
	 * three arguments, the first is a read-write buffer.
	 */
	uint32_t pret = 0xdead;
	gOP2TZ.rcInit = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_MP, 4), 0x23,
	    (uint32_t)phys, size, 0, &pret, NULL);
	gOP2TZ.initRet = pret;
	IOLog("OP2 GPU8916: SMC PTBL_INIT(phys 0x%08x, %u) rc=%d ret=%u\n",
	    gOP2TZ.poolPhys, size, gOP2TZ.rcInit, pret);
	if (gOP2TZ.rcInit != 0 || pret != 0) {
		IOLog("OP2 GPU8916: PTBL_INIT failed - TZ may already own part of "
		    "the pool, so it is deliberately leaked\n");
		return;
	}

	for (uint32_t ctx = 0; ctx < 2; ctx++) {
		uint32_t ret = 0xdead;
		int32_t rc = op2_scm(OP2_SCM_FN(OP2_SCM_SVC_MP, 2), 2,
		    OP2_SMMU_SEC_ID, ctx, 0, &ret, NULL);
		gOP2TZ.rcSec[ctx] = rc;
		gOP2TZ.secRet[ctx] = ret;
		IOLog("OP2 GPU8916: SMC restore_sec_cfg(%u, ctx %u) rc=%d ret=%u\n",
		    OP2_SMMU_SEC_ID, ctx, rc, ret);
	}

	if (gOP2TZ.rcSec[0] == 0 && gOP2TZ.rcSec[1] == 0 &&
	    gOP2TZ.secRet[0] == 0 && gOP2TZ.secRet[1] == 0) {
		IOLog("OP2 GPU8916: SMMU secure config restored for both GPU "
		    "contexts; context banks should now be non-secure\n");
	} else {
		IOLog("OP2 GPU8916: SMMU restore incomplete - do NOT read the "
		    "context banks or the global space\n");
	}
}


/* Defined below, next to the other MMIO helpers. */
static uint32_t op2_rd(volatile uint32_t *base, uint32_t byteOff);

/*
 * Read back what restore_sec_cfg actually did.
 *
 * The claim being tested is specific: after the restore, each GPU context bank
 * should read SCTLR = 0, i.e. M = 0, i.e. bypass -- the GPU emits physical
 * addresses and needs no page tables from us. If that holds, C2's ringbuffer
 * can sit at a plain physical address and the whole translation layer
 * disappears from the plan.
 *
 * If it does not hold, the alternative is that the bank is translating against
 * a table TZ built, and then we must learn that table's shape before the GPU
 * can fetch anything -- a much larger job. So this one read decides which C2 we
 * are doing.
 */
static void
op2_gpu8916_read_cb(void)
{
	if (!gOP2TZ.secRan ||
	    gOP2TZ.rcSec[0] != 0 || gOP2TZ.rcSec[1] != 0 ||
	    gOP2TZ.secRet[0] != 0 || gOP2TZ.secRet[1] != 0) {
		IOLog("OP2 GPU8916: restore_sec_cfg did not succeed; NOT reading "
		    "the context banks\n");
		return;
	}

	volatile uint32_t *cb[2];
	cb[0] = (volatile uint32_t *)ml_io_map(OP2_SMMU_CB0_PHYS, OP2_SMMU_CB_SIZE);
	cb[1] = (volatile uint32_t *)ml_io_map(OP2_SMMU_CB1_PHYS, OP2_SMMU_CB_SIZE);
	if (cb[0] == NULL || cb[1] == NULL) {
		IOLog("OP2 GPU8916: context-bank map failed (cb0=%p cb1=%p)\n",
		    cb[0], cb[1]);
		return;
	}

	static const char *names[2] = { "gfx3d_user", "gfx3d_priv" };
	for (uint32_t i = 0; i < 2; i++) {
		gOP2TZ.cbSctlr[i] = op2_rd(cb[i], OP2_CB_SCTLR);
		gOP2TZ.cbTtbr0[i] = op2_rd(cb[i], OP2_CB_TTBR0);
		gOP2TZ.cbFsr[i] = op2_rd(cb[i], OP2_CB_FSR);
		gOP2TZ.cbFar[i] = op2_rd(cb[i], OP2_CB_FAR);
		IOLog("OP2 GPU8916: CB%u %s SCTLR=0x%08x M=%u TTBR0=0x%08x "
		    "FSR=0x%08x FAR=0x%08x\n",
		    i, names[i], gOP2TZ.cbSctlr[i],
		    (gOP2TZ.cbSctlr[i] & OP2_CB_SCTLR_M) ? 1 : 0,
		    gOP2TZ.cbTtbr0[i], gOP2TZ.cbFsr[i], gOP2TZ.cbFar[i]);
	}

	if (!(gOP2TZ.cbSctlr[0] & OP2_CB_SCTLR_M) &&
	    !(gOP2TZ.cbSctlr[1] & OP2_CB_SCTLR_M)) {
		IOLog("OP2 GPU8916: both GPU contexts are in BYPASS - the GPU uses "
		    "physical addresses, no page tables needed from us\n");
	} else {
		IOLog("OP2 GPU8916: at least one context is translating - the page "
		    "tables are TZ's and C2 must learn their shape\n");
	}

	/*
	 * Set only HERE, after the registers were actually read.
	 *
	 * It used to be this function's first statement, which made `cbRan`
	 * mean "read_cb was called". Every early return above leaves
	 * `gOP2TZ.cbSctlr` at its zero-initialised value, and zero SCTLR reads
	 * as M=0, i.e. as BYPASS -- so a failed restore_sec_cfg produced a
	 * confident, wrong "the GPU uses physical addresses". `cbRan` now means
	 * "the context banks were measured", which is the only thing
	 * ensureBypass() is entitled to trust.
	 */
	gOP2TZ.cbRan = true;
}

OSDefineMetaClassAndStructors(OP2GPU8916, IOService);

/*
 * One instance, published for the KMD ABI's GET_INFO. This driver is a
 * bring-up harness with kernel-owned buffers and no userland surface; the
 * plugin needs to know whether the ring came up and where it lives, and this
 * is the narrowest way to tell it without exposing the privates.
 */
static OP2GPU8916 *gOP2GPU8916Instance;

/*
 * b588 -- THE DRAW LOCK, AND WHY IT IS NOT OPTIONAL.
 *
 * b587 called drawSurface() from the framebuffer's vsync workloop while the
 * plugin's thread was inside it, and the kernel died: `x24` held two copies of
 * arm 19's fragment colour and `ldr x8, [x24, #0x40]` faulted at x24+0x40,
 * inside the namecache hash array. Nothing in this file serialised anything --
 * `op2_gpu_ring_append()` reads CP_RB_WPTR and returns it as the append
 * position, so two threads that both read it build at the same offset and the
 * GPU executes a blend of two PM4 streams.
 *
 * The lock is held by the two ENTRY POINTS and not by the callers of them:
 * `op2_kmd_submit()` takes it around the name and the draw (the name must be
 * inside, or a draw can have `gOP2FsWhere` changed under it), and
 * `op2_gpu8916_draw_into()` takes it around its one draw. `drawSurface()`
 * REFUSES if it is entered without it.
 *
 * That refusal is the point. b524's rule is that a guard which runs after the
 * write cannot prevent the write, and a lock taken by the caller has the same
 * shape -- it protects only the callers that remember. So the guard sits
 * INSIDE the function that must not be re-entered, where it cannot be
 * forgotten, and the mutex itself is what the two entry points share.
 */
static IOLock *gOP2DrawLock;
static uint32_t gOP2DrawLocked;         /* inside drawSurface() right now */
static uint32_t gOP2DrawLockWait;       /* begin() had to block: a collision */
static uint32_t gOP2DrawUnlockedCalls;  /* drawSurface() entered without it */
static uint32_t gOP2DrawLockNoAlloc;    /* begin() with no lock: said once */

bool
OP2GPU8916::getInfo(Info *out)
{
	if (out == NULL || gOP2GPU8916Instance == NULL) {
		return false;
	}
	out->ringPhys  = gOP2GPU8916Instance->fRingPhys;
	out->ringBytes = A306_RB_BYTES;
	out->hwVersion = gOP2GPUResult.hwVersion;
	out->ringUp    = gOP2C2.ran;
	return true;
}

static uint32_t
op2_rd(volatile uint32_t *base, uint32_t byteOff)
{
	return base[byteOff / 4];
}

static void
op2_wr(volatile uint32_t *base, uint32_t byteOff, uint32_t v)
{
	base[byteOff / 4] = v;
	__asm__ volatile("dsb sy" ::: "memory");
}

/*
 * Same store without the barrier, for the microcode loop: 2594 full system
 * barriers buy nothing when the next operation is another store to the same
 * device, and one dsb after the loop is the ordering that actually matters.
 */
static void
op2_wr_relaxed(volatile uint32_t *base, uint32_t byteOff, uint32_t v)
{
	base[byteOff / 4] = v;
}

static void
op2_barrier(void)
{
	__asm__ volatile("dsb sy" ::: "memory");
}

/*
 * Rewind the ring's READ pointer. Caller must have halted the ME.
 *
 * This exists because CP_RB_RPTR (0x1c4) is a STATUS register -- the CP owns
 * it -- so writing 0 to it, which ringStart() and stateProbe() both did, is a
 * no-op. That single mistake explains every anomaly in C3/2b at once, with no
 * leftover:
 *
 *   - "Re-arming" never rewound anything. The stream executed from wherever
 *     the CP already was, so b305/b306 lost exactly the first 11 dwords
 *     because the CP's RPTR was 11 when the submission was published (C3 step
 *     1's stream ended there). Nothing was skipped; the head was simply
 *     before the CP's position.
 *   - b306 moved the two lost fences to different STATUS offsets (dwords
 *     16/17 instead of 0/4) and they were still lost. The ring positions had
 *     not moved, which is exactly what that result means -- and it was read as
 *     evidence against the status page instead of evidence for this.
 *   - b307's 16-dword pad shifted the stream, so the CP started *inside* the
 *     pad, decoded garbage and stalled at dword 48. "Made it worse" was really
 *     "started in the middle of a packet", and it is why a pad could never
 *     have worked.
 *   - b301-b304 appended to a ring whose CP was already at the end of what it
 *     had prefetched; the appended dwords were never fetched, so RPTR reached
 *     WPTR (the PFP's doing) while nothing executed.
 *
 * The protocol is the one radeon uses on the identically named registers
 * (r600.c: `WREG32(CP_RB_CNTL, tmp | RB_RPTR_WR_ENA); WREG32(CP_RB_RPTR_WR,
 * 0);` then restore CNTL), and the Adreno CP is the same design. The CNTL
 * write is a read-modify-write so BUFSZ and NO_UPDATE survive.
 *
 * Returns the RPTR observed BEFORE the write, so the caller can log how far
 * the stream used to be shifted. That number is the measurement which confirms
 * the diagnosis in the same boot, instead of a claim in a comment.
 */
static uint32_t
op2_gpu_rewind(volatile uint32_t *gpu)
{
	uint32_t before = op2_rd(gpu, AXXX_CP_RB_RPTR);
	uint32_t cntl = op2_rd(gpu, AXXX_CP_RB_CNTL);

	op2_wr(gpu, AXXX_CP_RB_CNTL, cntl | CP_RB_CNTL_RPTR_WR_EN);
	op2_wr(gpu, AXXX_CP_RB_RPTR_WR, 0);
	op2_wr(gpu, AXXX_CP_RB_CNTL, cntl & ~CP_RB_CNTL_RPTR_WR_EN);
	op2_wr(gpu, AXXX_CP_RB_WPTR, 0);
	op2_barrier();
	return before;
}

/*
 * Power the domain. Returns true only when PWR_ON is observed set, because
 * everything after this point is a read of that domain.
 */
bool
OP2GPU8916::powerOnGDSC(void)
{
	uint32_t v = op2_rd(fGCC, GCC_OXILI_GDSCR);
	gOP2GPUResult.gdscr = v;
	IOLog("OP2 GPU8916: GDSCR=0x%08x (pwr_on=%u sw_collapse=%u)\n",
	    v, (v & GDSC_PWR_ON) ? 1 : 0, (v & GDSC_SW_COLLAPSE) ? 1 : 0);

	if ((v & GDSC_PWR_ON) && !(v & GDSC_SW_COLLAPSE)) {
		IOLog("OP2 GPU8916: oxili domain already powered (left on by aboot)\n");
		gOP2GPUResult.powered = true;
		return true;
	}

	op2_wr(fGCC, GCC_OXILI_GDSCR, v & ~GDSC_SW_COLLAPSE);

	for (uint32_t i = 0; i < 1000; i++) {          /* 1000 x 10 us = 10 ms */
		v = op2_rd(fGCC, GCC_OXILI_GDSCR);
		if (v & GDSC_PWR_ON) {
			IOLog("OP2 GPU8916: oxili domain powered after %u us (GDSCR=0x%08x)\n",
			    i * 10, v);
			gOP2GPUResult.gdscr = v;
			gOP2GPUResult.powered = true;
			return true;
		}
		IODelay(10);
	}

	gOP2GPUResult.gdscr = v;
	IOLog("OP2 GPU8916: oxili GDSC never asserted PWR_ON (GDSCR=0x%08x) - "
	    "rail not up, GPU left untouched\n", v);
	return false;
}

/*
 * Turn on one GCC branch clock: set ENABLE, then wait for the halt bit to
 * drop. The halt bit is the hardware's own answer to "is it actually
 * running", so this is a measurement and not a hope.
 */
bool
OP2GPU8916::enableBranch(volatile uint32_t *base, uint32_t byteOff,
    const char *name)
{
	uint32_t v = op2_rd(base, byteOff);
	if ((v & CBCR_CLK_ENABLE) && !(v & CBCR_HALT)) {
		IOLog("OP2 GPU8916: %s already running (CBCR=0x%08x)\n", name, v);
		return true;
	}

	op2_wr(base, byteOff, v | CBCR_CLK_ENABLE);

	for (uint32_t i = 0; i < 1000; i++) {
		v = op2_rd(base, byteOff);
		if (!(v & CBCR_HALT)) {
			IOLog("OP2 GPU8916: %s running after %u us (CBCR=0x%08x)\n",
			    name, i * 10, v);
			return true;
		}
		IODelay(10);
	}

	IOLog("OP2 GPU8916: %s never came out of halt (CBCR=0x%08x)\n", name, v);
	return false;
}

/*
 * Enable one branch whose enable bit lives in a register shared with other
 * branches, and whose halt status lives somewhere else entirely. Writing the
 * whole register would clobber the other branches' bits, so it is a
 * read-modify-write of the single bit, and the proof of success is the halt
 * bit clearing -- not the write returning.
 */
bool
OP2GPU8916::enableVoted(uint32_t enableOff, uint32_t mask, uint32_t haltOff,
    const char *name)
{
	uint32_t v = op2_rd(fGccTop, enableOff);
	if (!(v & mask)) {
		op2_wr(fGccTop, enableOff, v | mask);
	}

	for (uint32_t i = 0; i < 1000; i++) {
		uint32_t h = op2_rd(fGccTop, haltOff);
		if (!(h & CBCR_HALT)) {
			IOLog("OP2 GPU8916: %s running after %u us (halt=0x%08x, "
			    "en=0x%08x)\n", name, i * 10, h,
			    op2_rd(fGccTop, enableOff));
			return true;
		}
		IODelay(10);
	}

	IOLog("OP2 GPU8916: %s never came out of halt (halt=0x%08x en=0x%08x)\n",
	    name, op2_rd(fGccTop, haltOff), op2_rd(fGccTop, enableOff));
	return false;
}

/*
 * Read the rate without touching it. gfx3d_clk_src's parent map is
 * {XO 0, GPLL1 1, GPLL2_AUX 2, GPLL0_AUX 3} (gcc-msm8916.c), and its
 * frequency table is 400 MHz = GPLL0_AUX/2, 310 MHz = GPLL2/3,
 * 200 MHz = GPLL0_AUX/4, 19.2 MHz = XO. So the two fields decode directly.
 */
void
OP2GPU8916::reportClock(void)
{
	uint32_t cmd = op2_rd(fGCC, GCC_GFX3D_CMD_RCGR);
	uint32_t cfg = op2_rd(fGCC, GCC_GFX3D_CFG_RCGR);
	uint32_t src = (cfg & (CFG_SRC_SEL_MASK << CFG_SRC_SEL_SHIFT))
	    >> CFG_SRC_SEL_SHIFT;
	uint32_t divField = (cfg & (CFG_SRC_DIV_MASK << CFG_SRC_DIV_SHIFT))
	    >> CFG_SRC_DIV_SHIFT;
	uint32_t div = divField + 1;
	static const char *names[8] = { "xo", "gpll1", "gpll2_aux", "gpll0_aux",
	                                "?", "?", "?", "?" };
	/* Nominal rates of the parents named above, in kHz, so the decode below
	 * is a plain divide. GPLL1 / GPLL2_AUX are left 0 (unknown here) rather
	 * than guessed: printing "?" is the honest answer. */
	static const uint32_t parentKhz[4] = { 19200, 0, 0, 800000 };

	uint32_t khz = 0;
	if (src < 4 && parentKhz[src] != 0) {
		khz = parentKhz[src] / div;
	}

	gOP2GPUResult.clockSrc = src;
	gOP2GPUResult.clockDiv = div;
	IOLog("OP2 GPU8916: gfx3d_clk_src cmd=0x%08x cfg=0x%08x src=%u(%s) "
	    "div=/%u%s%u kHz\n",
	    cmd, cfg, src, names[src], div, khz ? "~" : "?=", khz);
}

/* The measurement: is there an Adreno 306 on the other end of that mapping? */
void
OP2GPU8916::reportIdentity(void)
{
	uint32_t hwv = op2_rd(fGPU, A3XX_RBBM_HW_VERSION);
	uint32_t hwr = op2_rd(fGPU, A3XX_RBBM_HW_RELEASE);
	uint32_t hwc = op2_rd(fGPU, A3XX_RBBM_HW_CONFIGURATION);
	uint32_t st  = op2_rd(fGPU, A3XX_RBBM_STATUS);
	uint32_t ahb = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	gOP2GPUResult.hwVersion = hwv;
	gOP2GPUResult.hwRelease = hwr;
	gOP2GPUResult.hwConfig  = hwc;
	gOP2GPUResult.status    = st;
	gOP2GPUResult.ahbError  = ahb;

	IOLog("OP2 GPU8916: HW_VERSION=0x%08x HW_RELEASE=0x%08x HW_CONFIG=0x%08x\n",
	    hwv, hwr, hwc);
	{
		char busy[160];

		op2_rbbm_busy_names(st, busy, sizeof(busy));
		IOLog("OP2 GPU8916: RBBM_STATUS=0x%08x busy %s "
		    "ahb_error=0x%08x\n", st, busy, ahb);
	}

	/*
	 * The device tree says qcom,chipid = 0x03000600 (a306). HW_VERSION is a
	 * *core* version, not that chipid, so the two are reported side by side
	 * rather than compared: a plausible HW_VERSION (non-zero, not all ones)
	 * is the claim, and the DTB's chipid is what userland is told.
	 */
	if (hwv == 0 || hwv == 0xffffffffU) {
		IOLog("OP2 GPU8916: no plausible HW_VERSION - the block answered but "
		    "is not identifiable; treating stage A as failed\n");
	}
}

/*
 * Soft reset, as a3xx_recover() does it: raise, read back (the read is the
 * barrier that makes the write land before the deassert), lower.
 *
 * This is not ceremony. aboot ran this GPU to draw the boot splash, so the ME
 * may still be running aboot's microcode against aboot's ringbuffer. Writing
 * CP_ME_RAM_* while the ME executes out of that RAM is undefined, and
 * CP_PROTECT would fault packets the ME is already mid-way through. Resetting
 * first is what makes "the ME is halted" true rather than assumed -- and the
 * CP_ME_CNTL read-back afterwards is the proof.
 */
bool
OP2GPU8916::softReset(void)
{
	op2_wr(fGPU, A3XX_RBBM_SW_RESET_CMD, 1);
	(void)op2_rd(fGPU, A3XX_RBBM_SW_RESET_CMD);
	op2_wr(fGPU, A3XX_RBBM_SW_RESET_CMD, 0);

	for (uint32_t i = 0; i < 1000; i++) {          /* 1000 x 10 us = 10 ms */
		uint32_t st = op2_rd(fGPU, A3XX_RBBM_STATUS);
		/*
		 * b505 -- this tests HI_BUSY (bit 0), which is NOT "always on"
		 * and NOT idleness; the old name was wrong and so was the log
		 * line that called this "settled". What the loop actually
		 * waits for is the reset's own read-back to report the block
		 * clocked, and after a SW reset that is the condition this
		 * port has always proceeded on. The behaviour is unchanged
		 * deliberately -- making a load-bearing boot path stricter
		 * without evidence is b496's mistake -- but the line no longer
		 * claims the GPU is idle.
		 */
		if (st & RBBM_STATUS_HI_BUSY) {
			gOP2GPUResult.resetIdleUs = i * 10;
			IOLog("OP2 GPU8916: soft reset settled after %u us "
			    "(RBBM_STATUS=0x%08x, HI_BUSY set)\n", i * 10, st);
			return true;
		}
		IODelay(10);
	}

	IOLog("OP2 GPU8916: RBBM_STATUS never reported idle after soft reset "
	    "(0x%08x) - not programming the block\n",
	    op2_rd(fGPU, A3XX_RBBM_STATUS));
	return false;
}

/*
 * The register programming half of a3xx_hw_init(), in its order, with the
 * a306 branches taken. Every value below is quoted from that function.
 */
void
OP2GPU8916::programBlock(void)
{
	/*
	 * The GPU's AXI/memory-interface clocks are NOT optional.
	 *
	 * These were originally inside the VBIF-tuning flag, on the reasoning
	 * that VBIF "buys nothing yet". That was wrong: vivo.dtb lists six
	 * clocks for kgsl-3d0 and mem_iface_clk is one of them, so this is the
	 * GPU's memory interface, not a tuning knob. With it gated, every VBIF
	 * register reads back 0x00000000 (measured b289: CLKON, ARB_CTL and
	 * GATE_OFF_WRREQ all zero), and the command processor has no clocked
	 * path to memory.
	 *
	 * gcc_bimc_gfx_clk lives in a different GCC page (0x1831024) from the
	 * oxili block, and VBIF is clocked from it.
	 */
	enableBranch(fBimc, GCC_BIMC_GFX_CBCR, "bimc_gfx");
	enableBranch(fBimc, GCC_BIMC_GPU_CBCR, "bimc_gpu");

	/*
	 * VBIF *tuning* is still opt-in (op2_gpu bit 2): limits and QoS
	 * arbitration shape traffic, and it is the one block that hung the bus
	 * before its clock was known.
	 */
	if (fFlags & OP2_GPU_FLAG_VBIF) {
		/*
		 * Force the VBIF clock on before anything else. It reads back
		 * 0x00000000 when we leave it alone (measured b290), i.e. the
		 * clock is dynamically gated, and a dynamically gated VBIF is
		 * exactly how a posted write gets dropped while reads -- which
		 * pull the clock on -- still work. Bit 0 is FORCE_ON, the same
		 * value KGSL writes during init.
		 */
		uint32_t clkon = op2_rd(fGPU, A3XX_VBIF_CLKON);
		if (!(clkon & 1U)) {
			op2_wr(fGPU, A3XX_VBIF_CLKON, clkon | 1U);
			IOLog("OP2 GPU8916: B: vbif clkon 0x%08x -> 0x%08x\n",
			    clkon, op2_rd(fGPU, A3XX_VBIF_CLKON));
		}
		op2_wr(fGPU, A3XX_VBIF_ROUND_ROBIN_QOS, 0x00000003);
		IOLog("OP2 GPU8916: B: vbif 1/3\n");
		op2_wr(fGPU, A3XX_VBIF_OUT_RD_LIM_CONF0, 0x0000000a);
		IOLog("OP2 GPU8916: B: vbif 2/3\n");
		op2_wr(fGPU, A3XX_VBIF_OUT_WR_LIM_CONF0, 0x0000000a);
		IOLog("OP2 GPU8916: B: vbif done\n");
	}

	/*
	 * RBBM tuning + CP_PROTECT are also OPT-IN (op2_gpu_tune=1).
	 *
	 * None of it is required to *load* microcode -- it is all execution-time
	 * tuning (perf counters, AHB error reporting, hang detection, access
	 * protection). And one of these writes is actively dangerous before the
	 * CP is proven alive: RBBM_CLOCK_CTL = 0xaaaaaaaa turns clock gating on,
	 * which can gate the CP's own clock and hang the very writes that
	 * follow. So the default path does the one thing with a decisive test --
	 * put the microcode in and read it back -- and nothing that can stall
	 * the bus first.
	 */
	if (!(fFlags & OP2_GPU_FLAG_TUNE)) {
		IOLog("OP2 GPU8916: B: tuning skipped (op2_gpu bit1 clear)\n");
		return;
	}

	IOLog("OP2 GPU8916: B: rbbm start\n");
	/* Make every block contribute to the GPU-BUSY perf counter. */
	op2_wr(fGPU, A3XX_RBBM_GPU_BUSY_MASKED, 0xffffffff);
	/* Hysteresis for SP and CP idle detection. */
	op2_wr(fGPU, A3XX_RBBM_SP_HYST_CNT, 0x10);
	op2_wr(fGPU, A3XX_RBBM_WAIT_IDLE_CTL, 0x10);
	/* RBBM error reporting: this is what fills RBBM_AHB_ERROR_STATUS. */
	op2_wr(fGPU, A3XX_RBBM_AHB_CTL0, 0x00000001);
	op2_wr(fGPU, A3XX_RBBM_AHB_CTL1, 0xa6ffffff);
	/* Power counters. */
	op2_wr(fGPU, A3XX_RBBM_RBBM_CTL, 0x00030000);
	/* Hang detection, so a hang leaves readable state in RBBM. */
	op2_wr(fGPU, A3XX_RBBM_HANG_INT_CTL, 0x00010fff);
	/* 64-byte cacheline (hardware default is 32-byte, 0x000000e0). */
	op2_wr(fGPU, A3XX_UCHE_CACHE_MODE_CTL, 0x00000001);
	/* Clock gating: a306 (with a305b/a306a) uses 0xaaaaaaaa. */
	op2_wr(fGPU, A3XX_RBBM_CLOCK_CTL, 0xaaaaaaaa);
	/* Performance counters on. */
	op2_wr(fGPU, A3XX_RBBM_PERFCTR_CTL, 0x00000001);
	/*
	 * Interrupts stay masked: see note 6 in the file header. Writing 0 is
	 * itself a deliberate act -- it clears whatever aboot left armed.
	 */
	op2_wr(fGPU, A3XX_RBBM_INT_0_MASK, 0x00000000);
	IOLog("OP2 GPU8916: B: rbbm done\n");

	/* CP access protection: enable, then the 13 windows. */
	op2_wr(fGPU, A3XX_CP_PROTECT_CTRL, 0x00000007);
	for (uint32_t i = 0; i < A3XX_CP_PROTECT_COUNT; i++) {
		op2_wr(fGPU, A3XX_CP_PROTECT(i), kOP2CpProtect[i]);
	}
	IOLog("OP2 GPU8916: B: cp protect done\n");
}

/*
 * Load both microcodes and read them back.
 *
 * The off-by-one that matters: mainline writes CP_ME_RAM_WADDR = 0 and then
 * pushes words 1..n-1, so RAM address k holds file word k+1. Reading back
 * without that shift reports every single word as mismatched, which looks
 * exactly like a dead CP.
 *
 * CP_ME_RAM_RADDR then CP_ME_RAM_DATA reads auto-increment the read address
 * (the downstream KGSL ME-RAM dump relies on it), so one RADDR write is
 * followed by a straight sequence of DATA reads.
 */
void
OP2GPU8916::loadUcode(void)
{
	op2_wr(fGPU, AXXX_CP_DEBUG,
	    CP_DEBUG_DYNAMIC_CLK_DIS | CP_DEBUG_MIU_128BIT_WRITE);

	/* PM4 micro-engine. */
	op2_wr(fGPU, AXXX_CP_ME_RAM_WADDR, 0);
	for (uint32_t i = 1; i < OP2_A300_PM4_WORDS; i++) {
		op2_wr_relaxed(fGPU, AXXX_CP_ME_RAM_DATA, gOP2A300Pm4[i]);
	}
	op2_barrier();

	/* PFP pre-fetch parser. */
	op2_wr(fGPU, A3XX_CP_PFP_UCODE_ADDR, 0);
	for (uint32_t i = 1; i < OP2_A300_PFP_WORDS; i++) {
		op2_wr_relaxed(fGPU, A3XX_CP_PFP_UCODE_DATA, gOP2A300Pfp[i]);
	}
	op2_barrier();

	/* a306/a305/a320 ROQ thresholds, then leave ME halted (note 6). */
	op2_wr(fGPU, AXXX_CP_QUEUE_THRESHOLDS, A306_CP_QUEUE_THRESHOLDS);

	/*
	 * Verify. RAM[k] should equal file word k+1 for k in 0..n-2; the last
	 * RAM word was never written and is not compared.
	 */
	op2_wr(fGPU, AXXX_CP_ME_RAM_RADDR, 0);
	uint32_t bad = 0, firstBad = 0, firstGot = 0;

	for (uint32_t k = 0; k + 1 < OP2_A300_PM4_WORDS; k++) {
		uint32_t got = op2_rd(fGPU, AXXX_CP_ME_RAM_DATA);
		if (got != gOP2A300Pm4[k + 1]) {
			if (bad == 0) {
				firstBad = k;
				firstGot = got;
			}
			bad++;
		}
	}
	/*
	 * PM4 RAM and PFP RAM are separate address spaces (different address
	 * registers select which one), so loading PFP above did not disturb
	 * what this read back.
	 */
	gOP2GPUResult.ucodeBad      = bad;
	gOP2GPUResult.ucodeWant     = OP2_A300_PM4_WORDS - 1;
	gOP2GPUResult.ucodeFirstBad = firstBad;

	IOLog("OP2 GPU8916: PM4 ucode %u words loaded (ver 0x%08x), PFP %u words "
	    "(ver 0x%08x)\n",
	    OP2_A300_PM4_WORDS - 1, gOP2A300Pm4[1],
	    OP2_A300_PFP_WORDS - 1, gOP2A300Pfp[5]);
	if (bad == 0) {
		IOLog("OP2 GPU8916: CP RAM read-back matches all %u words\n",
		    gOP2GPUResult.ucodeWant);
	} else {
		IOLog("OP2 GPU8916: CP RAM read-back differs in %u/%u words, first "
		    "at %u (want 0x%08x got 0x%08x)\n",
		    bad, gOP2GPUResult.ucodeWant, firstBad,
		    gOP2A300Pm4[firstBad + 1], firstGot);
	}
}

/*
 * Read back what we just wrote. A write that reads back as written proves the
 * CP register block is coherent, which is a stronger claim than "no fault
 * was reported" and costs nothing.
 */
void
OP2GPU8916::verifyBlock(void)
{
	uint32_t ok = 0;
	for (uint32_t i = 0; i < A3XX_CP_PROTECT_COUNT; i++) {
		if (op2_rd(fGPU, A3XX_CP_PROTECT(i)) == kOP2CpProtect[i]) {
			ok++;
		}
	}

	gOP2GPUResult.protOk   = ok;
	gOP2GPUResult.protWant = A3XX_CP_PROTECT_COUNT;
	gOP2GPUResult.qthresh  = op2_rd(fGPU, AXXX_CP_QUEUE_THRESHOLDS);
	gOP2GPUResult.cpDebug  = op2_rd(fGPU, AXXX_CP_DEBUG);
	gOP2GPUResult.hwFault  = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2GPUResult.protStatus = op2_rd(fGPU, A3XX_CP_PROTECT_STATUS);
	gOP2GPUResult.meCntlAfter = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2GPUResult.meStatusAfter = op2_rd(fGPU, AXXX_CP_ME_STATUS);
	gOP2GPUResult.status = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2GPUResult.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	IOLog("OP2 GPU8916: CP_PROTECT %u/%u read back, QTHRESH=0x%08x "
	    "(want 0x%08x) CP_DEBUG=0x%08x\n",
	    ok, A3XX_CP_PROTECT_COUNT, gOP2GPUResult.qthresh,
	    A306_CP_QUEUE_THRESHOLDS, gOP2GPUResult.cpDebug);
	IOLog("OP2 GPU8916: CP_ME_CNTL=0x%08x halted=%u ME_STATUS=0x%08x "
	    "HW_FAULT=0x%08x PROTECT_STATUS=0x%08x\n",
	    gOP2GPUResult.meCntlAfter,
	    (gOP2GPUResult.meCntlAfter & CP_ME_CNTL_HALT) ? 1 : 0,
	    gOP2GPUResult.meStatusAfter, gOP2GPUResult.hwFault,
	    gOP2GPUResult.protStatus);
	IOLog("OP2 GPU8916: post-program RBBM_STATUS=0x%08x hi_busy=%u ahb_error=0x%08x\n",
	    gOP2GPUResult.status,
	    (gOP2GPUResult.status & RBBM_STATUS_ALWAYS_ON) ? 1 : 0,
	    gOP2GPUResult.ahbError);
}

/*
 * b352: the b351 register recon dump. OFF -- reading 0x0c07 resets the SoC
 * and kills the boot before any experiment in hwInit() can report. See the
 * note inside hwInit() before turning it back on.
 */
#define A306_RUN_RECON  0

/*
 * b361 ran GRAS_SC_CONTROL and the rest of fd3_emit_restore's unwritten set on
 * two agreeing boots: both runs silent, 4/4 fences, me=0. Kept, switched off,
 * because it is the boot that closed the fragment-side register list.
 */
#define A306_RUN_B361   0
/*
 * b362: fd3's immediate-mode rectlist, the one draw in the reference that needs
 * no vertex shader. See A306_DI_RECTLIST_IMM.
 *
 * Result, two agreeing boots: both runs silent, 4/4 fences, me=0. So the vertex
 * shader is not required to reproduce the failure -- the fragment dies at
 * primitive setup or later, and the entire VS/VPC hypothesis space is closed.
 */
#define A306_RUN_B362   0
/*
 * b363 tried to prove the target reachable with a stream of seven consecutive
 * CP_MEM_WRITEs. The CP ate all 21 dwords and wedged (me=0x20000000, fences
 * 0/4), which is b347/b348's documented mem-write burst -- the boot measured a
 * dead CP, not the buffer. b364 does the same thing as ONE write inside the
 * proven 144-dword stream.
 */
#define A306_RUN_B363   0
/*
 * b364: is the target buffer reachable by the GPU?
 */
#define A306_RUN_B364   0
/*
 * b365: do our writes to the 3D registers stick at all? Never checked -- not
 * one GRAS or RB register has ever been read back in this project.
 */
#define A306_RUN_B365   0
/*
 * b366: re-run the same probe with values that actually land in
 * GRAS_SC_CONTROL's defined fields. b365's 5 and 0xa were all-zero in every
 * field, so its "NO" for that register proved nothing.
 *
 * Result, two identical boots: GRAS_SC_CONTROL reads back 0x10 and 0x100,
 * PC_PRIM_VTX_CNTL 0x240 and 0x0000, RB_MRT0.BUF_BASE 0x12340000 exactly and
 * 0x00001234 as 0x00001230 (the low=4 mask). The block takes writes, b361's
 * write of 0 landed, and RENDER_MODE is not the fault. RB_MODE_CONTROL 0x8081
 * reading 0x8080 is bit 0 not existing (a3xx.xml has no field below bit 7);
 * CP_SCRATCH_REG0 reading 0 is the one loose end -- see b367.
 */
#define A306_RUN_B366   0
/*
 * b367 -- two questions, neither of which adds a packet to the draw stream.
 *
 * 1. The witness was blind where the fault is. b346's pipe_busy_or is an OR
 *    over RBBM_STATUS bits 15..18 only -- VBIF, TSE, RAS, RB, the back of the
 *    pipe. The bits that say whether the primitive was ever *built* are
 *    PC_DCALL(19), PC_VSD(20), VFD(21), VPC(22), SP(24), HLSQ(29) and
 *    GPU_BUSY(31), and not one of them has ever been sampled. The ladder
 *    draws 65,536 points, so the window is long enough to see them.
 *
 * 2. b366's control failed: a type-0 write to CP_SCRATCH_REG0 at dword 98 of a
 *    running ring left the register at 0, while every packet after it in the
 *    same submission executed. This file already records the mechanism (the
 *    b313 note in op2_gpu_ring_append: after a fetch restart the first packet
 *    can be consumed without executing). One submission settles it: write
 *    SCRATCH_REG1 first and SCRATCH_REG0 second, then read both. The register
 *    that holds a value names the packet that ran.
 *
 * RAN, AND IT IS SWITCHED OFF. Two boots, four driver inits each, all
 * identical: pass 0 executed BOTH packets (REG1=0xdead0001, REG0=0xa5a50002)
 * and pass 1 executed only its second (REG0 stayed 0xa5a50002, REG1 became
 * 0xcafe0002). So "the first packet of a submission is dropped" is false --
 * pass 0's first packet ran -- and the passes differ in something other than
 * position, which is not identified. The probe is therefore not a control and
 * cannot be cited either way.
 *
 * Worse, it cost the boot: after the two passes the page draw -- unchanged
 * code, unchanged stream -- went from `fences 4/4` in b366 to `fences 0/4`
 * with `rptr 134->176` (the CP consumed 42 dwords and stopped executing) and
 * the kernel then reset four times in 30 s. That is b285's signature: the PFP
 * fetches, the ME runs nothing. Two extra submissions before the draw are
 * enough to do it, which is the "one trustworthy submission per boot" rule
 * this file already carries.
 */
#define A306_RUN_B367   0

bool
OP2GPU8916::hwInit(void)
{
	gOP2GPUResult.meCntlBefore = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2GPUResult.meStatusBefore = op2_rd(fGPU, AXXX_CP_ME_STATUS);
	gOP2GPUResult.meWasHalted =
	    (gOP2GPUResult.meCntlBefore & CP_ME_CNTL_HALT) ? true : false;
	IOLog("OP2 GPU8916: before: CP_ME_CNTL=0x%08x halted=%u ME_STATUS=0x%08x\n",
	    gOP2GPUResult.meCntlBefore, gOP2GPUResult.meWasHalted ? 1 : 0,
	    gOP2GPUResult.meStatusBefore);

	/*
	 * b351 -- what aboot left behind.
	 *
	 * The boot splash on this phone was rendered by this GPU. So at the
	 * moment this function runs there is, sitting in the register file, a
	 * configuration that demonstrably drives the 3D pipe to completion --
	 * and this driver has never looked at it. Every value programmed since
	 * stage B came from fd3 or from mainline, and no draw has ever
	 * completed: b349 showed the first draw is accepted and never leaves
	 * the pipe, and b350 showed the input handshake was not the reason.
	 *
	 * That is the wrong order to work in. The reference configuration is
	 * on the hardware, and it is about to be overwritten by the first
	 * pipe-window write this boot, so it is read here, before anything
	 * else touches the block.
	 *
	 * Reads only -- nothing below can change the state it measures. The
	 * dump is two ranges: the RB/GRAS register block at 0x0c00, which sits
	 * below the pipe window, and then the 3D block at 0x2000 (PC, VFD, SP,
	 * VPC, HLSQ). The 0x2000 range goes last and in ascending order on
	 * purpose: the one thing known to reset this SoC is touching the pipe
	 * window with the wrong clock, and if that happens the last complete
	 * line names the register that did it.
	 *
	 * What to look for, before reading any single value: registers that
	 * are non-zero here and that this driver never writes at all. Those
	 * are the ones aboot needed and fd3 does not mention -- a block-level
	 * enable, a power or thread control, a threshold. The second thing to
	 * look for is a register where aboot's value and ours disagree in a
	 * field that gates work rather than shaping it.
	 */
	/*
	 * b352: the recon dump is compiled but OFF, and it must stay off until
	 * its range is fixed.
	 *
	 * b351 ran it and the SoC reset inside the *first* line: the log ends
	 *
	 *   b351 dump c00: deafbead 00000000 00000000 00000000 00000000 ...
	 *   b351 dump c08: 00000000 00000000 000000P_ME_CNTL=0x50000001
	 *
	 * i.e. the read at 0x0c07 killed the boot. 0x0c00 is the RB/GRAS
	 * block, which sits below the pipe window and was assumed safe on that
	 * basis; it is not. So "the 3D register file is readable from the CPU"
	 * is false for at least 0x0c07, and a dump that begins at 0x0c00 can
	 * never reach the 0x2000 range it was written for.
	 *
	 * The experiment b352 runs is worth more than the recon: a boot that
	 * resets in hwInit cannot report whether the ME retires CP_ME_INIT.
	 * The range resumes at 0x0c08 -- or, better, at 0x2000 alone -- in a
	 * boot of its own.
	 */
	if (A306_RUN_RECON) {
		static const uint32_t kBase[2] = { 0x0c00U, 0x2000U };
		static const uint32_t kDwords[2] = { 0x100U, 0x300U };

		for (uint32_t b = 0; b < 2U; b++) {
			for (uint32_t i = 0; i < kDwords[b]; i += 8U) {
				const uint32_t r = kBase[b] + i;

				IOLog("OP2 GPU8916 b351 dump %03x: %08x %08x %08x "
				    "%08x %08x %08x %08x %08x\n", r,
				    op2_rd(fGPU, (r + 0U) * 4U),
				    op2_rd(fGPU, (r + 1U) * 4U),
				    op2_rd(fGPU, (r + 2U) * 4U),
				    op2_rd(fGPU, (r + 3U) * 4U),
				    op2_rd(fGPU, (r + 4U) * 4U),
				    op2_rd(fGPU, (r + 5U) * 4U),
				    op2_rd(fGPU, (r + 6U) * 4U),
				    op2_rd(fGPU, (r + 7U) * 4U));
			}
		}
		IOLog("OP2 GPU8916 b351 dump complete\n");
	}

	/*
	 * The soft reset is now OPT-IN (op2_gpu_reset=1), because silicon said
	 * so: with it on, the boot died at this exact point -- the ring's newest
	 * byte ended mid-IOLog right after the two reads above, with no "soft
	 * reset settled" line, and every boot produced only ~7 KB of log.
	 *
	 * It was never needed for the safety property. The reset existed to
	 * guarantee "the ME is halted before we write CP RAM", and the read
	 * above shows the ME is already halted (0x50000000, bit 28) with aboot
	 * having left it that way. Mainline does not reset at first init either;
	 * only a3xx_recover() does. So the honest sequence is: read, verify,
	 * program -- and keep the reset available for a later experiment rather
	 * than paying for it on every boot.
	 */
	uint32_t doReset = 0;
	if (PE_parse_boot_argn("op2_gpu_reset", &doReset, sizeof(doReset)) &&
	    doReset != 0) {
		IOLog("OP2 GPU8916: op2_gpu_reset=%u, doing the soft reset\n",
		    doReset);
		if (!softReset()) {
			gOP2GPUResult.failCode = 1;
			return false;
		}
	}

	/*
	 * Whatever route we took, the precondition for writing CP RAM is the
	 * same, so check it instead of asserting it: writing microcode under a
	 * running ME is exactly the undefined behaviour this guard exists for,
	 * and the cost of finding out is a wedged CP block.
	 */
	uint32_t meCntl = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	if (!(meCntl & CP_ME_CNTL_HALT)) {
		IOLog("OP2 GPU8916: ME is NOT halted (CP_ME_CNTL=0x%08x) - "
		    "refusing to write microcode\n", meCntl);
		gOP2GPUResult.meCntlAfter = meCntl;
		gOP2GPUResult.failCode = 2;
		return false;
	}
	IOLog("OP2 GPU8916: proceeding: CP_ME_CNTL=0x%08x halted=1\n", meCntl);

	programBlock();
	loadUcode();
	verifyBlock();

	gOP2GPUResult.hwInited = true;
	return true;
}

/*
 * ===========================================================================
 * b352 -- CP_ME_INIT, the one packet mainline sends that this port never did.
 * ===========================================================================
 *
 * This is the first experiment in a while that is not a variation on the
 * draw state. It comes from reading the whole of a3xx_hw_init() instead of
 * the parts this driver had already copied, and finding a call at the end
 * that has no counterpart here:
 *
 *     gpu_write(gpu, REG_AXXX_CP_ME_CNTL, 0);      <- clear ME_HALT
 *     return a3xx_me_init(gpu) ? 0 : -EINVAL;
 *
 * a3xx_me_init() appends one CP_ME_INIT packet to the ring, flushes the
 * write pointer, and waits for a3xx_idle(). Every a3xx the Linux kernel has
 * ever driven gets this packet on every hardware init. This port has
 * CP_ME_INIT in its own header comment, listed as "stage C's problem"
 * (line 6) and described at line 49 -- and it has never emitted it. The
 * header comment says the ME is "loaded and verified with the ME left
 * halted", and stage C unhalts it and submits without ever coming back for
 * the init.
 *
 * Why this is the right thing to test now, in one paragraph. b349
 * established the shape of the failure with a pipe-drain probe: the first
 * draw is accepted (F2 lands, 4/4) and never leaves the pipe, and a second
 * draw blocks at CP_DRAW_INDX (2/4) on both boots with the vertex counts
 * swapped. A draw that is *accepted* and never *dispatched*, followed by a
 * draw that cannot even be accepted, is what a ring-out queue that never
 * drains looks like from the ring. The ME is the block that owns that
 * queue, and CP_ME_INIT is the packet that initialises the ME: it is the
 * last thing a3xx_hw_init() does, and it is the only packet in the whole
 * init sequence that this port omits. A ME that was never initialised would
 * still execute CP_MEM_WRITE and CP_EVENT_WRITE -- ME-local memory traffic,
 * which is all this driver has ever proven works -- and could stall the
 * first packet that has to be forwarded to the 3D front end. That is the
 * shape of the observed asymmetry: the CP is demonstrably alive, and only
 * the draw stalls.
 *
 * The payload is mainline's, verbatim (a3xx_gpu.c:87-112), because the
 * point of the experiment is "does the packet a working driver sends change
 * the outcome", not "can this port guess the payload". If the guess were
 * wrong the experiment would answer nothing about the hypothesis.
 *
 * The a2xx version of this packet (a2xx_gpu.c) is 18 dwords and carries
 * field comments -- "All fields present (bits 9:0)", "Maximum Contexts",
 * "Write Confirm Interval", "Vertex and Pixel Shader Start Addresses in
 * instructions". The a3xx version is 17. The comments below are prefixed
 * "a2xx:" and name the field a2xx has at that position; the alignment is an
 * inference from the two payloads' shapes (17 = 18 minus the shader-start
 * field, with the tail matching field for field), it is not stated in
 * mainline, and it changes nothing about the experiment -- the values sent
 * are mainline's, byte for byte.
 *
 * The ordering follows mainline: the packet is appended after the ring is
 * armed and after the ME is unhalted, and it is submitted on its own so the
 * result is one unambiguous fact -- did the ME retire its own init packet.
 *
 * b352 RAN THIS AND IT RETIRED, on both boots:
 *
 *   C2: b352 me_init: 18 dwords at ring[0], rptr=18 (want 18) after 0 ms,
 *       wptr=18 me=0x00000001 me_status=0x84aeb4b0 -> RETIRED
 *   C2: ME unhalt 0x00000001 -> 0x00000000 (halted=0)
 *       ME_STATUS 0xb0193250 -> 0x84aeb4b0
 *
 * -- and the draw question was not answered, because the experiment was
 * confounded. Putting 18 dwords at ring[0] pushed everything after it 18
 * dwords up the ring: C2's tail moved 5 -> 23 and the C3 indirect buffer
 * ended at WPTR 29 instead of 11. The 2b state stage then rewinds, and the
 * rewind does not go to 0 -- it rounds RPTR *up to the next 16-dword
 * boundary* (b350: 11 -> 16, b352: 29 -> 32). 2b's stream carries a fixed
 * 16-dword sacrificial head sized for that 16, so with the CP resuming at
 * 32 it began 16 dwords into the real stream, mid-packet:
 *
 *   C3S: rewind: RPTR 29 -> 32 (RB_CNTL=0x0800000c), primer at 19
 *   C3S: submitting 117 dwords at ring[19] (head 16 sacrificial, ...)
 *   C3S: fences 0/8 ... RPTR=136 WPTR=136
 *   C3D: 2b landed 0/8 fences - not programming draw state
 *   C3Y: 2c landed 0/4 groups - not drawing
 *
 * So the ladder never ran, and b352 says nothing about the draw. The 18
 * dwords are the confound, and they are the thing to remove.
 *
 * b353 keeps CP_ME_INIT and removes the confound: the packet moves into its
 * own indirect buffer, and the ring gets a three-dword CP_INDIRECT_BUFFER
 * pointing at it. Three dwords instead of eighteen is not cosmetic -- it is
 * chosen so the ring's end pointer lands back on b350's numbers exactly:
 *
 *   b350   C2 at ring[0..4],  WPTR 5,  C3 IB at ring[5..7],  WPTR 11
 *   b353   C2 at ring[3..7],  WPTR 8,  C3 IB at ring[8..10], WPTR 11
 *
 * WPTR is 11 either way, so 2b's rewind still rounds 11 -> 16 and its fixed
 * 16-dword head is still exactly right. Every stage downstream of C2 is
 * therefore byte-for-byte the b350 configuration, and the ladder runs.
 *
 * The indirect buffer also buys a better witness. RPTR >= 3 only proves the
 * ring packet was consumed; the ME could have skipped the buffer. So the
 * buffer ends with a CP_MEM_WRITE of its own magic, after CP_ME_INIT:
 * the word landing is proof the ME executed the init and kept going, and it
 * is a fact about the *packet*, not about the ring pointer.
 *
 *   witness lands        CP_ME_INIT executed. The ladder then answers the
 *                        draw question with the init in place.
 *   witness missing,
 *   C2 magic lands       the indirect buffer was not executed. The ring
 *                        packet was fetched (C2 continued) and the buffer
 *                        was skipped -- an IB-at-arm problem, and the next
 *                        experiment is where to put the IB, not the ME.
 *   neither lands        the ring did not run at all; read the C2 lines.
 */
#define A306_RUN_ME_INIT        1
#define A306_ME_INIT_DWORDS     17U
/* Status-page dword the me_init indirect buffer writes when it executes. */
#define A306_ME_INIT_WIT_DW     120U
#define A306_ME_INIT_WIT       0x1e17c0deU

static uint32_t
op2_cp_me_init(volatile uint32_t *ring, uint32_t w)
{
	static const uint32_t kInit[A306_ME_INIT_DWORDS] = {
		0x000003f7,     /* a2xx: "all fields present (bits 9:0)"    */
		0x00000000,
		0x00000000,
		0x00000000,     /* -- a2xx has eight register-offset        */
		0x00000080,     /*    fields here; a3xx values differ and   */
		0x00000100,     /*    mainline does not name them, so       */
		0x00000180,     /*    neither does this file                */
		0x00006600,
		0x00000150,
		0x0000014e,
		0x00000154,
		0x00000001,     /* a2xx: maximum contexts                   */
		0x00000000,     /* a2xx: write confirm interval             */
		0x00000000,     /* a2xx: NQ / external memory swap          */
		0x00000000,     /* a2xx: protected-mode error checking      */
		0x00000000,     /* a2xx: header dump address                */
		0x00000000      /* a2xx: header dump size                   */
	};

	ring[w++] = cp_type3_packet(CP_ME_INIT_OP, A306_ME_INIT_DWORDS);
	for (uint32_t i = 0; i < A306_ME_INIT_DWORDS; i++) {
		ring[w++] = kInit[i];
	}
	return w;
}

/*
 * Stage C2: ringbuffer, and one packet that proves the CP executed it.
 *
 * The whole translation layer that a normal driver would need here is gone,
 * because b284 measured both GPU SMMU context banks in bypass
 * (SCTLR = 0x30000000, M = 0, TTBR0 = 0). So the ring lives at a plain
 * PHYSICAL address and CP_RB_BASE gets that address directly -- no page table,
 * no iova allocator, no SMMU programming.
 *
 * The packet is CP_MEM_WRITE rather than CP_EVENT_WRITE(CACHE_FLUSH_TS) on the
 * reference's evidence: CACHE_FLUSH_TS never retires with the 3D pipe
 * uninitialised, so it would look like a hang with a perfectly healthy CP.
 *
 * Order matters in one place: the packet goes into the ring BEFORE the ME is
 * unhalted, so the ME can never fetch 0xaa filler as an opcode.
 */
/*
 * Run the SMMU context-bank measurement if it has not been run, and report
 * whether the GPU is emitting physical addresses.
 *
 * Why this exists (b496): ringStart()'s precondition was "the context banks
 * were measured and are in bypass", and the only thing that ever measured
 * them was the TZ probe, gated on OP2_GPU_FLAG_TZ. So `op2_gpu=0x41`
 * (probe + ring, no TZ) asked for a ring whose precondition could never be
 * satisfied, and -- because the RING block was nested inside the TZ block --
 * ringStart() was never even called. No line was printed. A boot was spent
 * learning that a flag which reads `ring=1` in the log had never run.
 *
 * A precondition that is a measurement must be obtainable by whoever needs
 * it, not by whoever happens to run first.
 *
 * Cost note: the SMMU's own clocks must be running before the read. b283
 * stopped mid-line at exactly that point without them, so this is not
 * defensive coding -- it is the difference between a log and a reset.
 */
bool
OP2GPU8916::ensureBypass(void)
{
	if (gOP2TZ.cbRan) {
		return !(gOP2TZ.cbSctlr[0] & OP2_CB_SCTLR_M) &&
		       !(gOP2TZ.cbSctlr[1] & OP2_CB_SCTLR_M);
	}

	if (!gOP2TZ.secRan) {
		IOLog("OP2 GPU8916 C2: measuring the context banks on demand "
		    "(the TZ flags did not ask for it)\n");
		op2_gpu8916_probe_tz();
		op2_gpu8916_sec_setup();
	}
	if (!enableVoted(GCC_VOTED_ENABLE, GCC_SMMU_CFG_MASK,
	    GCC_SMMU_CFG_HALT, "smmu_cfg") ||
	    !enableVoted(GCC_VOTED_ENABLE, GCC_GFX_TCU_MASK,
	    GCC_GFX_TCU_HALT, "gfx_tcu")) {
		IOLog("OP2 GPU8916 C2: SMMU clocks not running - cannot "
		    "measure the context banks\n");
		return false;
	}
	op2_gpu8916_read_cb();

	return !(gOP2TZ.cbSctlr[0] & OP2_CB_SCTLR_M) &&
	       !(gOP2TZ.cbSctlr[1] & OP2_CB_SCTLR_M);
}

bool
OP2GPU8916::ringStart(void)
{
	/*
	 * Idempotent. Two callers now: the boot flag, and fillSurface()'s lazy
	 * start. A second call must not reallocate a ring the CP is reading.
	 */
	if (gOP2C2.ran) {
		return true;
	}

	/*
	 * Precondition, MEASURED rather than assumed: with a context bank
	 * translating, the addresses below would be read as iovas and the CP
	 * would fault on its very first fetch -- which looks exactly like a
	 * bad packet. Refusing here keeps the two failures distinguishable,
	 * and ensureBypass() obtains the measurement instead of demanding
	 * that some other flag already did.
	 */
	if (!ensureBypass()) {
		IOLog("OP2 GPU8916 C2: contexts are not in bypass (cbRan=%u "
		    "sctlr0=0x%08x sctlr1=0x%08x) - NOT starting the ring\n",
		    gOP2TZ.cbRan ? 1 : 0, gOP2TZ.cbSctlr[0], gOP2TZ.cbSctlr[1]);
		return false;
	}

	/*
	 * Both buffers must be physically contiguous: the CP has no way to
	 * follow a scatter list.
	 */
	fRingVirt = IOMallocContiguous(A306_RB_BYTES, PAGE_SIZE, &fRingPhys);
	fStatusVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE, &fStatusPhys);
	if (fRingVirt == NULL || fStatusVirt == NULL) {
		IOLog("OP2 GPU8916 C2: contiguous alloc failed (ring=%p "
		    "status=%p)\n", fRingVirt, fStatusVirt);
		return false;
	}
	gOP2C2.allocated = true;
	gOP2C2.ringPhys = (uint32_t)fRingPhys;
	gOP2C2.ringBytes = A306_RB_BYTES;
	gOP2C2.statusPhys = (uint32_t)fStatusPhys;

	/*
	 * 0xaa filler is KGSL's convention, so a stray fetch is recognisable.
	 * The status page is zeroed so the magic cannot be confused with a
	 * stale read of uninitialised memory.
	 */
	/*
	 * Fill with CP_NOP packets, not 0xaa.
	 *
	 * 0xaa was KGSL's convention for "a stray fetch is recognisable", and it
	 * is recognisable -- as a TYPE-2 packet. 0xaaaaaaaa has bits 31:30 = 10
	 * (type 2 = "skip N dwords") and a count field of 0x2aaa, i.e. 10,922
	 * dwords. A CP that reads filler therefore does not fault: it silently
	 * skips most of the ring, which is a very good way to have the ME look
	 * busy forever while nothing executes. Filler that is a legal no-op
	 * packet cannot do that.
	 */
	uint32_t *ring = (uint32_t *)fRingVirt;
	for (uint32_t i = 0; i < A306_RB_DWORDS; i += 2) {
		ring[i] = cp_type3_packet(CP_NOP_OP, 1);
		ring[i + 1] = 0;
	}
	/*
	 * NOT zero: pre-fill with a pattern. A zero-filled status page cannot
	 * distinguish "the GPU wrote nothing" from "the GPU wrote 0", and a
	 * wrong CP_MEM_WRITE address format writes exactly 0 (it takes our
	 * value field as ADDR_HI and finds no data words). That blind spot is
	 * why the pattern is here.
	 */
	uint32_t *st32 = (uint32_t *)fStatusVirt;
	for (uint32_t i = 0; i < PAGE_SIZE / 4; i++) {
		st32[i] = A306_FILL;
	}
	op2_flush_dcache((vm_offset_t)fRingVirt, A306_RB_BYTES);
	op2_flush_dcache((vm_offset_t)fStatusVirt, PAGE_SIZE);

	/*
	 * CP_MEM_WRITE carries a 32-BIT address on a3xx: header, address,
	 * value. This was measured, not assumed -- b292 sent both forms into a
	 * page pre-filled with a pattern, and the 64-bit form (addr_lo,
	 * addr_hi, value) wrote ZERO while this one wrote the right value.
	 * That is a regression this comment exists to prevent: b287 "fixed" a
	 * correct packet into the 64-bit form and the writes silently stopped
	 * landing. See the packet-2 comment below for the whole history.
	 */

	/*
	 * Packet 1: a TYPE-0 register write to CP_SCRATCH_REG0.
	 *
	 * This is the discriminator, and it is borrowed from the reference's
	 * G0 "write probe", which used exactly this to prove the CP executes
	 * (their line: type 0 -> SCRATCH_REG0, then readGPU(0x578)).
	 *
	 * Why it matters: a scratch register is GPU-internal, so this write
	 * never touches VBIF or DRAM. If it lands while the memory writes do
	 * not, the ME is running and the problem is the memory path. If it
	 * does not land either, the ME is not executing and no amount of VBIF
	 * work will help.
	 *
	 * Type-0 header: bits 31:30 = 0 (type), bits 29:16 = dwords-after minus
	 * one, bits 15:0 = register offset in DWORDS (0x578, not 0x15e0).
	 */
	op2_wr(fGPU, A3XX_CP_SCRATCH_REG0, 0);

	/*
	 * b355: nothing is prepended here any more.
	 *
	 * b352 put CP_ME_INIT inline at ring[0] (18 dwords) and b353/b354 put
	 * an indirect buffer there (3 dwords). Both moved the ring's end
	 * pointer before stage 2b, and b354 showed that is fatal on its own:
	 * with the packet removed and only the three dwords of IB left, 2b
	 * still landed 0/8 -- so the packet was never the problem, the pointer
	 * was. 2b's 16-dword head is correct only when the ring ends at 11,
	 * which is where b350 left it.
	 *
	 * So the ring goes back to b350's geometry exactly, and CP_ME_INIT
	 * moves into stage C3's indirect buffer instead, where it costs the
	 * ring zero dwords (see op2_c3_ib).
	 */
	ring[0] = (0U << 30) | (0U << 16) |
	    A3XX_CP_SCRATCH_REG0_DW;
	ring[1] = A306_MAGIC;

	/*
	 * Packet 2: CP_MEM_WRITE with a 32-BIT address -- header, address,
	 * value. This is the form that works on a3xx, and it is the same
	 * shape our a4xx driver uses.
	 *
	 * b292 settled it by sending both forms side by side into a page
	 * pre-filled with 0xdeadbeef:
	 *
	 *   64-bit (addr_lo, addr_hi, value) -> 0x00000000
	 *   32-bit (addr, value)             -> 0xbeef5678  (correct)
	 *
	 * The 64-bit form wrote ZERO, not nothing: with only two payload
	 * dwords the CP takes them as ADDR_LO and ADDR_HI and finds no data
	 * words. That is why a zero-filled status page could never have told
	 * the two apart -- and why the page is pre-filled with a pattern.
	 *
	 * History worth keeping: b285/b286 already sent this correct 2-dword
	 * form and still saw nothing, because the ME was not executing at all
	 * (the memory-interface clock was gated). The packet was never the
	 * original fault; it became one when b287 "fixed" it to 64-bit.
	 */
	ring[2] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ring[3] = (uint32_t)fStatusPhys;
	ring[4] = A306_MAGIC3;
	op2_flush_dcache((vm_offset_t)fRingVirt, 5 * 4);

	op2_wr(fGPU, AXXX_CP_RB_CNTL,
	    (A306_RB_BUFSZ & 0x3fU) | CP_RB_CNTL_NO_UPDATE);
	op2_wr(fGPU, AXXX_CP_RB_BASE, (uint32_t)fRingPhys);
	/*
	 * CP_RB_RPTR is read-only; the writable pointer is CP_RB_RPTR_WR behind
	 * CP_RB_CNTL.RPTR_WR_EN. Writing 0 to the status register here looked
	 * right for eleven boots and did nothing -- see op2_gpu_rewind().
	 */
	{
		uint32_t was = op2_gpu_rewind(fGPU);
		gOP2C2.rptrBefore = was;
		gOP2C2.rptrAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		IOLog("OP2 GPU8916 C2: ring rewound: RPTR %u -> %u\n",
		    was, gOP2C2.rptrAfter);
	}

	gOP2C2.rbBase = op2_rd(fGPU, AXXX_CP_RB_BASE);
	gOP2C2.rbCntl = op2_rd(fGPU, AXXX_CP_RB_CNTL);
	IOLog("OP2 GPU8916 C2: ring 0x%08x %u B, status 0x%08x; "
	    "RB_BASE=0x%08x RB_CNTL=0x%08x\n",
	    gOP2C2.ringPhys, A306_RB_BYTES, gOP2C2.statusPhys,
	    gOP2C2.rbBase, gOP2C2.rbCntl);

	/*
	 * b355: no separate me_init submission any more. The packet is the
	 * first thing inside stage C3's indirect buffer, so it executes before
	 * the 3D reachability sweep and before 2b's state upload, and it costs
	 * this ring nothing -- which b352/b353/b354 showed is the only way it
	 * can be delivered without breaking 2b.
	 */

	/* Publish both packets, then let the ME run: 5 dwords. */
	op2_wr(fGPU, AXXX_CP_RB_WPTR, 5);
	gOP2C2.wptr = op2_rd(fGPU, AXXX_CP_RB_WPTR);

	/*
	 * From here the ring is PROGRAMMED: RB_BASE and RB_CNTL name it, the
	 * WPTR names its end, and appending to it is safe. This is the only
	 * point at which `ran` may become true.
	 *
	 * b496 set it as ringStart()'s FIRST statement, before the
	 * precondition and before the allocation, so `ringUp=1` and
	 * fillSurface()'s gate both read true for a ring that did not exist --
	 * the next submit would have dereferenced a NULL fRingVirt. That is a
	 * latent kernel NULL write, not just a misleading number.
	 *
	 * "Programmed" and "proved" are different questions: `ran` answers the
	 * first, and the fences answer the second.
	 */
	gOP2C2.ran = true;
	IOLog("OP2 GPU8916 C2: ring PROGRAMMED (0x%08x %u B) - a submit is "
	    "safe from here\n", gOP2C2.ringPhys, A306_RB_BYTES);

	/*
	 * Unhalt by writing a plain 0, NOT a masked clear.
	 *
	 * The reference port measured this: the halt bits are 27|28, but
	 * clearing only those leaves low bits set (we saw 0x00000002 survive),
	 * and with them set the ME never executes -- the PFP still fetches, so
	 * RPTR advances and the submission looks accepted while no packet runs.
	 * That is exactly what b285 did: RPTR=3, no write, no fault.
	 * Their working driver writes 0 (OP2GPU.cpp:569), so we do too.
	 */
	gOP2C2.meCntlBefore = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C2.meStatusBefore = op2_rd(fGPU, AXXX_CP_ME_STATUS);
	op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();
	gOP2C2.meCntlAfter = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C2.meStatusAfter = op2_rd(fGPU, AXXX_CP_ME_STATUS);
	gOP2C2.submitted = true;
	IOLog("OP2 GPU8916 C2: ME unhalt 0x%08x -> 0x%08x (halted=%u) "
	    "ME_STATUS 0x%08x -> 0x%08x\n",
	    gOP2C2.meCntlBefore, gOP2C2.meCntlAfter,
	    (gOP2C2.meCntlAfter & CP_ME_CNTL_HALT) ? 1 : 0,
	    gOP2C2.meStatusBefore, gOP2C2.meStatusAfter);

	/*
	 * Only the memory write distinguishes "fetched" from "executed": the
	 * PFP prefetches past packets the ME never runs, so RPTR moving is not
	 * evidence of anything. That is precisely how the reference port's
	 * early CP_NOP / IB+fence milestones were wrong.
	 */
	for (uint32_t i = 0; i < 200; i++) {
		op2_flush_dcache((vm_offset_t)fStatusVirt, 64);
		uint32_t v = *(volatile uint32_t *)fStatusVirt;
		gOP2C2.statusWord = v;
		if (v == A306_MAGIC3) {
			gOP2C2.magicSeen = true;
			break;
		}
		IODelay(1000);
	}

	gOP2C2.rptrAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
	gOP2C2.wptrAfter = op2_rd(fGPU, AXXX_CP_RB_WPTR);

	/*
	 * The discriminator. CP_SCRATCH_REG0 is read by the CPU, so this says
	 * whether the ME executed a packet -- with no dependence on VBIF, the
	 * SMMU, or DRAM.
	 */
	gOP2C2.scratchValue = op2_rd(fGPU, A3XX_CP_SCRATCH_REG0);
	gOP2C2.scratchOk = (gOP2C2.scratchValue == A306_MAGIC);

	/*
	 * And the same memory word through an UNCACHED mapping: ml_io_map
	 * yields device memory, so this read reaches DRAM with no CPU cache in
	 * the way. Cached and uncached disagreeing means the GPU did write and
	 * our cache maintenance was the liar; agreeing means nothing was ever
	 * written.
	 */
	volatile uint32_t *stUnc = (volatile uint32_t *)ml_io_map(
	    (IOPhysicalAddress)fStatusPhys, PAGE_SIZE);
	gOP2C2.statusUncached = (stUnc != NULL) ? stUnc[0] : 0xffffffffU;
	gOP2C2.statusUncached2 = (stUnc != NULL) ? stUnc[1] : 0xffffffffU;
	gOP2C2.statusWord2 = st32[1];

	gOP2C2.rbStatus = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2C2.hwFault = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2C2.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	gOP2C2.vbifClkon = op2_rd(fGPU, A3XX_VBIF_CLKON);
	gOP2C2.vbifGateOffWr = op2_rd(fGPU, A3XX_VBIF_GATE_OFF_WRREQ);
	gOP2C2.vbifArbCtl = op2_rd(fGPU, A3XX_VBIF_ARB_CTL);
	gOP2C2.intStatus = op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS);

	IOLog("OP2 GPU8916 C2: scratch=0x%08x exec=%u | mem cached=0x%08x "
	    "uncached=0x%08x want=0x%08x fill=0x%08x | RPTR=%u WPTR=%u\n",
	    gOP2C2.scratchValue, gOP2C2.scratchOk ? 1 : 0,
	    gOP2C2.statusWord, gOP2C2.statusUncached, A306_MAGIC3,
	    A306_FILL, gOP2C2.rptrAfter, gOP2C2.wptrAfter);
	IOLog("OP2 GPU8916 C2: RBBM=0x%08x HW_FAULT=0x%08x AHB_ERR=0x%08x "
	    "INT0=0x%08x VBIF_CLKON=0x%08x GATE_OFF_WRREQ=0x%08x ARB_CTL=0x%08x\n",
	    gOP2C2.rbStatus, gOP2C2.hwFault, gOP2C2.ahbError, gOP2C2.intStatus,
	    gOP2C2.vbifClkon, gOP2C2.vbifGateOffWr, gOP2C2.vbifArbCtl);

	if (gOP2C2.scratchOk && !gOP2C2.magicSeen) {
		IOLog("OP2 GPU8916 C2: the ME EXECUTES (scratch landed) but no "
		    "memory write lands - the write port is the problem, not "
		    "the CP\n");
	} else if (!gOP2C2.scratchOk) {
		IOLog("OP2 GPU8916 C2: the ME did not even write a scratch "
		    "register - it is not executing, so the memory path is "
		    "not the fault\n");
	} else {
		IOLog("OP2 GPU8916 C2: scratch AND memory both landed - the "
		    "ringbuffer path works end to end\n");
	}

	return gOP2C2.magicSeen && gOP2C2.scratchOk;
}

/* =========================================================================
 * C3 step 2b -- the HLSQ state upload path
 *
 * Two mechanisms are needed before any draw can be described, and neither has
 * ever run on this device:
 *
 *   1. CP_LOAD_STATE, the packet that writes a program or a constant block
 *      into HLSQ's internal store. Nothing about it is visible from the CPU
 *      afterwards -- there is no readback of the instruction store -- so the
 *      only honest instruments are "the CP returned from it" (a fence that
 *      lands after it) and "HLSQ did not raise a fault".
 *
 *   2. CP type-0 writes into the PIPE window. SP_VS_CTRL_REG0 and friends live
 *      at dwords 0x2200-0x22ff, which is the aperture that reset the SoC when
 *      the CPU touched it (b296/b297). They can only be written through the
 *      CP, which is also what freedreno does -- but "freedreno does it" is not
 *      evidence that it works here, so this step proves it separately.
 *
 * The programs below are hand-encoded IR3, and every encoding in them is
 * checked against Mesa's own test vectors (src/freedreno/ir3/tests/disasm.c),
 * not derived from prose:
 *
 *   "end"                  -> 03000000_00000000   (exact test vector)
 *   "mov.f32f32 r0.x, c8.x"-> 20244000_00000020   (exact test vector)
 *
 * which pins the two instructions used here:
 *
 *   mov.f32f32 r0.N, c0.N  -> [N, 0x20244000 | N]
 *   end                    -> [0x00000000, 0x03000000]
 *
 * dword0 carries the source field, dword1 the destination and control bits;
 * an instruction is 8 bytes and one CP_LOAD_STATE NUM_UNIT is 2 dwords, so
 * NUM_UNIT is simply the instruction count (5 here).
 *
 * A point is drawn rather than a triangle on purpose: with DI_PT = POINTS and
 * one vertex there is no vertex buffer, no index buffer and no attribute
 * setup between here and a pixel -- the vertex shader reads its clip position
 * from a constant and the fragment shader reads its colour from a constant.
 * That keeps the first draw's failure surface to the state path itself.
 * ========================================================================= */
#define CP_LOAD_STATE_OP            0x30U
#define CP_INVALIDATE_STATE_OP      0x3bU

/*
 * b345 -- fd3_emit_restore()'s non-zero values.
 *
 * The working conclusion for the last dozen boots has been "the state is
 * field-for-field identical to fd3". Reading fd3_emit_restore() end to end
 * for the first time shows that is true only of the register groups this
 * driver thought to compare. fd3 writes nine things that appear nowhere in
 * this file. Four are zero, or equal to the reset value, and are excluded on
 * inspection:
 *
 *   GRAS_SC_CONTROL      0x2072  RENDER_MODE(RB_RENDERING_PASS=0) |
 *                                MSAA_SAMPLES(MSAA_ONE=0) | RASTER_MODE(0)  = 0
 *   GRAS_CL_GB_CLIP_ADJ  0x2044  HORZ(0) | VERT(0)                            = 0
 *   HLSQ_CONST_VS/FS_PRESV_RANGE
 *                        0x2206  STARTENTRY(0) | ENDENTRY(0)                  = 0
 *   PC_VERTEX_REUSE_BLOCK_CNTL / PC_RESTART_INDEX / PC_VSTREAM_CONTROL
 *                                already emitted by 2c
 *
 * Five are not, and this driver has never written any of them:
 *
 *   0x0c81 GRAS_TSE_DEBUG_ECO = 1     TSE is the triangle setup engine, the
 *                                     value is a workaround, and the a3xx
 *                                     XML documents none of it
 *   0x0ee0 UNKNOWN_0EE0       = 3
 *   0x0e43 UNKNOWN_0E43       = 1
 *   0x0f03 UNKNOWN_0F03       = 1
 *   0x0c3d UNKNOWN_0C3D       = 1
 *
 * plus two more from the same function:
 *
 *   0x22d6 SP_VS_PVT_MEM  dword 0 = 0x08000001   (we wrote 0)
 *   0x22e4 SP_FS_PVT_MEM  dword 0 = 0x08000001   (we wrote 0)
 *   CP_INVALIDATE_STATE (0x3b) payload 0x7fff    (never emitted)
 *
 * fd3 emits the invalidate after a WFI and before any state, so it goes
 * first here. The WFI itself is not copied: it is a drain, not a
 * configuration, and this stream already has one before the draw.
 *
 * fd3_emit_restore() is fd3_emit.c:900-1010.
 */
#define A306_D4_RESTORE_SET     1
/*
 * b395 -- CP_INVALIDATE_STATE 0x7fff, fd3's first packet in every batch
 * (fd3_emit.c:821). Kept as its own switch because it is the one packet in the
 * restore set that can discard the program: fd3 re-emits the program after it
 * in the same batch, this driver emits the program in stage 2b and then
 * invalidates here. See the note at the emit site.
 */
#define A306_D4_INVALIDATE_STATE 0
#define A3XX_GRAS_TSE_DEBUG_ECO (0x0c81U)
#define A3XX_UNKNOWN_0EE0       (0x0ee0U)
#define A3XX_UNKNOWN_0E43       (0x0e43U)
#define A3XX_UNKNOWN_0F03       (0x0f03U)
#define A3XX_UNKNOWN_0C3D       (0x0c3dU)
#define A306_PVT_MEM_CTRL       (0x08000001U)

/*
 * b344 asked whether HLSQ/SP state survives a submission boundary, by
 * binding the program inside the drawing submission. Boot 1 returned
 * `fences 2/4` with the fence behind CP_DRAW_INDX missing, which is a
 * different question than b343 could ask but is confounded: between F1 and
 * F2 sit the bind, the HLSQ flush, the wait and the draw, and a stall at any
 * of them loses F2 identically.
 *
 * It was gated off rather than deleted so b345 kept b343's well-measured
 * submission as its control -- b343 retired 4/4 on both boots.
 *
 * b394 TURNED IT BACK ON AND IT WEDGED, SO b344's 2/4 WAS NEVER THE ME_INIT.
 * The reasoning for re-testing it was that b344 ran before CP_ME_INIT (b355),
 * so its 2/4 looked like a pipe that never drained. b394 re-ran the same flag
 * with ME_INIT present and got `fences 2/4` again -- and the witness names the
 * place: `pipe_busy_or=0x00000`, `front19_29=0x400`, i.e. HLSQ is the only
 * block set and no pipe block ever asserted. So the bind block wedges HLSQ by
 * itself, independently of ME_INIT, and the program cannot be moved into the
 * drawing submission this way. The flag stays 0 and the question moves to the
 * invalidate that sits in front of the draw (A306_D4_INVALIDATE_STATE).
 */
#define A306_D4_BIND_IN_DRAW    0
#define CP_STATE_SRC_DIRECT         0U
#define CP_STATE_SRC_INDIRECT       4U   /* SS_INDIRECT */
#define CP_STATE_TYPE_SHADER        0U
#define CP_STATE_TYPE_CONSTANTS     1U
#define CP_STATE_BLOCK_VS           4U   /* SB_VERT_SHADER */
#define CP_STATE_BLOCK_FS           6U   /* SB_FRAG_SHADER */
/*
 * b472 -- the two blocks the texture descriptors live in. adreno_pm4.xml's
 * a3xx CP_LOAD_STATE enum, in full, because it is the only place the whole
 * numbering appears in one piece:
 *
 *   SB_VERT_TEX 0   SB_VERT_MIPADDR 1   SB_FRAG_TEX 2   SB_FRAG_MIPADDR 3
 *   SB_VERT_SHADER 4   SB_GEOM_SHADER 5   SB_FRAG_SHADER 6   SB_COMPUTE 7
 *
 * Note that this independently confirms CP_STATE_BLOCK_VS 4 and
 * CP_STATE_BLOCK_FS 6 above, which were arrived at by measurement.
 */
#define CP_STATE_BLOCK_FS_TEX       2U   /* SB_FRAG_TEX      */
#define CP_STATE_BLOCK_FS_MIPADDR   3U   /* SB_FRAG_MIPADDR  */

#define A306_S2_BASE                0xc3b20000U
#define A306_S2_ALIVE               (A306_S2_BASE + 1U)  /* before the pipe */
#define A306_S2_HLSQ_CTL            (A306_S2_BASE + 2U)
#define A306_S2_HLSQ_VSFS           (A306_S2_BASE + 3U)
#define A306_S2_SP_CFG              (A306_S2_BASE + 4U)
#define A306_S2_VS_SHADER           (A306_S2_BASE + 5U)
#define A306_S2_VS_CONST            (A306_S2_BASE + 6U)
#define A306_S2_FS_SHADER           (A306_S2_BASE + 7U)
#define A306_S2_FS_CONST            (A306_S2_BASE + 8U)
#define A306_S2_FENCES              8U
/*
 * The dead line: b308 landed every fence at ring dword 16 or above and none
 * below, so a submission after a rewind loses its first 64-byte line. It is
 * filled with 4 fences (3 dwords each) plus 2 single-register type-0 writes
 * (2 each) = 16, and the real stream starts at A306_S2_HEAD.
 *
 * Not CP_NOP: b307 and b309 both wedged the CP with a multi-dword CP_NOP at
 * the head (0/8 fences, RPTR stuck at 48, ME busy). Not left stale either:
 * b310 showed the CP re-executing whatever old packets sit there, including a
 * second CACHE_FLUSH_TS.
 */
#define A306_S2_HEAD                16U
#define A306_S2_SCRATCH_DW          60U   /* sacrificial fence target */
/*
 * Fence dword offsets in the status page. Kept clear of dwords 0-15: b305 put
 * fences at 0 and 4 and both read back as the fill while the six at 5-10 landed,
 * which in-order execution says cannot happen unless those two words were
 * overwritten by something else. Moving every fence to the page's second cache
 * line removes that variable, and the raw dump in the log shows what is in the
 * first line instead.
 */
static const uint32_t kFenceDw[A306_S2_FENCES] =
    { 16, 17, 18, 19, 20, 21, 22, 23 };

/*
 * The SP/HLSQ program registers. Every one of these is in the PIPE window
 * (dwords 0x2200-0x22ff), which is the aperture that reset the SoC when the
 * CPU touched it in b296/b297 -- so they are written as CP type-0 packets and
 * never by MMIO. That is also what freedreno does, and it is not optional:
 * CP_LOAD_STATE's destination address comes from these registers, so the
 * upload cannot happen until they are programmed.
 */
#define A3XX_HLSQ_CONTROL_0_REG     (0x2200U)
#define A3XX_HLSQ_CONTROL_1_REG     (0x2201U)
#define A3XX_HLSQ_CONTROL_2_REG     (0x2202U)
#define A3XX_HLSQ_CONTROL_3_REG     (0x2203U)
#define A3XX_HLSQ_VS_CONTROL_REG    (0x2204U)
#define A3XX_HLSQ_FS_CONTROL_REG    (0x2205U)
#define A3XX_SP_SP_CTRL_REG         (0x22c0U)
#define A3XX_SP_VS_CTRL_REG0        (0x22c4U)
#define A3XX_SP_VS_CTRL_REG1        (0x22c5U)
#define A3XX_SP_VS_PARAM_REG        (0x22c6U)
/*
 * b603 -- the three linkage registers the varying needs. Addresses from
 * a3xx.xml / fd3_program.c:262-320 (§7.139); they were derived there and are
 * only named here.
 *
 *   SP_VS_OUT[i]      0x22c7  A_REGID 0:7, A_COMPMASK 8:11 -- what the
 *                             VERTEX stage exports as varying i.
 *   SP_VS_VPC_DST[i]  0x22d0  OUTLOC 0:7 -- where in the VPC's varying
 *                             storage it lands. 8 because r0 is 0..3 and
 *                             the clip position is 4..7.
 *   SP_FS_FLAT_SHAD_MODE_0  0x22e8  one bit per varying; 0 = smooth.
 */
#define A3XX_SP_VS_OUT_REG(i)       (0x22c7U + (i))
#define A3XX_SP_VS_VPC_DST_REG(i)   (0x22d0U + (i))
#define A3XX_SP_FS_FLAT_SHAD_MODE_0 (0x22e8U)
#define A3XX_SP_VS_OBJ_OFFSET_REG   (0x22d4U)
#define A3XX_SP_VS_LENGTH_REG       (0x22dfU)
#define A3XX_SP_FS_CTRL_REG0        (0x22e0U)
#define A3XX_SP_FS_CTRL_REG1        (0x22e1U)
#define A3XX_SP_FS_OBJ_OFFSET_REG   (0x22e2U)
#define A3XX_SP_FS_OUTPUT_REG       (0x22ecU)
#define A3XX_SP_FS_LENGTH_REG       (0x22ffU)

/*
 * Field values, from a3xx.xml (dword offsets, bitfields resolved through their
 * bitset types). Named so the values below can be read rather than decoded:
 *
 *   threadsize  TWO_QUADS = 0, FOUR_QUADS = 1
 *   threadmode  MULTI = 0      instrbuffermode  CACHE = 0, BUFFER = 1
 *   regid 63    the "no register" sentinel ir3 uses (regid(63, 0))
 *
 * b520 -- THIS LINE HAD THE TWO BUFFER MODES THE WRONG WAY ROUND, from b405
 * until now. adreno_common.xml, enum a3xx_instrbuffermode:
 *
 *     <value value="0" name="CACHE"/>   <value value="1" name="BUFFER"/>
 *
 * and its doc block is the part that matters:
 *
 *     BUFFER => execute out of state memory
 *     CACHE  => use available state memory as local cache
 *     NOTE that when CACHE mode, also set CACHEINVALID flag!
 *
 * So the 1U << 1 this file writes everywhere is BUFFER, which is what the
 * comments said even while the table above said otherwise -- and BUFFER means
 * the SP executes out of state memory at OBJ_START, not out of a copy. The
 * table was the thing that was wrong; no value written by this driver ever
 * depended on it (b405 read "CACHE" off the table and wrote bit 1 clear, which
 * is CACHE by the enum, so its arm was the mode it meant to test).
 */
#define A306_HLSQ0  ((1U << 4) | (1U << 6) | (1U << 9) | (1U << 29))
/*
 * b409 -- THE SAME REGISTER WITHOUT THE TWO "I JUST CHANGED IT" BITS.
 *
 * SPSHADERRESTART (9) and SPCONSTFULLUPDATE (29) are not configuration. Per
 * fd3_program.c:230-234 they flush the SP's caches and are only needed when a
 * program or a constant block has just been written -- which is why fd3 puts
 * this register write FIRST in fd3_program_emit and the uploads immediately
 * after it, in one batch.
 *
 * This driver's order is the reverse, and always has been:
 *
 *   stateProbe()   HLSQ_CONTROL_0 with both bits, then 4x CP_LOAD_STATE
 *   drawState()    HLSQ_CONTROL_0 with both bits  <-- flush AFTER the upload
 *   drawPoint()    HLSQ_CONTROL_0 with both bits  <-- flush AFTER the upload
 *   CP_DRAW_INDX
 *
 * So every boot since b343 has loaded the constant blocks and the shader into
 * on-chip memory and then asked the SP to throw its caches away before the
 * draw. That is why nothing uploaded is ever visible:
 *
 *   - the FS executes the program from OBJ_START/GMEM and never the uploaded
 *     copy, in BUFFER mode or CACHE mode (b405, b408);
 *   - the constant read returns zero at base 0 AND base 128, with DST_OFF 0
 *     and 256, after the footprint was corrected (b401, b404, b406, b407);
 *   - the VS's constants at entry 0 are empty too, so the geometry is the
 *     stale register file and not a read position (b407);
 *   - and the shader upload has never been *needed*, because b396 made the FS
 *     fetch from GMEM -- which is why the upload path was never caught.
 *
 * stateProbe() keeps A306_HLSQ0: there the bits are correct, because the
 * uploads follow them in the same submission. The two writes that come after
 * the uploads use this value instead.
 */
#define A306_HLSQ0_STEADY ((1U << 4) | (1U << 6))
/*
 * b410 -- KEEP THE KICK, DROP THE CONSTANT RELOAD.
 *
 * b409 RESULT: clearing BOTH bits from drawState() and drawPoint() WEDGED the
 * draw -- `fences 2/4`, the sample counter never written (0/16, all fill), and
 * the target untouched at 0xa5a5a5a5. So the bits are not decoration: the SP
 * needs them at draw time to start. b409's own verdict line then printed "A
 * CONSTANT ARRIVED" for 0xa5a5a5a5, because the `same == tgtDw` catch-all
 * fires on an untouched target -- that check is fixed above and the fill is
 * now reported as "the draw did not run".
 *
 * The two bits do different things, and b409 removed them together:
 *
 *   SPSHADERRESTART   (9)  "the program was just written"  -> kicks the SP
 *   SPCONSTFULLUPDATE (29) "the constants were just written" -> reloads them
 *
 * Only the second can be what empties constant RAM. So this boot keeps bit 9
 * and drops bit 29 in the two post-upload writes. If the draw runs and c0.x
 * arrives, the flush was SPCONSTFULLUPDATE and the constant path is closed.
 */
#define A306_HLSQ0_KICK  ((1U << 4) | (1U << 6) | (1U << 9))
#define A306_HLSQ1  ((1U << 8) | (63U << 16) | (63U << 24))
#define A306_HLSQ2  ((63U << 2) | (31U << 26))
#define A306_HLSQ3  (63U | (63U << 8) | (63U << 16) | (63U << 24))
#define A306_INSTRLEN   5U      /* instructions in kIr3CopyConst          */
/*
 * b544 -- THE FRAGMENT STAGE'S INSTRUCTION COUNT, AS A KNOB.
 *
 * b543 varied the program's BYTES in every copy the driver writes -- page,
 * block-6 upload, bind upload -- and the output did not move: R stayed 0xbf
 * (c0.z) on all 15 judged arms, including the arms that put 0.5 in each copy
 * in turn. Constants still arrive (b542), so SOMETHING is executing; it is
 * just not at any address or in any copy this driver names.
 *
 * So this boot stops writing programs and asks a different question: does the
 * count in SP_FS_LENGTH_REG govern how much of whatever executes? 1 means the
 * SP may run the FIRST instruction and no more. If that changes the output,
 * the register is live, and the executing program is bounded by something we
 * control -- which locates it without needing to know its address. If it is
 * inert too, then no FS state this driver writes governs the fragment stage,
 * and the box is being drawn by a submission we have not found.
 *
 * ONE REGISTER. FS_CTRL0's own SHADERLENGTH field stays at A306_INSTRLEN, so
 * this is a test of SP_FS_LENGTH_REG and not of the pair. The VS length is
 * untouched. The program bytes are b543's, unchanged.
 *
 * WHY 1 AND NOT 4: truncating only the `end` (length 4) leaves every register
 * write intact and would produce the SAME output whether the register were
 * live or not -- a test that cannot fail is not a test. Length 1 removes three
 * of the four moves, so a live register MUST change what lands.
 */
#define A306_FS_LEN_NOW 5U      /* b545 restores 5: b544 ran 1 and was inert */
/*
 * b545 -- THE OFFSET, NOT THE BYTES AND NOT THE COUNT.
 *
 * b544 set SP_FS_LENGTH_REG to 1 and the box did not move: R stayed 0xbf
 * (c0.z) and A stayed 0xff on every pixel. b543 changed the program in all
 * three copies and it did not move either. What both boots DO show is
 * narrower than "nothing runs":
 *
 *   r0.z <- c0.z   lands      (R = 0xbf)
 *   r0.w <- c1.x   lands      (A = 0xff)
 *   r0.x <- 1.0    never lands (B = 0x00)
 *   r0.y <- 1.0    never lands (G is per-pixel garbage, 00/ff)
 *
 * That is instructions 2 and 3 of kIr3FsProbe and NOT its instructions 0 and
 * 1. The program starts at +984 and OBJ_OFFSET says 123 -- so if the SP
 * actually fetches two instructions further in (+1000), it executes exactly
 * instructions 2, 3 and `end`, which is the measurement, and it would explain
 * every null in b543 at once: the bytes we changed at +1000 were changed in a
 * page the SP was not reading from that address.
 *
 * So: declare the program two instructions EARLIER, so that a fetch that
 * starts two in lands on instruction 0. One variable -- the offset. The
 * program is b543's, the constants are b542's, and the count is back to 5.
 *
 * PREDICTION. If the fetch was starting two in, all four moves now execute:
 * r0 = (1.0, 1.0, c0.z, c1.x) -> B=ff G=ff R=bf A=ff = 0xffbfffff, a near-white
 * box. NOT 0xffffffff: R is c0.z = 0.75 = 0xbf, not 1.0. (An earlier draft of
 * this comment said 0xffffffff and the synthetic verdict test caught it.) If it
 * does not move at all, the offset is not the cause, the page is not the
 * source, and the immediate form becomes the remaining explanation.
 */
#define A306_FS_OFF_SHIFT_B545 2U
/*
 * b546 -- THE SAME TWO-INSTRUCTION SHIFT, APPLIED TO THE CONTENT INSTEAD OF
 * TO THE DECLARATION, AND THE FIRST BOOT DERIVED FROM THE VENDORED REFERENCE
 * RATHER THAN FROM THIS DRIVER'S OWN BEHAVIOUR.
 *
 * b545 moved the DECLARED offset (SP_FS_OBJ_OFFSET.SHADEROBJOFFSET 123 -> 121)
 * and nothing moved. Its note concluded "the offset is not the cause". The
 * reference says the offset has two fields and b545 moved the wrong one:
 *
 *   ref/mesa-22.3.6/a3xx.xml:1284  FIRSTEXECINSTROFFSET  bits 0:15
 *   ref/mesa-22.3.6/a3xx.xml:1291  CONSTOBJECTOFFSET     bits 16:24
 *   ref/mesa-22.3.6/a3xx.xml:1292  SHADEROBJOFFSET       bits 25:31
 *
 * FIRSTEXECINSTROFFSET is the ENTRY POINT -- "start executing here" -- and
 * this driver has written 0 there since b343 and has never varied it.
 * SHADEROBJOFFSET is where the object sits, which is what b545 moved. A fetch
 * that starts two instructions late is expressed by the first field, not the
 * second, so b545 did not test the thing it was built to test.
 *
 * AND THE ARITHMETIC NOW NAMES THE PROGRAM. kIr3CopyConst (line 2950) is four
 * movs and an end:
 *
 *   instr 0   r0.x <- c0.x      B = 0x3f
 *   instr 1   r0.y <- c0.y      G = 0x7f
 *   instr 2   r0.z <- c0.z      R = 0xbf
 *   instr 3   r0.w <- c0.w      A = 0xff
 *   instr 4   end
 *
 * Entered at instruction 2 it writes r0.z and r0.w and NOTHING ELSE: R = 0xbf,
 * A = 0xff, B = 0x00, G unwritten. That is byte for byte the output of every
 * boot since b542 -- `0xffbf??00`, R = c0.z on three separate points (b541,
 * b542, arm 6), A on a constant, B always 00, G the per-pixel 00/ff
 * patchwork. It is also why 0x3f and 0x7f (c0.x, c0.y) appear NOWHERE in any
 * histogram this project has taken: instructions 0 and 1 have never executed.
 * (A = c0.w or c1.x is still not separated -- the two have been equal in every
 * sample -- and CopyConst reads c0.w, which is consistent.)
 *
 * WHY THAT IS THE VERTEX PROGRAM. kIr3CopyConst is what drawPrepare() writes
 * at offset 0 of the SHARED page for the VS, and the only way the FS reaches
 * that page is the defect b543 found: op2_c3_shader_bind hard-codes
 * fsObjStart = shaderPhys and overwrites the FS's own pointer. So the FS has
 * been executing the VS's program, two instructions in, and every copy b543
 * rewrote (the FS page, the block-6 upload, the bind upload) was a copy
 * nobody reads.
 *
 * WHAT CHANGES -- ONE NUMBER. Both page copies are written 16 bytes further
 * in and NOT at offset 0. Every register, every length, every upload and
 * every declared offset is untouched, so this is not b545 repeated: b545 moved
 * the declaration and left the bytes where they were, and this moves the bytes
 * and leaves the declaration alone. The two are different variables and the
 * first is now measured.
 *
 * PREDICTION, and each outcome names a different world:
 *
 *   uniform 0xffbf7f3f   the bytes ran and the fetch starts +16 bytes past the
 *                        declared start. R=bf G=7f B=3f A=ff is CopyConst
 *                        executing all four movs, and the patchwork in G/B
 *                        disappearing is the proof r0.x and r0.y are written
 *                        at last. F4b-2a then closes by declaring that start.
 *   R=0x3f, A=0x7f       the FS page is the program, not the shared one: its
 *                        copy is kIr3FsProbeXY, whose tail reads c0.x/c0.y.
 *   unchanged 0xffbf??00 the shift is inert too, the +2 is not an address
 *                        offset, and FIRSTEXECINSTROFFSET becomes the knob.
 *   black / 0x00000000   the SP does read the +0 slot and we just moved the
 *                        program out from under it -- which would mean the
 *                        address IS +0 and the +2 is not a fetch offset at all.
 */
#define A306_PROG_SHIFT_B546 16U
/*
 * b547 -- THE COMPENSATION MOVES FROM THE ADDRESS INTO THE BYTES.
 *
 * b546 moved the program 16 bytes further into the page and the picture MOVED
 * for the first time since b542: dword 0 went 0xffbfff00 -> 0xffbfffff on all
 * 120 arm samples, and 61% of the sampled box became values the histogram does
 * not enumerate -- on screen blue, pink, green, yellow and red, identical on
 * all 9 passes. All 120 arms still agreed, so the NAME still does not select.
 *
 * But b546 has a confound that can be seen without booting it again: it left
 * offset 0 holding whatever was there before, so "the box changed" cannot be
 * separated from "we deleted the program from the address the SP reads". The
 * movement is real; its cause is not named.
 *
 * So this boot compensates in the BYTES and leaves the ADDRESS at 0, which is
 * b545's placement -- the last one whose behaviour is known. The program gets
 * two leading nops, and the two instructions it is worth watching are now the
 * only ones that write a channel this project has never seen:
 *
 *   instr 0   nop
 *   instr 1   nop
 *   instr 2   mov r0.x <- c0.x      B = 0x3f   <- never appeared, any table
 *   instr 3   mov r0.y <- c0.y      G = 0x7f   <- never appeared, any table
 *   instr 4   end
 *
 * The length stays A306_INSTRLEN = 5, so SP_FS_LENGTH_REG, SP_FS_CTRL_REG0's
 * LENGTH, the HLSQ INSTRLENGTH and every packet length are untouched. One
 * variable: the bytes.
 *
 * WHY THIS DISCRIMINATES WITHOUT KNOWING THE OFFSET. If the fetch starts at
 * the declared start, the SP executes nop, nop, mov, mov, end. If it starts
 * two instructions in, it executes mov, mov, end. BOTH give B=0x3f and G=0x7f.
 * The boot therefore does not depend on the offset being 16 -- it only asks
 * whether the bytes we write are the bytes that run, which is the question
 * F4b-2a has been unable to answer for 33 rounds.
 *
 *   B=3f G=7f uniform   the bytes ARE the program. R and A are then unwritten
 *                       and will read as a multi-valued patchwork: that is
 *                       expected, not a failure, and it is the mirror image of
 *                       b542's patchwork in G and B.
 *   unchanged 0xffbf??00 the pad is inert like everything else, and the FS is
 *                       not executing any copy this driver writes -- it is
 *                       reading the VS's kIr3CopyConst, as the arithmetic of
 *                       b546 suggested.
 *   anything else       name every value with its count before concluding.
 *
 * KNOWN AND ACCEPTED: the same program goes to the shared page, which is the
 * VERTEX program, so the clip position becomes (c0.x, c0.y, ?, ?) = (0.25,
 * 0.5) and the box may move or shrink. That is b516 arm 4's predicted
 * signature and it is a second, independent confirmation if it happens -- the
 * geometry moving proves the VS is reading the same page.
 */
#define A306_PROG_SHIFT_B547 0U     /* compensation is in the BYTES, not the address */
#define A306_CONSTLEN   4U      /* vec4 constants uploaded per stage      */
/*
 * b404 -- CONSTFOOTPRINT IS constlen + 1, WHICH IS WHAT fd3 WRITES.
 *
 * fd3_program.c writes, for both stages:
 *
 *     A3XX_SP_FS_CTRL_REG1_CONSTFOOTPRINT(MAX2(fp->constlen + 1, 0))
 *
 * and this driver has written constlen - 1 since b343 -- 3 for a four-vec4
 * program, where fd3 would write 5. It is the last field in the constant path
 * that differs from fd3 at all, and every other explanation has been measured
 * away:
 *
 *   the instruction encoding   re-derived three times from ir3-cat1.xml and
 *                              ir3-common.xml #reg-const (SWIZ 0:1, CONST 2:10)
 *   the upload's placement     DST_OFF 0, 64 and 256 all measured (b397-b399)
 *   the constant base          base 128 and base 0 measured (b401, b402)
 *   the read committing        b401: byte 3 goes 0xff -> 0x00, so it writes
 *   the FS aborting            b400: the immediates after the read execute
 *   CONSTMODE                  fd3 uses 1 only above 256 combined constlen;
 *                              ours is 8 and both registers write 0
 *
 * What is left is that the SP is told the shader's constant footprint is one
 * entry smaller than fd3 says, and a read outside a footprint the SP believes
 * in can return zero without faulting. Both stages move together -- the VS
 * writes the same field, and fd3 writes constlen+1 there too -- though only
 * the FS is observable this boot.
 *
 *   byte 3 = 0x40   c0.x arrived: the footprint was the fault.
 *   byte 3 = 0x00   still zero: the footprint is not it either, and the
 *                   remaining possibility is that CP_LOAD_STATE writes
 *                   nothing at all -- which the FS's INSTRBUFFERMODE can
 *                   then test, by asking the FS to execute out of state
 *                   memory instead of the page.
 */
#define A306_CONSTFOOTPRINT (A306_CONSTLEN + 1U)
/*
 * b411 -- DST_OFF IS 0, and this time it is not a choice.
 *
 * b410 RESULT: bit 29 dropped, bit 9 kept -> the draw ran (`fences 4/4`,
 * 1,204,224 samples) and the store was 0x00ffffff. So SPCONSTFULLUPDATE is not
 * what empties constant RAM either, and by elimination the remaining candidate
 * is SPSHADERRESTART -- which b409 proved is REQUIRED at draw time, so it
 * cannot simply be removed. The only order left is fd3's: assert the restart,
 * then upload, in the same submission, immediately before the draw.
 *
 * For that order the offset has to be fd3's real one, so:
 *
 *   fd3_emit_const writes DST_OFF(regid / 2), and ir3_const.h:47 asserts
 *   `regid + sizedwords <= v->constlen * 4`.
 *
 * constlen is in vec4 and this FS has constlen 4, so the assert bounds regid
 * by 16 DWORDS. An absolute regid of 512 -- which is what this file assumed
 * from b398 on -- fails that assert by construction, and fd3 builds with
 * assertions. regid is STAGE-RELATIVE, the SP adds CONSTOBJECTOFFSET itself,
 * and the FS's first constant is DST_OFF 0.
 *
 * b404 (256) and b406 (0) both stored zero, but both ran while the state was
 * still being discarded after the upload, so neither tested the offset.
 */
#define A306_FS_CONST_DSTOFF    0U
/*
 * b402 -- WHERE THE FS BELIEVES ITS CONSTANT OBJECT STARTS, in vec4 entries of
 * on-chip constant RAM. a3xx.xml, SP_FS_OBJ_OFFSET_REG: "CONSTOBJECTSTARTOFFSET
 * [16:24]: Constant object start offset in on chip RAM, 128bit aligned" -- so
 * the field is at bit 16, it is 9 bits wide, and its unit is 16 bytes. 128 is
 * fd3's value and it is also what the shared VS 0..127 / FS 128..255 split
 * implies, so 128 has been written here since b343 and is not obviously wrong.
 *
 * b401 says it is wrong anyway, or that the field is not what serves the read.
 * b401 put the constant read LAST, into r0.w, after three immediates had set
 * that byte to 0xff: the store was 0x00ffffff UNIFORMLY over all 4,096 dwords.
 * So the read commits, the destination is written, and the value is ZERO for
 * every pixel -- while DST_OFF 0, 64 and 256 have all been measured and the
 * only nonzero constant data in RAM is the VS's c0 at entry 0 and the FS's c0
 * at entry 128. A read that lands on 128 with data at 128 cannot be zero. The
 * FS is therefore reading neither 0 nor 128, or reading something that is not
 * this RAM.
 *
 * b402 points the base at 0 and changes nothing else, so the FS reads the VS's
 * c0 = (0.5, 0.5, 0.0, 1.0), whose .x is 0.5 = 0x80 as UNORM8. That is data
 * this driver knows is in the constant RAM, at an entry the VS itself reads:
 *
 *   byte 3 = 0x80 or 0x7f   the FS reads entry 0. The read path works and the
 *                           FS's own upload at entry 128 is what is invisible.
 *   byte 3 = 0x00           the FS returns zero even for data known to be in
 *                           RAM at entry 0. The fault is not the base.
 *   byte 3 = 0x40           it read the FS's own c0 with a base of 0, which is
 *                           a contradiction and needs its own explanation.
 *
 * Both places that name the base move together -- this define feeds
 * SP_FS_OBJ_OFFSET.CONSTOBJECTOFFSET and HLSQ_FS_CONTROL.CONSTSTARTOFFSET.
 * Leaving one at 128 and the other at 0 would be two different statements
 * about one object, which is a defect on its face (b346, b382).
 */
/*
 * b402 RESULT: base 0 gave 0x00ffffff -- byte for byte the same store as
 * base 128. The base field is therefore NOT the fault, and a read at entry 0
 * -- where this driver itself put the VS's c0 = (0.5, 0.5, 0, 1) -- returns
 * zero. So the constant RAM is empty at draw time whatever address the FS is
 * told to read. b402 also exposed a defect of its own: the base moved in
 * SP_FS_OBJ_OFFSET but drawState() re-writes HLSQ_FS_CONTROL with a hardcoded
 * 128, so the two registers disagreed that boot. That is fixed below -- both
 * places use this define now.
 *
 * b403 tried to answer WHEN the RAM is emptied by re-uploading the FS constant
 * block inside the draw's own submission, 18 dwords before CP_DRAW_INDX. The
 * draw wedged: `fences 3/4`, sample counter 0, target untouched. One packet in
 * front of the draw is enough to lose the draw, so that question cannot be
 * asked that way. The base stays at fd3's 128 and the next question is asked
 * with a field instead -- see A306_CONSTFOOTPRINT.
 */
/*
 * b407 -- BASE 0 AGAIN, NOW WITH BOTH REGISTERS AGREEING.
 *
 * b406 RESULT: DST_OFF 0 with base 128 -- the consistent pair under the
 * stage-relative reading -- stored 0x00ffffff, exactly what DST_OFF 256
 * stored in b404. So BOTH readings of DST_OFF have now failed in the one
 * configuration each makes consistent:
 *
 *   stage-relative   b406: upload at window+0, read at window+0   -> zero
 *   absolute         b404: upload at vec4 128, read at vec4 128   -> zero
 *
 * A base/offset mismatch is therefore excluded under either interpretation,
 * and the remaining split is narrower: either the FS's constant read returns
 * zero wherever it points, or the FS's constant upload never delivers.
 *
 * b402 tested base 0 and got zero, but that boot had the base at 0 in
 * SP_FS_OBJ_OFFSET and 128 in HLSQ_FS_CONTROL, so it does not say which
 * register serves the read -- it is ambiguous, and was recorded as such. All
 * four sites use this define now, so this boot is the clean version.
 *
 * The FS then reads entry 0, where the VS's c0 = (0.5, 0.5, 0.0, 1.0) sits,
 * and whose .x the VS itself reads. DST_OFF goes back to 256 so the FS's own
 * upload cannot overwrite the entry under test:
 *
 *   byte 3 = 0x80 or 0x7f   the FS reads entry 0. The read path works, and
 *                           the FS's own window at 128 is what is empty.
 *                           Next: why type CONSTANTS does not fill it.
 *   byte 3 = 0x00           zero for data this driver knows is in RAM at the
 *                           entry it was told to read: the FS's constant
 *                           read is dead, and no upload can be the fault.
 *   byte 3 = 0x40           it read kFsConst with a base of 0, i.e. the FS
 *                           upload landed at entry 0 and the read works.
 *                           The constant path is then closed, and the
 *                           window is what moved.
 *
 * Both places that name the base move together -- this define feeds
 * SP_FS_OBJ_OFFSET.CONSTOBJECTOFFSET and HLSQ_FS_CONTROL.CONSTSTARTOFFSET.
 * Leaving one at 128 and the other at 0 would be two different statements
 * about one object, which is a defect on its face (b346, b382).
 *
 * b407 RESULT: 0x00ffffff with both registers at 0. The FS returned zero for
 * the VS's c0 -- data this driver uploaded, at the entry the VS itself is
 * supposed to read. So entry 0 is empty too, and the emptiness is not the FS's
 * window: NOTHING is in constant RAM, from either stage.
 *
 * That is a bigger statement than "the FS's base is wrong", and it makes the
 * base irrelevant until the upload question is settled. It is set back to
 * fd3's 128 here because b408's instrument does not read constants at all.
 */
#define A306_FS_CONST_BASE_VEC4 128U
/*
 * b350 -- SP_VS_CTRL_REG1.INITIALOUTSTANDING, the input the SP is promised.
 *
 * fd3_program.c:226 writes
 *
 *     A3XX_SP_VS_CTRL_REG1_INITIALOUTSTANDING(vp->total_in)
 *
 * and `total_in` is the number of input *components* the vertex shader reads
 * (fd3_emit.c:434: `total_in += util_bitcount(vp->inputs[i].compmask)`). This
 * driver wrote 0 there -- CONSTFOOTPRINT's value sat at bit 10, where it
 * belongs, and bits 24:30 were simply left clear.
 *
 * The same count is what VFD_CONTROL_0.TOTALATTRTOVS is set from
 * (fd3_emit.c:472), and this driver's VFD_CONTROL_0 already says 1
 * (`0x08480001`). So the two registers disagreed: the vertex fetch promised
 * the SP one input component and the SP was told zero were outstanding.
 *
 * That is the shape of a pipe that never finishes. The VFD has a value to
 * deliver, the SP has no outstanding-input slot to receive it in, and neither
 * side can make progress -- which is what a 1-vertex draw has looked like
 * since 2c: accepted by the CP, `fences 4/4`, no fragment, and (b349) still
 * in the pipe when the next submission arrives.
 *
 * One component, because the VFD decode writes WRITEMASK 1 (r0.x) -- the same
 * number the fetch control register already carries.
 */
/*
 * b428 -- two components, because the decode now writes r1.x AND r1.y.
 *
 * This number is written in two registers and they must agree: the SP's
 * outstanding-input count (SP_VS_CTRL_REG1.INITIALOUTSTANDING, fd3_program.c:
 * 226 `INITIALOUTSTANDING(vp->total_in)`) and the VFD's promise
 * (VFD_CONTROL_0.TOTALATTRTOVS, fd3_emit.c:472). b350 found this register at
 * 0 while the VFD promised 1, and a pipe with a value to deliver and no
 * outstanding slot to deliver it into is the shape of "accepted, 4/4, no
 * fragment" that this project has spent dozens of boots on.
 *
 * So the two are derived from one define. A const-fill decode delivers one
 * component and says 1; a real float32x2 fetch delivers two and says 2.
 */
/*
 * b503 -- OFF, and this is a bisection rather than a preference.
 *
 * b502's control proved the draw hangs wherever it is pointed: the same
 * 138-dword stream into a 16 KB page the driver owns, prefilled 0xcdcdcdcd,
 * returned `fences 3/4 changed 0/4096 first 0xcdcdcdcd` -- F0/F1/F2 landed,
 * F3 (behind CP_WAIT_FOR_IDLE) did not, no fault, CP unhalted. So the fault is
 * in the draw and not in surface 2, which had never been tested.
 *
 * The next split is the vertex data. With the fetch ON the SP takes x and y
 * from the buffer through VFD_DECODE; if the decode is misconfigured the
 * positions are not the floats that were written, and a rasteriser handed a
 * NaN or an out-of-range position is the classic way to hang a pipe without
 * faulting it. With the fetch OFF the SP takes the position from c0, a
 * constant this driver has been writing since b325, and the VFD is out of the
 * question entirely.
 *
 * Every dependent field moves with this one (A306_VS_TOTAL_IN, the program,
 * the fetch address, VFD_CTL0 and the decode), so it is a whole coherent
 * configuration and not a single register poked in isolation.
 *
 *   control retires, pixels appear   the vertex fetch or decode is the hang
 *   control still 3/4                the vertex path is exonerated and the
 *                                    fault is in the state group or the draw
 *
 * b503's ANSWER was the second: byte-identical stream (start=6245 w=138) and
 * byte-identical outcome (3/4) with the fetch off. The vertex path is
 * exonerated, so this is restored to b380's value. That matters because b508
 * is trying to REPRODUCE b380 -- the only boot in this project's history that
 * ever produced fragments -- and a bisection flag left flipped is exactly the
 * kind of unrecorded difference that makes a reproduction attempt fail for a
 * reason that has nothing to do with the hypothesis.
 */
#define A306_D4_VS_FETCH 1
#define A306_VS_TOTAL_IN (A306_D4_VS_FETCH ? 2U : 1U)
/*
 * b429 -- the primitive. This is the ONE define that decides whether the panel
 * gets a square or a shape, and it changes exactly one field of exactly one
 * packet: VGT_DRAW_INITIATOR's PRIM_TYPE. With it clear the stream is b428's,
 * byte for byte, which is what makes "the shape changed" attributable.
 *
 * The vertex buffer and the index bound are NOT gated: three vertices are
 * fetched either way, and with PRIM_TYPE 9 the rasteriser would draw three
 * points instead of one triangle. So a boot with this clear is a control that
 * answers "did the vertices change or only the primitive".
 */
#define A306_D4_TRIS 1


/*
 * A type-0 packet writes consecutive registers: bits 31:30 = 0, bits 29:16 =
 * (dwords after the header) - 1, bits 15:0 = register offset in DWORDS.
 */
static uint32_t
op2_c3_type0(uint32_t *ring, uint32_t w, uint32_t regDw,
    const uint32_t *vals, uint32_t n)
{
	ring[w++] = (0U << 30) | ((n - 1U) << 16) | (regDw & 0xffffU);
	for (uint32_t i = 0; i < n; i++) {
		ring[w++] = vals[i];
	}
	return w;
}

/*
 * mov r0.{x,y,z,w} <- c0.{x,y,z,w}; end. Five instructions, ten dwords.
 * r0 is HPOS in a vertex shader and COLOR0 in a fragment shader, so the same
 * program is legal in both blocks -- which is itself a small check: if the
 * upload only worked for one block, the two fences would disagree.
 */
static const uint32_t kIr3CopyConst[10] = {
	0x00000000U, 0x20244000U,   /* mov.f32f32 r0.x, c0.x */
	0x00000001U, 0x20244001U,   /* mov.f32f32 r0.y, c0.y */
	0x00000002U, 0x20244002U,   /* mov.f32f32 r0.z, c0.z */
	0x00000003U, 0x20244003U,   /* mov.f32f32 r0.w, c0.w */
	0x00000000U, 0x03000000U,   /* end                   */
};

/*
 * b428 -- the same program with the position taken from the VERTEX instead of
 * the constant. Ten dwords, five instructions, exactly kIr3CopyConst's length,
 * so every length and offset register in the submission is untouched and the
 * program is the only variable.
 *
 *   mov.f32f32 r0.x, r1.x      <- the fetched vertex
 *   mov.f32f32 r0.y, r1.y      <- the fetched vertex
 *   mov.f32f32 r0.z, c0.z      depth, still from the constant (0.0)
 *   mov.f32f32 r0.w, c0.w      1/w, still from the constant (1.0)
 *   end
 *
 * r1 is where VFD_DECODE(0).REGID says the attribute goes: regid(1,0) = 4, so
 * the decode writes r1.x and r1.y and the fetch control promises the SP two
 * components (A306_VS_TOTAL_IN). r0.z and r0.w stay on c0 because nothing has
 * ever varied them and a depth or w taken from an 8-byte fetch would be
 * reading past the attribute -- that would be two changes, not one.
 *
 * The encoding is the cat1 GPR source form, not a new one:
 *
 *   #reg-gpr        SWIZ 0:1, GPR 2:7   (ir3-common.xml)
 *   mov-gpr         SRC 0:7, bits 8:9 = 00, bits 53:54 = 00  (ir3-cat1.xml)
 *
 * so the low dword is the source register -- (1 << 2) | component -- and the
 * high dword is 0x20044000 for the x component, which is kIr3CopyConst's
 * 0x20244000 with the mov-const selector (bit 53, 0x00200000) cleared. The
 * z and w instructions are kIr3CopyConst's own, byte for byte.
 */
static const uint32_t kIr3FetchVertex[10] = {
	0x00000004U, 0x20044000U,   /* mov.f32f32 r0.x, r1.x */
	0x00000005U, 0x20044001U,   /* mov.f32f32 r0.y, r1.y */
	0x00000002U, 0x20244002U,   /* mov.f32f32 r0.z, c0.z */
	0x00000003U, 0x20244003U,   /* mov.f32f32 r0.w, c0.w */
	0x00000000U, 0x03000000U,   /* end                   */
};

/*
 * b393 -- the same five instructions with the constant file removed.
 *
 * `mov r0.{x,y,z,w} <- 1.0` (f32 immediate), then `end`. Ten dwords, the same
 * length as kIr3CopyConst, so every length/offset register in the submission
 * is untouched and the program is the only variable.
 *
 * WHY THIS IS THE NEXT QUESTION AND NOT ANOTHER CONSTANT. b387 changed c0 from
 * (1,0,0,1) to (0.25,0.5,0.75,1.0) and the stored dword did not move; b392
 * showed the store follows SP_FS_MRT[0].REGID, so the RB reads the fragment
 * colour register and r0 is not c0. Two readings survive:
 *
 *   (a) the fragment shader executes `mov r0, c0` and c0 does not arrive;
 *   (b) the fragment shader does not execute this program at all, and both
 *       r0 and r1 are stale register-file content -- which is exactly what a
 *       value that is stable per pixel and invariant under c0 looks like.
 *
 * No change to a constant can separate those two, because (b) does not read
 * constants. An immediate does: with this program the value of r0 depends on
 * the instruction stream and nothing else, no constant file, no memory, no
 * fetch. If the store becomes 0xffffffff the shader runs and r0 is the
 * output; if it does not, the fault is program launch and every constant
 * question in this file is premature.
 *
 * THE ENCODING IS DERIVED, NOT RECALLED. `ir3-cat1.xml` (mesa 25.0.7,
 * src/freedreno/isa) gives the cat1 layout: bits 61:63 = 001 (cat1), DST at
 * 32:39 (GPR 2:7, SWIZ 0:1), DST_TYPE 46:48, SRC_TYPE 50:52, and the source
 * variant selected by bits 53:54 --
 *
 *   mov-gpr    SRC 0:7,   bits 8:9 = 00, bits 53:54 = 00
 *   mov-const  SRC 0:10,  bits 53:54 = 01      <-- kIr3CopyConst
 *   mov-immed  SRC 0:31,  bits 53:54 = 10      <-- this one
 *
 * so the only difference from kIr3CopyConst is 0x00200000 -> 0x00400000 in the
 * high dword, and the low dword becomes the f32 immediate instead of the
 * constant's swizzle/index. 0x3f800000 is 1.0f.
 *
 * 1.0 in all four components is deliberate: RGBA8 of (1,1,1,1) is 0xffffffff
 * under every channel order, every swap and every clamp, so the prediction
 * does not depend on any of the things that are still unknown. The target is
 * pre-filled with 0xa5a5a5a5, so a written dword still counts as `changed`.
 */
static const uint32_t kIr3MovOne[10] = {
	0x3f800000U, 0x20444000U,   /* mov.f32f32 r0.x, 1.0 */
	0x3f800000U, 0x20444001U,   /* mov.f32f32 r0.y, 1.0 */
	0x3f800000U, 0x20444002U,   /* mov.f32f32 r0.z, 1.0 */
	0x3f800000U, 0x20444003U,   /* mov.f32f32 r0.w, 1.0 */
	0x00000000U, 0x03000000U,   /* end                  */
};

/*
 * b514 -- F4b-2a. kIr3MovOne with exactly ONE dword changed per instruction:
 * the f32 immediate 0x3f800000 (1.0) becomes 0x3f000000 (0.5).
 *
 * Same length, same opcodes, same swizzles, same registers. So when the two
 * entries of kOp2FsProgs produce different pixels, the program is the only
 * thing that can explain it -- not a length, not an offset, not a register, not
 * a constant file. RGBA8 of (0.5,0.5,0.5,0.5) is 0x80808080 under every channel
 * order, exactly as 1.0 is 0xffffffff, so the prediction does not depend on any
 * of the things that are still unknown about this pipe.
 */
static const uint32_t kIr3MovHalf[10] = {
	0x3f000000U, 0x20444000U,   /* mov.f32f32 r0.x, 0.5 */
	0x3f000000U, 0x20444001U,   /* mov.f32f32 r0.y, 0.5 */
	0x3f000000U, 0x20444002U,   /* mov.f32f32 r0.z, 0.5 */
	0x3f000000U, 0x20444003U,   /* mov.f32f32 r0.w, 0.5 */
	0x00000000U, 0x03000000U,   /* end                  */
};

/*
 * b519 -- A THIRD value, for the reason arm 9 would otherwise be unfalsifiable.
 *
 * 0.25 is 0x3e800000, and RGBA8 of it is 0x40 in every channel, so the dword is
 * 0x40404040 under every channel order -- the same property 1.0 and 0.5 have.
 *
 * It exists because the program that is ALREADY RUNNING produces 0xffffffff.
 * A control arm that expects 0xffffffff can pass without anything having
 * happened; a control arm that expects 0x40404040 cannot. This is b514's lesson
 * ("a test that can pass without the thing it tests happening is not a test")
 * applied to the control rather than to the measurement.
 */
static const uint32_t kIr3MovQuarter[10] = {
	0x3e800000U, 0x20444000U,   /* mov.f32f32 r0.x, 0.25 */
	0x3e800000U, 0x20444001U,   /* mov.f32f32 r0.y, 0.25 */
	0x3e800000U, 0x20444002U,   /* mov.f32f32 r0.z, 0.25 */
	0x3e800000U, 0x20444003U,   /* mov.f32f32 r0.w, 0.25 */
	0x00000000U, 0x03000000U,   /* end                   */
};

/*
 * b555 -- A FOURTH VALUE, FOR THE SECOND PAGE.
 *
 * F4b-2a is closed on mechanism (b554) and open on SCOPE: the SP takes one
 * fragment program per boot. The question is whether that is a property of the
 * part or an artefact of every experiment having rewritten ONE address.
 *
 * To answer it the second page needs a program whose output this series has
 * never measured, or the answer could be inherited. 0.125 is 0x3e000000 and
 * stores as 0x20 per channel under the rounding rule b550 measured (0.25 ->
 * 0x40, 0.5 -> 0x80: round, not truncate). Neither 0x20202020 nor 0x1f1f1f1f
 * has appeared in any table since b514.
 *
 * Same ten dwords, same five instructions, same registers: no length, offset,
 * footprint or constant register moves, so the address is the only variable.
 */
static const uint32_t kIr3MovEighth[10] = {
	0x3e000000U, 0x20444000U,   /* mov.f32f32 r0.x, 0.125 */
	0x3e000000U, 0x20444001U,   /* mov.f32f32 r0.y, 0.125 */
	0x3e000000U, 0x20444002U,   /* mov.f32f32 r0.z, 0.125 */
	0x3e000000U, 0x20444003U,   /* mov.f32f32 r0.w, 0.125 */
	0x00000000U, 0x03000000U,   /* end                    */
};

/*
 * THE NAME TABLE -- what makes the draw per-NAME rather than per-index.
 *
 * The key is the string QuartzCore asked for (b494's display list), the value is
 * the program that runs and `expect`, the dword it must produce. `expect` is a
 * prediction checked against the read-back, so a program that is placed in the
 * page but never executed cannot pass by finding the right colour already there.
 */
struct op2_fs_prog {
	const char *name;
	const uint32_t *prog;
	uint32_t expect;
};
/*
 * b618 -- THE SAME PROGRAM READING l[0] INSTEAD OF l[8], AND IT IS ONE DWORD.
 *
 * §7.154's question, and it is the cheap one: the position is interpolated on
 * EVERY draw, with TOTALVSOUTVAR 0, and the band already draws a flat colour
 * from it. This driver's own convention says where it lives -- SP_VS_VPC_DST is
 * written as `loc + 8` because the slots are "after r0 0..3 and clip 4..7" --
 * so l[0..3] should already hold the interpolated position in the fragment
 * stage's local memory. If it does, the fragment stage can get a per-pixel
 * coordinate WITHOUT DECLARING A VARIING, which is the thing that has wedged
 * the pipe in every build from b605 to b617.
 *
 * The encoding is `kIr3FsVarTex`'s first pair, `0x02C00010, 0xC7C20004`, which
 * is `ldlv.f32 r1.xy, l[8], 2`: the local-memory offset is OFF, bits 1:13, and
 * `(0x02C00010 >> 1) & 0x1fff` is 8. Setting OFF to 0 gives 0x02C00000 and
 * every other dword in the program is byte-for-byte what it was -- same five
 * instructions, same length registers, same shape. One immediate.
 *
 * WHAT IT PREDICTS. The control page is drawn by the same latched program, so
 * its distinct-dword count is the witness: a constant program gives 1 distinct
 * (b614/b615/b616/b617 all read 1), and a UV that varies across the draw gives
 * many. More than one distinct dword means l[0] carries the pixel coordinate.
 * One means it does not, and the varying is blocked by a destination (the VSC
 * buffer fd3_gmem.c configures and this driver never writes), not by a mode.
 *
 * NOTE THE DELIBERATE OMISSION: nothing declares a varying here. That is the
 * whole point -- this build tests whether the cheap route exists at all, on
 * b614's known-good configuration, and it cannot wedge for the b615 reason
 * because there is no declaration to wedge on.
 */
/*
 * b619 -- THE TELLTALE. Four distinct immediates, one per channel.
 *
 * WHY b618's PROGRAM IS GONE. b618 put `ldlv r1.xy, l[0], 2` in this slot and
 * the band's page read 0xff78ffff -- which is not what a sampler produces. The
 * log says what that value is, in its own words: `b584 C arm 120 off 0 c0z
 * 0x3ef10000 expect 0xff78ffff` prints the page byte the ARM CONSTANT predicts,
 * and it predicted the band page exactly. So the band's fragment stage ran a
 * program that writes c0.z into r0.z, and there is exactly one of those in the
 * tree: kIr3FsProbe, written to the same page by the F5 arm block at
 * op2_gpu8916_draw_arm's `wantProbe = true` (:22078), a constant left over from
 * b582 where it was deliberately fixed and never restored.
 *
 * That is the same class as b604's `|| gOP2BandVar` term: a constant that was
 * correct for one experiment and outlived it. b618 did not test `ldlv l[0]`;
 * it tested kIr3FsProbe for the 37th time.
 *
 * SO THE NEXT QUESTION IS NOT ABOUT l[0], IT IS ABOUT THE WITNESS. Before any
 * value can be attributed to a program, the boot has to show that the program's
 * r0 reaches the page at all. A program whose output cannot be confused with
 * anything else does that in one capture, and this one has FOUR independent
 * bytes so a partial result still names its own cause:
 *
 *   mov r0.x, 0.25   byte0 = 0x40
 *   mov r0.y, 0.50   byte1 = 0x80
 *   mov r0.z, 0.75   byte2 = 0xbf
 *   mov r0.w, 1.00   byte3 = 0xff
 *
 * PRE-REGISTERED, and each outcome names a different world:
 *
 *   0xffbf8040   all four bytes: the program ran from instruction 0 and its r0
 *                reaches the page. The witness is ALIVE and b618's flat reading
 *                was the probe, not l[0]. Next boot then reads l[0] again with
 *                the probe out of the way.
 *   0xffbf????   the high half only: the fetch enters at instruction 2, so
 *                instructions 0 and 1 never execute. That is b546/b551's claim,
 *                which b396 argues against; this boot separates them, and it
 *                would mean every program this driver has written since b551
 *                has been running its last three instructions.
 *   0xff78ffff   unchanged: the program did not run, or r0 does not reach the
 *                page. The witness is DEAD by a value no sampler and no
 *                constant can produce, and it must be fixed before another
 *                question is asked.
 *
 * All four floats are exact in binary and each maps to a byte that rounds
 * cleanly (0.25 -> 63.75, 0.5 -> 127.5, 0.75 -> 191.25, 1.0 -> 255), so the
 * prediction is arithmetic and not an approximation. 0xffbf8040 has never
 * appeared in any capture this project holds -- checked, not assumed.
 *
 * The length is unchanged at five instructions, so no length or offset register
 * moves: the dwords are the only variable, which is the b514 property that has
 * made every program experiment in this series attributable.
 */
static const uint32_t kIr3FsTelltale[10] = {
	0x3e800000U, 0x20444000U,   /* mov.f32f32 r0.x, 0.25   byte0 = 0x40 */
	0x3f000000U, 0x20444001U,   /* mov.f32f32 r0.y, 0.50   byte1 = 0x80 */
	0x3f400000U, 0x20444002U,   /* mov.f32f32 r0.z, 0.75   byte2 = 0xbf */
	0x3f800000U, 0x20444003U,   /* mov.f32f32 r0.w, 1.00   byte3 = 0xff */
	0x00000000U, 0x03000000U,   /* end                                   */
};

/*
 * b622 -- THE l[0] SAMPLER, RESTORED. b618's program, unchanged, byte for byte:
 * `ldlv r1.xy, l[0], 2` reads the FS's local memory at offset 0, the two `mul`s
 * scale it by c0.x/c0.y (0.25/0.5, fixed in kFsConst), and `sam` fetches the
 * texel at that UV.
 *
 * The instruction at issue is the first: OFF 0 reads l[0], and VPC_DST's `loc
 * + 8` convention ("after r0 0..3 and clip 4..7") says l[0..3] should already
 * hold the interpolated position on every draw, even with TOTALVSOUTVAR 0.
 * This boot asks whether it does.
 *
 * Five instructions, ten dwords -- the same length as every program in this
 * series, so no length or offset register moves and the program is the only
 * variable (§7.141/7.144/7.150).
 */
static const uint32_t kIr3FsPosTex[10] = {
	0x02C00000U, 0xC7C20004U,   /* ldlv.f32 r1.xy, l[0], 2               */
	0x10000004U, 0x40C00004U,   /* mul.f32 r1.x, r1.x, c0.x              */
	0x10010005U, 0x40C00005U,   /* mul.f32 r1.y, r1.y, c0.y              */
	0x00000009U, 0xa0c01f00U,   /* sam.f32 r0.xyzw, r1.xy, s#0, t#0      */
	0x00000000U, 0x03000000U,   /* end                                   */
};

/*
 * b623 -- THE VARYING IS THE COLOUR. THE INSTRUMENT b622 SHOULD HAVE USED.
 *
 * WHY THE SAMPLER INSTRUMENT IS BLIND, AND THIS IS ARITHMETIC RATHER THAN A
 * JUDGEMENT. kIr3FsPosTex builds its UV as `position * c0.x`, and kFsConst's
 * c0.x is 0.25 (fixed, not 1/w -- the RULES file says a premise quoted from a
 * comment is not a measurement, so read the array). The varying a vertex
 * program can export here is r0.xy, which is the CLIP position: after the
 * `mov r0.x, r1.x` pair it is in [-1, 1]. So the UV is in [-0.25, 0.25] and
 * the texture's split is at u = 0.5. THE WALK CANNOT REACH THE SPLIT. Both
 * worlds sample the white half, and "the varying is empty" and "the varying
 * is the position" then differ by a few counts in B -- which is exactly the
 * 3930/150/8/8 split b622 measured and could not read. That is §7.162a's
 * loose end, and it is the b602 TRAP one register over: an instrument whose
 * success and failure produce the same colour is not an instrument.
 *
 * SO THE VARYING IS WRITTEN STRAIGHT TO THE COLOUR REGISTER. No constant, no
 * sampler, no threshold -- the value IS the output:
 *
 *     r0.x <- l[0].x   (B under BGRA)   the varying's x
 *     r0.y <- l[0].y   (G)              the varying's y
 *     r0.z <- 0.25     (R)              a CONSTANT MARKER, byte 0x40
 *     r0.w <- 1.00     (A)              opaque
 *
 * and the two worlds are then different dwords, not different counts:
 *
 *     l[0] empty      0xff400000 exactly, one distinct dword, and the panel
 *                     shows a flat dark-blue-black band (R = 0x40, B = G = 0)
 *     l[0] the position   R is still 0x40 on every fragment -- the marker --
 *                     while B and G SWEEP with x and y. Many distinct dwords,
 *                     and the panel shows a two-axis gradient.
 *
 * The marker channel is what makes this a content test and not a count test:
 * a count says "not uniform", and §7.162 already showed a count can be met by
 * values that are not the thing under test. Here a value is a texel-free
 * dword whose byte 2 must be 0x40, so "these are varying values" and "these
 * are something else" are separated by a bit pattern rather than a number.
 *
 * EVERY DWORD IS COPIED FROM A MEASURED INSTRUCTION, NOT DERIVED FROM THE ISA.
 * That is the rule the AOSP-mirror episode paid for. The four sources:
 *
 *   ldlv.f32 r0.xy, l[0], 2   kIr3FsPosTex[0..1] with the destination
 *                             register byte 0x04 -> 0x00, i.e. r1 -> r0 and
 *                             nothing else. That exact instruction ran in
 *                             b622 and returned four distinct values, so the
 *                             encoding is measured, not recalled.
 *   mov.f32f32 r0.z, 0.25     kIr3FsTelltale[4..5], byte for byte -- the
 *   mov.f32f32 r0.w, 1.00     instruction b621's panel turned ORANGE on.
 *   mov.f32f32 r0.x, r0.x     kIr3FetchVertex[0..1] with the source register
 *                             byte 0x04 -> 0x00. A self-move: it is the
 *                             filler that keeps the program at five
 *                             instructions without changing a single value,
 *                             because A306_INSTRLEN feeds SP_VS/FS_LENGTH_REG
 *                             and a length change is a different experiment.
 *
 * The filler is placed AFTER the ldlv so it cannot disturb r0.xy.
 */
/*
 * b625 -- THE SAME PROGRAM READING l[8] INSTEAD OF l[0], AND IT IS ONE DWORD.
 *
 * §7.164 measured that l[0] is constant within a draw and different between
 * draws, which reads as "the VPC does not interpolate". That reading has a
 * precondition nobody has tested: that l[0] IS the varying space. The driver's
 * own convention says it is not.
 *
 *   SP_VS_VPC_DST[0] is written as 8, with this file's comment on it:
 *   "r0 is 0..3, the clip position is 4..7, so the first varying slot is 8.
 *   The fragment stage's `ldlv ... l[8]` reads exactly this location."
 *
 * So the declared varying lands at l[8]. Every boot from b618 to b624 read
 * l[0] -- b618 changed the offset from 8 to 0 deliberately, calling l[0] "the
 * cheap route", and its note ("l[0..3] should already hold the interpolated
 * position") was a hypothesis, never a measurement.
 *
 * A per-draw constant that differs between draws is EXACTLY what the vertex
 * stage's register file would look like if l[0] were a snapshot taken once per
 * draw. So the two readings are separated by one immediate:
 *
 *   OFF is bits 1:13 (0x02C00010 >> 1 & 0x1fff == 8), so 0x02C00000 -> 0x02C00010
 *   is l[0] -> l[8] and every other dword of the program is byte for byte what
 *   it was: same five instructions, same length, same registers.
 *
 * WHAT EACH OUTCOME MEANS, WRITTEN BEFORE THE FLASH:
 *
 *   l[8] RAMPS            the varying was always interpolated and the last
 *                         seven boots were reading the wrong address. M6.1
 *                         becomes the UV scale, then M6.2's descriptor.
 *   l[8] FLAT, NON-EMPTY  the value is per-draw at the declared slot too, so
 *                         the interpolator conclusion stands at the address
 *                         the declaration names.
 *   l[8] == 0xff400000    slot 8 is EMPTY without a declaration. Then the
 *                         varying needs the declaration, and the declaration
 *                         wedges the pipe (b623) -- which makes the gap
 *                         structural rather than a register.
 *
 * This is the b602 trap in its general form: an instrument can report
 * faithfully about a subject that is not the one under test, and the only way
 * to tell is to move the instrument to the address the machine's own
 * documentation names.
 */
static const uint32_t kIr3FsVarCol[10] = {
	0x02C00010U, 0xC7C20000U,   /* ldlv.f32 r0.xy, l[8], 2   (b625)      */
	0x3e800000U, 0x20444002U,   /* mov.f32f32 r0.z, 0.25   R = 0x40      */
	0x3f800000U, 0x20444003U,   /* mov.f32f32 r0.w, 1.00   A = 0xff      */
	0x00000000U, 0x20044000U,   /* mov.f32f32 r0.x, r0.x   (filler)      */
	0x00000000U, 0x03000000U,   /* end                                   */
};

static const struct op2_fs_prog kOp2FsProgs[] = {
	{ "ca_uber_fragment_lp0_cp0_fo0", kIr3MovOne,     0xffffffffU },
	/*
	 * b623 -- fo1 IS NOW kIr3FsVarCol, AND THE SAMPLER IS RETIRED AS AN
	 * INSTRUMENT. The b622 text below is kept because it is the record of
	 * why the sampler question was asked; it is superseded because its UV
	 * walk cannot reach the texture's split (kIr3FsVarCol's header has the
	 * arithmetic). The varying is now written straight to the colour.
	 *
	 * b622 -- fo1 goes back to the l[0] SAMPLER, and it is the first time the
	 * question it asks can be answered.
	 *
	 * b618 put this same program here and read 0xff78ffff, which was taken to
	 * mean "l[0] is empty". It did not: the F5 block wrote kIr3FsProbe over
	 * this page on the first arm draw, so the program never ran (§7.159). A
	 * flat reading is evidence only once the program under test is the program
	 * that executes, and b621 established that (§7.161).
	 *
	 * WHAT MAKES THIS ROUND MEASURABLE. kFsConst's c0.xy is 0.25/0.5, NOT
	 * 1/w -- so UV = position * 0.25, and across the 64-pixel readback box the
	 * UV sweeps 0..15.75, i.e. across sixteen texels of a texture that b565
	 * measured to have a boundary. Therefore:
	 *
	 *   l[0] empty      UV is (0,0) for every fragment -> ONE texel ->
	 *                   control histogram reads 1 distinct, 0x8000ff00
	 *   l[0] live       UV varies across the box -> several texels ->
	 *                   control histogram reads MORE THAN ONE distinct
	 *
	 * And the instrument has a positive control from the immediately preceding
	 * boot: b621's constant program read exactly `1 distinct -- 0xffbf8040
	 * x4096`. So a 1 here is a measurement and not a dead pipe.
	 *
	 * `expect` is 0 because a sampler has no single output. The criterion is
	 * the distinct-dword count, not this field.
	 *
	 * b623 KEEPS `expect` AT 0 FOR THE SAME REASON AND CHANGES THE CRITERION
	 * AGAIN: kIr3FsVarCol's output is the varying, which is a ramp and not a
	 * single dword. The criterion is now the CONTENT -- every dword must carry
	 * R = 0x40 -- plus the distinct count, in that order. A count alone is what
	 * §7.162 showed can be met by values that are not the thing under test.
	 */
	{ "ca_uber_fragment_lp0_cp0_fo1", kIr3FsVarCol,   0x00000000U },
	{ "ca_uber_fragment_lp0_cp0_fo2", kIr3MovQuarter, 0x40404040U },
	/*
	 * The telltale stays in the table so the previous round's witness remains
	 * available without re-deriving it. Nothing selects this name this boot.
	 */
	{ "ca_uber_fragment_lp0_cp0_fo3", kIr3FsTelltale, 0xffbf8040U },
};
#define OP2_FS_PROG_COUNT (sizeof(kOp2FsProgs) / sizeof(kOp2FsProgs[0]))
/* Which entry drawPrepare() places at the FS offset. 0 is the old behaviour. */
/*
 * b553 -- THE ONE CONSTANT THAT DECIDES THE WHOLE BOOT.
 *
 * b552 proved the program is latched by the FIRST DRAW of the boot, not by
 * the init bind: sixty-five draws fetched index 0's program before the bind
 * could name anything, and deferring the bind to draw 66 changed nothing.
 * The first draw is the driver's own fill, which happens before QuartzCore
 * names its fragment shader -- so at the moment the program is decided there
 * is no name in the system to select it.
 *
 * That leaves one question this boot can answer on its own: is the page's
 * content AT THAT FIRST DRAW what runs? Everything else stays as b552 left
 * it -- the deferral, the register, the page, the offset, the arms. The only
 * change is this initialiser, 0 -> 2.
 *
 * PREDICTION. Index 2 is kIr3MovQuarter: 0.25 in all four channels, entry 0
 * (b551), so the box becomes 0x40404040 -- a dword that has appeared NOWHERE
 * in this series (not 0xffffffff, not 0x00008040, not 0x80808080). If it
 * appears, "the page content at the first draw is what runs" is proved with a
 * third colour and the remaining gap is purely that no name exists that early.
 * If it does not, then nothing about the bind's timing can ever matter and
 * F4b-2a's second half has to be answered architecturally.
 *
 * Note the deferred bind still writes fo1's program at draw 66. A box of
 * 0x80808080 would therefore say the bind DID take effect and b552 was wrong;
 * 0x40404040 says the latch really is the first draw.
 */
static uint32_t gOP2FsProg = 2U;

/*
 * b515 -- which COPY of the fragment program carries the selection.
 *
 *   0  the page at offset 984   (b514's arm; the SP did not execute it)
 *   1  the block-6 upload       (CP_LOAD_STATE, type SHADER)
 *   2  both
 *
 * The driver has written both copies since b343 -- the page from
 * drawPrepare() and the upload from the stream builder -- and no boot has ever
 * made them disagree in a way that could be read, because they have always held
 * the same bytes. b514 made them disagree and the answer was still 0xffffffff,
 * so one of them is not executed. This knob is how the next boot says which.
 */
static uint32_t gOP2FsWhere;

/*
 * b516 -- the FS's OWN page, for arm 3.
 *
 * b515 showed the FS executes neither copy the driver writes: with 0.5 in the
 * page at 984 AND in the block-6 upload, a full-surface control still produced
 * 1.0. So the address the FS reads is not OBJ_START + 984, whatever the
 * SP_FS_OBJ_OFFSET field says -- and that field was decoded by hand, which this
 * project has already paid for once.
 *
 * Arm 3 removes the field from the question: a second page, the program at
 * OFFSET 0 of it, FS OBJ_OFFSET 0, FS OBJ_START = this page. If the box turns
 * grey, the FS reads OBJ_START + OBJ_OFFSET and OBJ_OFFSET was the defect. If it
 * stays white, the FS is reading the shared page regardless and the next
 * question is the instruction-buffer mode.
 */
static void    *gOP2FsPageVirt;
static uint64_t gOP2FsPagePhys;

/* Set by the KMD before a SHADED draw: prefill the measured window first. */
static bool gOP2FsArm;

/*
 * b552 -- HAS A NAME EVER BEEN SELECTED, AND HOW LONG DID THE BIND WAIT?
 *
 * b551 proved the name reaches the kernel (prog 1 for fourteen arms, prog 2
 * for where 9) and that it arrives TOO LATE: the init bind had already named
 * a page whose content was written before any name existed, and the SP took
 * that program and never looked again. So the bind has to wait for a name.
 *
 * gOP2FsNamed latches on the first successful op2_c3_fs_select(). gOP2WaitN
 * counts the draws that reached drawInto before that, so the capture can say
 * the bind really did wait rather than that it happened to run late.
 */
static bool gOP2FsNamed;
static uint32_t gOP2WaitN;

/*
 * b552 -- the FS page's VIRTUAL address, so the deferred bind can put the
 * named program on the page immediately before it declares that page. The
 * physical address alone cannot be written through.
 */
static void *gOP2ShaderFsVirt;

/*
 * b555 -- THE SECOND PAGE, AND THE FLIP.
 *
 * F4b-2a's mechanism is closed: the name selects the program (b554), the
 * program is taken once by the first draw (b552), and what it takes is the
 * page's content at that draw (b553). What is NOT established is whether
 * "once" means once per BOOT or once per ADDRESS.
 *
 * MOST of the address question was already answered, and this boot must not
 * pretend otherwise. b554's arms 5, 7, 8, 9 and 10-13 each emit a two-register
 * re-bind inside the drawing submission that names arm 3's page -- a second
 * physical address, logged 128 times as `objstart 0xb2d10000` -- and arm 9's
 * copy of it held fo2's program (0.25) while the arm drew fo1's 0.5. So "a
 * different page, holding a different program, declared in the drawing
 * submission" has been measured and did not move the output.
 *
 * What b554's re-bind could NOT separate is WHERE in the submission the
 * declaration lands. That re-bind is emitted AFTER drawPrepare() has already
 * written SP_FS_OBJ_START = page A, so a fetch latched at the state block's
 * commit would never see it -- and an in-draw bind is also the shape b520
 * found wedges this CP. Two instruments are therefore still untested:
 *
 *   - a bind in a submission OF ITS OWN (which retires 4/4, b537/b539/b552)
 *     naming a DIFFERENT page -- b552's named the same page A;
 *   - the drawing submission's own state block declaring that page, rather
 *     than a re-bind bolted on after it.
 *
 * b555 issues both, and it also makes the comparison PAIRED: the flip happens
 * at a known arm draw, so every arm has samples on each side of it in the same
 * boot, and no boot-to-boot variation can explain a difference.
 *
 * RESULT (b555, measured). Page B was put in force at arm draw 61 by a bind of
 * its own that retired 4/4, and carried by the eight slots whose re-bind
 * declares OBJ_START (64 lines after the flip, all 0x91b32000); the seven slots
 * that write no OBJ_START inherit that bind, so page B was in force for every
 * post-flip draw. All 60 still drew 0x80808080. With b554's arms 5-13 (page C,
 * arm 9 with fo2's program) that is three addresses after the first fetch and
 * not one dword moved: the address does not reach the SP. The latch is per
 * BOOT, a property of the part. What is left is structural -- a second pipe or
 * context, or a re-init -- not another register.
 *
 * The stateProbe() write below was made flip-aware too and its line never
 * printed, because stateProbe() is the F4b-1 probe and is NOT in the path the
 * sweep draws through. It is kept because it is correct if that path ever
 * draws, and this note is here so nobody reads its silence as a failure.
 *
 * The flip point is 60 arm draws: the sweep is 8 passes of 15 drawing slots
 * (slot 14 is the guard and is refused before it draws), so 60 is exactly the
 * boundary between pass 4 and pass 5. That gives four samples of every arm on
 * each side and makes the comparison PAIRED -- arm by arm, before against
 * after -- which is the only form that controls for arms that legitimately
 * differ (arm 6's zero constant block, arm 9's fo2 name).
 */
static void    *gOP2FsAltVirt;
static uint64_t gOP2FsAltPhys;
static bool     gOP2FsAltOn;        /* the drawing submission declares B   */
static bool     gOP2FsFlipPending;  /* the bind of its own is still owed   */
static uint32_t gOP2FsAltLogged;    /* the per-draw declaration, said once */
static uint32_t gOP2FsAltRefused;   /* the flip declined, and why, once    */
static uint32_t gOP2ArmN;           /* SUB_SHADED submissions this boot    */
/* The address op2_c3_shader_bind() declares; 0 means "the FS page". */
static uint32_t gOP2FsDeclStart;

/*
 * b556 -- THE ONE DOCUMENTED INVALIDATION THE PORT HAS NEVER SET.
 *
 * b555 put three different physical addresses in front of the fragment stage
 * after its first fetch -- page A with new bytes, page C with fo2's program,
 * page B with 0.125 -- and the read-back did not move by one dword. The
 * conclusion drawn there was "the latch is per boot, a property of the part".
 *
 * That conclusion has a hole in it, and the reference is what shows the hole:
 * fd3 changes fragment programs between draws as a matter of course (one
 * fd3_program_emit per draw, one SP_FS_OBJ_START reloc per program), so on
 * real a3xx silicon this is not a per-boot property. What this port has never
 * written is the bit the register database says exists for exactly this:
 *
 *   adreno_common.xml, enum a3xx_instrbuffermode:
 *       BUFFER => execute out of state memory
 *       CACHE  => use available state memory as local cache
 *       NOTE that when CACHE mode, also set CACHEINVALID flag!
 *
 * a3xx.xml SP_FS_CTRL_REG0 bit 1 = INSTRBUFFERMODE, bit 2 = CACHEINVALID.
 * This file has written bit 1 set and bit 2 clear since b343 -- BUFFER, no
 * invalidation -- and b405's CACHE arm cleared bit 1 WITHOUT setting bit 2,
 * which is the half of the pair the note warns about. So "the fetch is cached
 * and nothing clears it" has been measured only for a configuration in which
 * nothing ever asked for the cache to be cleared.
 *
 * b556 is that bit. From the flip onwards every write of SP_FS_CTRL_REG0 --
 * stateProbe()'s and the bind's -- carries CACHE (bit 1 clear) +
 * CACHEINVALID (bit 2 set), while OBJ_START names page B holding 0.125. One
 * variable against b555, which is the control: b555 already showed that page B
 * alone changes nothing, so a movement here is the mode bits.
 *
 * IN THE ARM SWEEP ONLY THE BIND'S WRITE IS REACHED, and b556 measured that
 * rather than assuming it: stateProbe() is the F4b-1 probe, the sweep does not
 * draw through it, and its `b555 DECL page B` line has never printed in any
 * boot. The readback after the flip bind (0x05340414) is therefore the proof
 * that the pair reached the SP, and it is the only writer the verdict may
 * name. drawPrepare() does not write this register at all -- the mode a draw
 * executes under is whatever the last bind left, which is why one bind at the
 * flip governs every later arm.
 *
 * The three outcomes are all answers:
 *   20202020 / 1f1f1f1f  the SP refetched from page B -- the latch is the
 *                        instruction cache, not the boot, and a driver CAN
 *                        change fragment programs mid-run.
 *   80808080             the invalidation did not reach the fetch either, and
 *                        "one program per boot" survives its last documented
 *                        counter-example.
 *   anything else        name it before concluding; the readback line says
 *                        whether the bits landed in the register at all.
 */
static bool gOP2FsCacheInv;

/*
 * b557 -- the rewrite latch. Set with the flip; it also serves as "this boot
 * has already fired", because b557 does NOT set gOP2FsAltOn: the declared
 * address stays page A and only the bytes under it change. The flip bind
 * reads it to decide which address to declare.
 */
static bool gOP2FsRewrite;

/*
 * The two mode bits, in one place, so the per-draw write and the bind cannot
 * disagree about them. BUFFER (bit 1) is the value every round before b556
 * wrote; CACHE (bit 1 clear) with CACHEINVALID (bit 2) is the reference's
 * documented pair for a program the SP must fetch rather than copy.
 */
static uint32_t
op2_fs_ctrl0_mode(void)
{
	return gOP2FsCacheInv ? ((0U << 1) | (1U << 2)) : ((1U << 1) | (0U << 2));
}

/*
 * b558 -- THE SAME QUESTION FOR THE VERTEX STAGE.
 *
 * SP_VS_CTRL_REG0 (0x22c4) carries the same pair as its FS twin (a3xx.xml
 * bits 1 and 2, INSTRBUFFERMODE and CACHEINVALID), and this port has written
 * BUFFER with no invalidation there since b343 as well. b556/b557 settled the
 * fragment stage; nothing says the vertex stage shares the mechanism, and a
 * real pipeline needs per-draw vertex programs for the same reason it needs
 * per-draw fragment ones.
 *
 * The instrument is different and it is already measured: A306_D4_VS_FETCH is
 * 1, so the vertex stage runs kIr3FetchVertex and the geometry comes from the
 * fetched vertex. b547 and b548 both put kIr3CopyConst on that page by
 * accident and both measured the same signature -- the clip position collapses
 * to one point, nothing is rasterised, and every arm reads `changed 0/4096`
 * with `first 0xa5a5a5a5`, the untouched sentinel. So "the box vanishes" is
 * not an ambiguous failure here; it is the known signature of the vertex stage
 * running the OTHER program.
 *
 * b558 therefore changes one thing at arm draw 61: the shared page gets
 * kIr3CopyConst instead of kIr3FetchVertex, the bind declares the same page
 * with CACHE + CACHEINVALID, and the fragment program is untouched. Box
 * vanishes -> the vertex stage refetched. Box unchanged -> the vertex program
 * is latched by whatever mechanism survived the fragment fix.
 */
static bool gOP2VsFlip;
/*
 * b560 -- AND NOTHING SETS IT ANY MORE. F4b-2b is closed (docs/11 §7.70-71)
 * and this boot asks a different question, so the only writer of this flag --
 * b559's tick -- now writes gOP2VsAlt instead. That has a consequence worth
 * writing down, because it looks like a build failure the first time it is
 * seen:
 *
 *   with no writer, clang -O2 proves gOP2VsFlip is always false, folds
 *   drawPrepare()'s ternary, and NEVER EMITS kIr3CopyConst. The same folding
 *   removes the whole `if (gOP2FsFlipPending)` bind block in drawInto(),
 *   taking its IOLog strings with it -- "b558 FLIP BIND", "b558 VSCTRL0
 *   readback", "b556 CTRL0 readback".
 *
 * So the b560 image is missing strings that every preflight from b556 to b559
 * REQUIRED, and that absence is correct: a flag with no writer is not a
 * mechanism, and dead code is not an instrument. The b560 preflight requires
 * those strings to be ABSENT and kIr3FetchVertex to be present WITHOUT
 * kIr3CopyConst, which is the same fact stated positively.
 *
 * The flag and its two uses are kept so the mechanism can be re-armed -- a
 * future boot that wants the program question again needs a writer, and it
 * needs the preflight's negatives inverted to match. Nothing else about it
 * is live.
 */

static uint32_t
op2_vs_ctrl0_mode(void)
{
	return gOP2VsFlip ? ((0U << 1) | (1U << 2)) : ((1U << 1) | (0U << 2));
}

/*
 * b560 -- F5 TEST 1: THE VERTEX DATA, THROUGH A FRESH ADDRESS.
 *
 * The ladder's next rung is the one F4b never touched: not which program the
 * vertex stage runs, but WHERE IT FETCHES ITS VERTICES FROM. Everything the
 * port has drawn since b325 has come out of one page, written by
 * drawPrepare() and fetched from gOP2C3VbPhys, and no boot has ever moved
 * that address mid-run.
 *
 * THE DESIGN IS DECIDED BY A MEASUREMENT, NOT BY TASTE. The obvious test --
 * rewrite the same page with different vertices -- was run in b435 and it is
 * a known null:
 *
 *   "b435 rewrote the page in place and got twelve draws of the same block,
 *    so this boot stops reusing an address" (see the A306_D4_FRAMES block).
 *
 * b435 submitted twelve draws 400 ms apart, each after refilling the page at
 * the same address, and the panel showed ONE block: the probe at frame 0's
 * position read 400 and the probe at frame 11's read 0. b436 changed exactly
 * one thing -- frame k writes to and fetches from base + k*64 -- and the loop
 * drew twelve blocks at twelve positions. So on this part the VFD's fetch is
 * keyed by ADDRESS, the same way b436 measured instruction fetches to be, and
 * a same-address rewrite is a test that cannot pass.
 *
 * So b560 moves the ADDRESS and leaves everything else alone:
 *
 *   page A  gOP2C3VbPhys   the quad (0,0)-(64,64) drawPrepare() writes every
 *                          draw, unchanged, still the fetch target before the
 *                          threshold
 *   page B  gOP2VsAltPhys  allocated once, written once, never rewritten: the
 *                          SAME quad with its right edge at x=32 instead of
 *                          x=64. Six vertices, same count, same decode, same
 *                          program, same everything except two floats.
 *
 * From arm draw 61 the stream's VFD_FETCH(0) names page B. Nothing rewrites
 * page B, so no invalidation question arises -- the page is fetched once, as
 * b436's frames were.
 *
 * WHY 32 AND NOT 48. The prediction has to be arithmetic that cannot be
 * confused with a near miss, and the fill rule is the one place a boundary
 * could go either way: b430 measured "pixel centre strictly inside the edge",
 * so x<32 covers columns 0..31 and x<64 covers 0..63. A right edge at 32
 * halves the footprint -- 2048 dwords against 4096 -- and an off-by-one at
 * the edge would read 1984, not 4096. The two readings are 2048 dwords apart;
 * there is no rounding that can bridge them.
 *
 * AND THE LEFT EDGE STAYS AT 0 ON PURPOSE. The plugin's arm line compares
 * `first` -- dword 0 of the window, row 0 col 0 -- against a per-arm expected
 * colour, and prints MATCH or MISMATCH. A translated quad would leave dword 0
 * unwritten and turn every post-flip sample into a MISMATCH, which would put
 * a colour alarm on top of a geometry result and make the log unreadable at a
 * glance. With the left edge at 0 the colour at dword 0 is untouched, MATCH
 * keeps its meaning, and the colour becomes the CONTROL: it must not move
 * while the extent does.
 *
 * THE SCALE IS NOT ASSUMED. GRAS_CL_VPORT is written by this file's own
 * stream builder as XOFFSET 0.0, XSCALE 1.0, YOFFSET 0.0, YSCALE 1.0 (see
 * vpOne in op2_c3_sysmem_stream_d), so a vertex coordinate IS a window
 * coordinate: x=32 is column 32. b431's bar agrees -- twelve slots at
 * x=27..452 measured as columns 27..452. The prediction below is therefore in
 * pixels with no conversion, and the extent it prints is the check on that.
 */
static bool     gOP2VsAlt;          /* fetch page B from this arm on       */
static void    *gOP2VsAltVirt;
static uint32_t gOP2VsAltPhys;
static uint32_t gOP2VsAltSaid;      /* the page-B line, once               */

/*
 * b561 -- F5 TEST 2a: THE FRAGMENT STAGE SAMPLES.
 *
 * F5 test 1 (b560) proved the geometry follows the vertex data at a fresh
 * address. Test 2 is "change one texel and that pixel changes", and it cannot
 * be asked yet: the fragment stage has never sampled anything in this port.
 * kIr3SamTex has been in the file since the cat5 encoding was derived, the
 * texture page and its three tables were written by b472, and NONE of it has a
 * caller -- op2_c3_tex_state() was never in a stream and gOP2TexVirt was never
 * allocated. Every fragment this port has produced is a `mov` immediate.
 *
 * So b561 is the prerequisite rung, and it is one variable: from arm draw 61
 * the FS slot holds kIr3SamTex instead of kIr3MovHalf. The page, the tables
 * and the TPL1 offset register are a PRECONDITION -- present for the whole
 * boot, unchanged across the threshold -- because a sample with no tables is
 * not a sampler test, it is a fetch from nowhere.
 *
 * WHY THE FLIP AND NOT A WHOLE-BOOT PROGRAM. The SP takes the fragment program
 * once, from the page at the first draw (§7.62), so a whole-boot kIr3SamTex
 * would work but would leave the boot with no control colour at all. b556/b557
 * measured the way to change it mid-run -- write the bytes where the stage
 * looks and declare CACHE + CACHEINVALID from a standalone bind -- so the same
 * mechanism is re-used here unchanged, and the boot keeps a paired
 * before/after: 0x80808080 from kIr3MovHalf, then whatever the sampler gives.
 *
 * THE PREDICTION IS ONE COLOUR. kFsConst's c0.xy is 0.25/0.5, which with a
 * 16-wide NEAREST/CLAMP_TO_EDGE texture are texel BOUNDARIES (4.0, 8.0), so
 * the texel read is one of (3,7)/(4,7)/(3,8)/(4,8) -- every one of them in
 * the white half (x < 8). So a working sampler produces 0xffffffff, and:
 *
 *   0xffffffff  TPL1 returned the texel. The path is up.
 *   0x00000000  it sampled, but from the black half or from nothing: the UV
 *               or the mip[0] address is wrong. Not a working sampler.
 *   0x80808080  the program did not change -- the flip failed, and this is a
 *               null about the swap, not about TPL1.
 *   no change   the sample wedged the pipe; the control draw says so first.
 *
 * 0xffffffff is also what kIr3MovOne produces, so this boot's post-flip
 * expectation is checked against the paired BEFORE value, not on its own: the
 * before side must be 0x80808080 and the after side 0xffffffff. A boot where
 * both sides read 0xffffffff is a null.
 */
static bool gOP2FsTex;
static bool gOP2FsEighth;  /* b562: the known-good control rung is in */

/*
 * The texture page. Declared here rather than beside its own comment block at
 * A306_TEX_PAGE_* because op2_c3_fs_arm_tick() -- which runs before any draw --
 * has to refuse by name when the page is missing, and a global declared below
 * its first reader is a compile error, not a style question (b560 hit exactly
 * that with gOP2C3VbPhys).
 */
static void    *gOP2TexVirt;
static uint32_t gOP2C3TexPhys;
static uint32_t gOP2TexSaid;        /* b561: the texture page line, once */
/* b567: the green half-alpha texel, read back out of the page, once. */
static bool     gOP2TexASaid;
/* b565 -- the second texture page, and the flag that selects it. */
static void    *gOP2TexBVirt;
static uint32_t gOP2C3TexBPhys;
static bool     gOP2TexB;
/*
 * b575 -- THE DESCRIPTOR PROBE. Written by drawSurface() and read by
 * drawPrepare() through the same one-expression rule the scissor and the mip
 * table already follow: the value that goes into TEX_CONST_0 is the value the
 * caller set, with no second copy to disagree with it.
 *
 * Zero is identity, so every draw outside the overlap branch -- and every draw
 * before this boot -- keeps the descriptor it has always had.
 *
 * It is declared HERE, above drawPrepare(), because that is where it is read.
 * b563 paid for the other arrangement: a symbol defined below its user is a
 * build error whose message names the symbol and not the ordering.
 */
static uint32_t gOP2C3DescSwiz;

/*
 * b578 -- WHICH HALF OF AN ARM PAIR THIS ARM IS.
 *
 * b577 closed the within-arm question: the mip table is latched for a second
 * draw exactly as the descriptor is, so the whole texture state is captured
 * once per ARM. But b565 changed the same table entry across arms and the
 * colour followed, so the state DOES update at an arm boundary -- and nothing
 * this driver does differs between the two cases except which arm it is.
 *
 * So the pair moves the composite across the boundary instead of fighting it:
 *
 *   even arm  pre-fill, then draw 1 (whole box, page B, no blend)
 *   odd  arm  NO pre-fill, then draw 2 (left half, page A, blend per rung)
 *
 * The right half of the odd arm is the even arm's own output, untouched --
 * which is the control, and also the proof that the surface persists between
 * arms (if it did not, the right half would not be page B's magenta).
 *
 * Declared here, above drawSurface() and above the pre-fill it guards, for the
 * reason b563 paid for.
 */
static bool     gOP2C3PairSecond;

/*
 * b579 -- F5 TEST 4: WHICH FRAGMENT PROGRAM THE ARM RUNS.
 *
 * 0 = kIr3SamTex (samples TPL1 at the UV -> the texel's colour)
 * 1 = kIr3FsProbe (constants only, no sampler -> 0xffbfffff)
 *
 * b578 showed the frame is a PAIR of arms and that the texture state is
 * re-read at that boundary. F5's fourth test asks the same question about the
 * PROGRAM rather than about the data, and it is the one question F4b-2a left
 * open (7.19): the refusal by name and the selection logic are proved, but not
 * that a program placed by the name runs.
 *
 * This is a STATE VARIABLE compared against the arm's want, not a flag, for
 * the reason b563 paid for: a one-shot flag cannot serve two transitions, and
 * this boot needs one per frame.
 */
static uint32_t gOP2C3Prog;
static uint32_t gOP2C3ProgN;        /* program writes actually issued      */

/*
 * b580 -- THE RING, PER ARM.
 *
 * WHY THIS BOOT EXISTS. b578 and b579 both have exactly eight anomalous arms
 * -- 8, 22, 38, 52, 68, 98 with a damaged half, and 82, 112 with a third
 * colour -- on two different images, with two different variables. The gaps
 * between them alternate 14, 16, 14, 16, so the underlying period is about
 * THIRTY DRAWS, which is not a number either boot's change could produce.
 *
 * The wrap is already excluded by arithmetic: the capture wraps at draw 97 and
 * draw 177, so the ring's own period is about 80 draws, not 30. What is not
 * excluded is WHERE IN THE RING each draw starts. A draw that begins near the
 * end of the buffer, or one whose append raced a wrap, is a different draw from
 * one that begins at offset 0 -- and nothing in the record says which of the
 * eight arms those were.
 *
 * So this boot adds no mechanism and changes no colour. It records, per arm,
 * where the draw's own stream began, how long it was, whether the append
 * wrapped, what the fences returned, and the WPTR/RPTR pair the append saw. The
 * verdict then asks whether the eight arms cluster in that space. If they do,
 * the anomaly is the ring and the next boot is about the ring. If they do not,
 * the ring is excluded by measurement rather than by arithmetic, and the search
 * moves to whatever else has a period near 30 draws.
 *
 * One line per ARM, not per pair: the two arms of a pair are two submissions,
 * and the anomaly has appeared in each of them in a different boot (68/98 lost
 * the ODD arm's draw; 82/112 lost the even arm's constant block). A line that
 * printed only the pair would read one side and claim two.
 */
static uint32_t gOP2C3RingStart;
static uint32_t gOP2C3RingW;
static uint32_t gOP2C3RingNeed;
static uint32_t gOP2C3RingWrap;
static uint32_t gOP2C3RingLanded;
static uint32_t gOP2C3RingWp0;
static uint32_t gOP2C3RingWp1;
static uint32_t gOP2C3RingRp1;
static uint32_t gOP2C3RingSeq;

/*
 * b581 -- WHEN, as well as WHICH.
 *
 * b580 excluded the ring by measurement and left one number standing: two
 * clocks of exactly 60 SUBMISSIONS, offset 28. Nothing in this port counts in
 * sixties -- `gOP2ArmN` and `gOP2DrawSeq` are plain counters, the plugin has no
 * periodic logic, and the only periodic machinery was the ring, which is now
 * out. So the period belongs to something this port does not count, and the
 * only two candidates are a wall clock and a GPU-internal count. These four
 * fields are what separates them.
 *
 *   gap   wall time from the previous arm's line to this one's. If the eight
 *         anomalous arms sit at a near-constant gap while their `seq` drifts,
 *         something fires on a TIMER. If `seq` is constant and `gap` drifts,
 *         the period is inside the GPU and a slower or faster sweep would not
 *         move it.
 *   dur   the longest fence wait inside the arm. An arm whose submission
 *         stalled should be visible here even when its pixels are right.
 *   subs  how many submissions the arm made. A draw that never reached the
 *         ring is not a draw that landed, and `landed 4` cannot tell them
 *         apart on its own.
 *   fv    the fence value the last of them used, so `dur` is attributable to
 *         a specific four-dword handshake rather than to "the arm".
 *
 * Zeroed at the arm tick, not at the line, so the window is exactly one arm
 * (b580's line prints after the arm's draws, which would otherwise let arm 1's
 * work be counted against arm 2).
 */
static uint32_t gOP2C3ArmDurUs;     /* longest fence wait inside this arm   */
static uint32_t gOP2C3ArmSubs;      /* drawInto() submissions this arm      */
static uint32_t gOP2C3ArmFence;     /* fence value of the last submission   */
static uint64_t gOP2C3ArmPrevT;     /* previous arm line's timestamp, 0=none */

/*
 * b578 -- slot 14's mip[0] as the ODD arm left it.
 *
 * The pair is now two arms, so the two sides of the one variable cannot both
 * be read inside one arm: by the time the even arm's line prints, the page
 * holds the even arm's own write. This carries the odd arm's value across the
 * boundary so the verdict can compare the pair instead of the last writer --
 * the same reason b577 captured `mipb1` before draw 2, one arm wider.
 */
static uint32_t gOP2C3MipBPrev;

/*
 * b578 -- THE BLEND, DECIDED BEFORE THE PRE-FILL. The pre-fill has to know
 * whether this arm is compositing, because that is what decides whether draw
 * 2's destination is the other arm's pixels or the sentinel, so the blend
 * state is computed at the top of drawSurface() rather than in the overlap
 * branch.
 *
 * b579 -- gOP2BlendSaid is GONE with the blend rung it announced. It was the
 * one-shot that kept the transition printed once; b579's transition is the
 * program write, which prints every time it happens and counts itself, so the
 * flag has no writer left and -O2 would have deleted it and its string.
 */

/*
 * b576 -- WHICH TRANSPORT THE SAMPLER AND DESCRIPTOR LOADS USE.
 *
 * False is the indirect form this driver has used since b472 and the one b575
 * measured as one-shot; true is fd3's own SS_DIRECT, where the dwords ride in
 * the ring. Declared here, above op2_c3_tex_state(), for the reason b563 paid
 * for: a symbol defined below its user is a build error whose message names
 * the symbol and not the ordering.
 */
static bool     gOP2C3TexDirect;
/*
 * b566 -- THE BLEND FLAG. Not a page and not a program: it changes two dwords
 * in the 0x20c0 packet (MRT0.CONTROL and MRT0.BLEND_CONTROL), which the stream
 * writes on every draw, so it needs no bind and no invalidation. That is the
 * whole reason this test is one variable.
 */
static bool     gOP2BlendOn;
/*
 * b567 -- THE OVERLAP. Two draws per arm instead of one, the second clipped to
 * the left half by the screen scissor and pointed at the other texture page.
 * A flag rather than a page: both mechanisms it uses (the scissor global and
 * mip[0]) are already written on every draw.
 *
 * b566's gOP2FsOne, A306_ONE_ARM and A306_BLEND_ARM are gone: this boot has no
 * alpha-1.0 rung, because the alpha comes from the TEXEL now (0x80 in the
 * green dword) rather than from a second fragment program. Two macros for one
 * arm number would have been two places to change it.
 */
static bool     gOP2Overlap;
#define A306_OVERLAP_SPLIT  32U     /* the second quad's right edge, px     */
#define A306_OVERLAP_ARM    0U      /* b578: the pair runs from arm 2      */
/*
 * b568 -- THE SEPARATOR. b567's overlap left the left half at draw 1's colour
 * in all 60 arms, and TWO mechanisms produce that identically:
 *
 *   the scissor discarded every fragment of draw 2, or
 *   mip[0] never moved back to page A, so draw 2 wrote draw 1's colour.
 *
 * Both give "left half unchanged" and both give `changed 0`, so no number in
 * b567's capture separates them. This rung does, by removing ONE of them:
 * for arms 61..75 the second draw is NOT clipped, so it differs from draw 1
 * by mip[0] alone.
 *
 *   whole box 0x8000ff00   the page switch works; the scissor was the killer
 *   whole box 0xffff00ff   the page switch does not reach the second draw,
 *                          and the scissor is innocent
 *
 * From arm 76 the clip returns, so the same frame still carries the three
 * regions b567 asked for.
 */
#define A306_SPLIT1_ARM     0U      /* b575: the split is unconditional   */
/*
 * b578 -- THE PAIR, AND THE BLEND RUNG ACROSS IT.
 *
 * b577 proved the texture state is captured once per ARM: slot 14 pointed at
 * page A for draw 2, the descriptor was byte-identical, and draw 2 still
 * sampled page B. b565 moved the same entry ACROSS arms and the colour
 * followed. So the composite moves across the boundary:
 *
 *   odd  arm   pre-fill, then draw 1: whole box from page B   0xffff00ff
 *   even arm   NO pre-fill, then draw 2: left half from page A
 *
 *   pairs  1.. 30 (arms 1..60)   no blend
 *                  left 0x8000ff00 if the state updates across the boundary
 *   pairs 31.. 60 (arms 61..120) blend
 *                  left 0x??7f807f = the MIX, i.e. F5 test 3b
 *
 * The unblended rung is what keeps the blend from being confounded with the
 * page: a mix proves nothing if the two arms never sampled different pages.
 * The right half is the odd arm's output, never repainted -- the control.
 */
#define A306_PAIR_BLEND_ARM 60U     /* blend ON from the next arm draw    */
/*
 * b579 -- WHERE THE PROGRAM SWAP STARTS.
 *
 * Reuses b578's arm boundary and its pair, because the frame shape is already
 * the right one: the odd arm paints the whole box and the even arm paints only
 * its left half, so one frame carries two regions that two different arms
 * wrote. b578 varied the PAGE across that boundary; this varies the PROGRAM
 * and pins the page, so a half that changes colour can only have changed
 * because the program did.
 *
 *   pairs  1.. 30 (arms 1..60)   BOTH arms kIr3SamTex, page B
 *                  left 0xffff00ff right 0xffff00ff -- the control
 *   pairs 31.. 60 (arms 61..120) even arm kIr3FsProbe, page B still
 *                  left 0xffbfffff right 0xffff00ff -- F5 test 4
 *
 * The control rung is not decoration: without it, a left half of 0xffbfffff
 * would be equally consistent with "the probe ran" and with "the sampler
 * never ran on this half at all".
 */
#define A306_PROG_SWAP_ARM  60U     /* the probe from the next arm draw   */
/*
 * b576 -- WHERE THE TRANSPORT RUNG STARTED. Kept as a documented constant and
 * not as a rung: b577 pins gOP2C3TexDirect false, because b576 measured the
 * transport as inert in 28+28 frames. Flip this back to a live comparison
 * only if something else makes the descriptor refresh.
 */
#define A306_TEX_DIRECT_ARM 90U
/*
 * b566 -- RB BLEND, the field F5's composite test needs and this stream has
 * never written. docs/08 has carried RB_MRT[0].BLEND_CONTROL at 0x20c7 as 0
 * since the register map was written, and 0 means "no blend": the RB writes the
 * fragment's colour and never reads what is already there. The layout is
 * a3xx.xml's (RB_MRT array at 0x20c4, stride 4, CONTROL at +0, BLEND_CONTROL at
 * +3), not a reconstruction:
 *
 *   RB_MRT[0].CONTROL       0x20c4  READ_DEST_ENABLE(3) BLEND(4) BLEND2(5)
 *   RB_MRT[0].BLEND_CONTROL 0x20c7  RGB_SRC_FACTOR(0..4) RGB_OPCODE(5..7)
 *                                   RGB_DEST_FACTOR(8..12) ALPHA_SRC(16..20)
 *                                   ALPHA_OPCODE(21..23) ALPHA_DEST(24..28)
 *                                   CLAMP_ENABLE(29)
 *
 * SRC_ALPHA(6) / ONE_MINUS_SRC_ALPHA(7) with ADD(0) is GL's usual
 * src*a + dst*(1-a). It is chosen because the program this boot runs from arm
 * 61 has alpha 0.5, so the result must land STRICTLY BETWEEN the fragment's
 * colour and the destination's -- a value no single-writer path can produce.
 * ADD is 0 for both RGB and alpha, so those two fields are zero and only the
 * four factors and CLAMP_ENABLE are packed.
 *
 * A306_MRT0_CONTROL is defined HERE rather than beside its own long comment
 * further down, because these two words are built from it and the tick logs
 * them; a macro must precede its user, which is b563's error and was this
 * boot's first build error in the same shape.
 */
#define A306_MRT0_CONTROL       ((12U << 8) | (0x0fU << 24))
#define A306_MRT0_BLEND_MIX     ((6U << 0) | (7U << 8) | \
                                 (6U << 16) | (7U << 24) | (1U << 29))
#define A306_MRT0_CONTROL_BLEND (A306_MRT0_CONTROL | (1U << 3) | \
                                 (1U << 4) | (1U << 5))

/*
 * b550 -- the FRAGMENT shader page's physical address. Moved up here by b555
 * so op2_c3_fs_arm_tick() can print it; set unconditionally in
 * drawPrepare(), so it cannot vary by arm.
 */
static uint32_t gOP2ShaderFsPhys;
#define A306_FS_ALT_ARM 60U
/* b562: the known-good control sits between the two, so the sampler's
 * transition is read against a colour measured in THIS boot. */
#define A306_FS_TEX_ARM 90U
/* b565: the texture changes at this arm draw, so the sampler rung splits into
 * "page A" (the control) and "page B" (the four changed texels). */
#define A306_TEX_B_ARM  90U
/* b565 -- the four texels the coordinate can reach, each a different colour so
 * the colour that comes back NAMES the texel. Defined here because the tick
 * logs them and the fill below uses them. */
#define A306_TEX_B_RED      0xff0000ffU   /* (3,7) R=ff                */
#define A306_TEX_B_GREEN    0xff00ff00U   /* (4,7) G=ff                */
#define A306_TEX_B_BLUE     0xffff0000U   /* (3,8) B=ff                */
#define A306_TEX_B_MAGENTA  0xffff00ffU   /* (4,8) R=ff B=ff           */
#define A306_TEX_B_X0       3U
#define A306_TEX_B_Y0       7U


/*
 * b540 -- SELECT AT INIT: ONE BIND, BEFORE THE FIRST DRAW OF THE BOOT.
 *
 * The bind has now been measured in both places a drawing submission allows.
 * Inside a draw (arm 13, b520/b521) it wedges the CP at fences 0/4. In a
 * submission of its own (b537/b539) it retires 4/4 eight times out of eight
 * and the next draw still writes 0xffffffff.
 *
 * Those two results together say the submission boundary is not what matters.
 * What is left is ORDER: by the time arm 15's bind ran, fourteen arms had
 * already drawn and the SP had fetched its program from that address, and
 * b436 measured this GPU's fetches to be cached per address -- the same
 * address with new contents returns the old bytes. A bind issued after the
 * fetch cannot undo it. A bind issued before any fetch is the only one the
 * cache has no answer for.
 *
 * So the same bind, same address, same stream, is issued once here -- at the
 * top of the first drawInto of the boot, before anything has been drawn.
 */
static bool gOP2InitBound;

extern "C" void
op2_c3_fs_where(uint32_t where)
{
	gOP2FsWhere = where;
}

extern "C" void
op2_c3_fs_arm(bool armed)
{
	gOP2FsArm = armed;
}

/*
 * b472 -- THE FIRST TEXTURE INSTRUCTION THIS DRIVER HAS EVER EXECUTED.
 *
 * Ten dwords, five instructions, exactly kIr3FsProbe's length, so
 * SP_FS_LENGTH_REG, the OBJ_OFFSET, the HLSQ footprint and every packet
 * length in the submission are untouched. The program is the only variable.
 *
 *   mov.f32f32 r1.x, c0.x           the UV, from the constant file
 *   mov.f32f32 r1.y, c0.y
 *   sam.f32    r0.xyzw, r1.xy, s#0, t#0
 *   end
 *   nop                             never reached; pads to five
 *
 * WHY THE UV COMES THROUGH A GPR AND NOT STRAIGHT FROM THE CONSTANT.
 * `#cat5-src1` in ir3-cat5.xml is `#reg-gpr` and nothing else -- cat5 has no
 * constant source form at all, unlike cat1. So a texture coordinate must be
 * in a register before the fetch, and the two movs are not decoration.
 *
 * WHY r1 AND NOT r0. r0 is the fragment output (SP_FS_MRT[0] names regid
 * (0,0)), so the sample has to write it and the coordinate must live
 * somewhere else. r1 is never read by anything else in this program.
 *
 * THE ENCODING, DERIVED FROM ir3-cat5.xml + ir3-common.xml:
 *
 *   bit  0      FULL          1   destination is f32
 *   bits 1:8    SRC1          #reg-gpr r1.xy -> (GPR 1 << 2) | SWIZ 0 = 4
 *                              placed at bit 1, so dword0 = (1<<0)|(4<<1) = 9
 *   bits 9:16   SRC2          0   NUM_SRC is 1 for `sam` and O is clear
 *   bit  18     pattern 0     from #instruction-cat5-tex
 *   bits 19:20  BASE_HI       00  asserted by #instruction-cat5-tex-base
 *   bits 21:24  SAMP          s#0
 *   bits 25:31  TEX           t#0
 *   bits 32:39  DST           #reg-gpr r0.xyzw -> 0
 *   bits 40:43  WRMASK        0xf
 *   bits 44:46  TYPE          1 = f32        (#type)
 *   bit  47     BASE_LO       0              (asserted)
 *   bit  48    3D, 49 A, 50 SV, 51 S2EN_BINDLESS, 52 O, 53 P   all 0
 *   bits 54:58  opcode        00011 = `sam`  (#instruction-cat5-tex pattern)
 *   bit  59 JP, 60 SY         0
 *   bits 61:63  cat5          101
 *
 *   dword0 = 0x00000009
 *   dword1 = 0xf<<40 | 1<<44 | 3<<54 | 5<<61 = 0xa0c01f00
 *
 * `end` is kIr3FsProbe's own dword pair, byte for byte.
 *
 * NO DELAY SLOTS AFTER THE SAMPLE, AND THAT IS DERIVED, NOT ASSUMED.
 * ir3_delay.c:92 -- "As far as we know, shader outputs don't need any delay",
 * the branch that returns 0 for a consumer of OPC_END. A texture producer
 * also returns 0 unconditionally (`is_sy_producer(assigner) -> return 0`),
 * because cat5 dependencies are expressed with the (sy) bit on the CONSUMER
 * and not with nops. `end` reads no register, so there is no consumer to
 * carry (sy). If r0 comes back as zero everywhere on this boot, the missing
 * (sy) on `end` is the first thing to test -- it is the one convention here
 * that the reference states only as "as far as we know".
 */
static const uint32_t kIr3SamTex[10] = {
	0x00000000U, 0x20244004U,   /* mov.f32f32 r1.x, c0.x                 */
	0x00000001U, 0x20244005U,   /* mov.f32f32 r1.y, c0.y                 */
	0x00000009U, 0xa0c01f00U,   /* sam.f32 r0.xyzw, r1.xy, s#0, t#0      */
	0x00000000U, 0x03000000U,   /* end                                   */
	0x00000000U, 0x00000000U,   /* nop -- padding to five, unreachable   */
};

/*
 * b603 -- THE VARYING, READ AND SCALED, THEN SAMPLED. M6.1.
 *
 * Five instructions, ten dwords: EXACTLY kIr3SamTex's length, so every
 * length and offset register in the submission is untouched and the program
 * is the only variable. That property is what has made every program swap
 * attributable since b514, and it is why this design was chosen over the
 * one §7.140 derived (a 7-instruction vertex program plus a second
 * attribute), which would have moved A306_INSTRLEN and both length
 * registers as well as the program.
 *
 * WHAT WAS WRONG WITH kIr3SamTex. Its two leading movs read `c0.x`/`c0.y`,
 * which are CONSTANTS -- the same value for every fragment in the draw. So
 * every fragment sampled the same texel and no image could composite, no
 * matter what the texture address held (§7.138). The gap was never the
 * descriptor; it was that this driver had no interpolated value anywhere.
 *
 * WHY THE VERTEX PROGRAM DOES NOT CHANGE (§7.141). `kIr3FetchVertex` reads
 * r1 -- the fetched attribute -- into r0 and never writes r1, and the bind
 * declares `SP_VS_OUT[0].A_REGID = regid(1,0) = 4` -- r1. So r1 at the end
 * of the vertex program still holds the attribute, per vertex, which is
 * what a varying wants, with no instruction spent on it. `TOTAL_IN` stays 2
 * and no second attribute is needed.
 *
 * CORRECTION (§7.143). This note used to say the program "loads the
 * position into r1", which is the opposite direction: r1 is the SOURCE and
 * r0 the destination. The misreading is not cosmetic -- it is what made
 * "export r1" feel already-true, and the register field was then written
 * as 0x608, which is regid(2,0), r2. See SP_VS_OUT[0] at :11280.
 *
 * THE SCALE LIVES HERE, NOT IN THE VERTEX STAGE. The varying arrives in
 * PIXELS, because this driver's geometry follows vertex data. The two
 * mul.f turn that into 0..1 UV using c0.x = 1/w and c0.y = 1/h, which is
 * cheaper than growing the vertex program and keeps the length invariant.
 *
 * THE ENCODINGS, DERIVED FROM ref/mesa-22.3.6 AND NOT RECALLED:
 *
 *   ldlv.f32 r1.xy, l[8], 2   cat6: bit0 = 0, OFF 1:13 = 8, bits 22:23 = 11,
 *                             SIZE 24:31 = 2, DST 32:39 = 4, OPC 54:58 =
 *                             11111, TYPE 49:51 = 1 (f32), cat6 61:63 = 110
 *                             -> dword0 = 2<<24 | 3<<22 | 8<<1 = 0x02C00010
 *                                dword1 = 6<<61 | 0x1F<<54 | 1<<49 | 4<<32
 *                                        = 0xC7C20004
 *   mul.f32 r1.x, r1.x, c0.x  cat2: SRC1 0:15, SRC2 16:31, DST 32:39,
 *                             opcode 53:58 = 000011, cat2 61:63 = 010.
 *                             GPR src = (regid<<2)|swiz, so r1.x = 4 and
 *                             r1.y = 5. A CONSTANT src sets bit 12 of its
 *                             16-bit field (#multisrc-const pattern 11:13 =
 *                             x10) and carries #reg-const: SWIZ 0:1,
 *                             CONST 2:10. c0.x = num 0 -> swiz 0, const 0
 *                             -> field 0x1000; c0.y = num 1 -> swiz 1 ->
 *                             field 0x1001.
 *                             -> dword0 = 4 | 0x1000<<16 = 0x10000004
 *                                dword1 = 2<<61 | 3<<53 | 4<<32 = 0x40C00004
 *                             -> r1.y: 0x10010005 / 0x40C00005
 *
 * The `sam` and `end` pairs are kIr3SamTex's own dwords, byte for byte --
 * the sampler state and the fetch are unchanged, only the coordinate is.
 *
 * WHAT IT PREDICTS. The texture page is b561's 16x16, white for x < 8 and
 * black for x >= 8. A correct UV therefore splits the band at its midpoint:
 * `other 158976` (white, x < 621) + `zero 158976` (black) on layer B. One
 * colour everywhere means the varying was flat or never delivered; a split
 * at 1/16 of the width means the scale is missing and UV is unscaled.
 */
static const uint32_t kIr3FsVarTex[10] = {
	0x02C00010U, 0xC7C20004U,   /* ldlv.f32 r1.xy, l[8], 2               */
	0x10000004U, 0x40C00004U,   /* mul.f32 r1.x, r1.x, c0.x              */
	0x10010005U, 0x40C00005U,   /* mul.f32 r1.y, r1.y, c0.y              */
	0x00000009U, 0xa0c01f00U,   /* sam.f32 r0.xyzw, r1.xy, s#0, t#0      */
	0x00000000U, 0x03000000U,   /* end                                   */
};



/*
 * b555 -- COUNT THE ARM DRAWS AND DECIDE WHEN TO MOVE THE ADDRESS.
 *
 * Called by the KMD once per SUB_SHADED, immediately after op2_c3_fs_arm(true)
 * and therefore BEFORE drawSurface() builds the stream -- which is what makes
 * the flip apply to the draw it is counted on rather than to the one after it.
 *
 * The count is of SUBMISSIONS, not of drawInto() calls: the fill draws that
 * b532 issues are nested inside an arm's own drawInto with the arm flag still
 * set, so a counter inside drawInto would count up to 160 draws for one arm.
 * OP2AGX is the only place that knows a submission from a draw.
 *
 * A guard that fires says so: with no page B there is nothing to declare, and
 * a silent flip would make this boot a null about an address that was never
 * changed.
 */
extern "C" void
op2_c3_fs_arm_tick(void)
{
	gOP2ArmN++;
	/*
	 * b581 -- each arm's timing window opens here, at the one place that
	 * knows a submission is an arm. `dur` is a max and `subs` a count, so
	 * both have to start at zero or arm N would inherit arm N-1's stall.
	 */
	gOP2C3ArmDurUs = 0U;
	gOP2C3ArmSubs  = 0U;
	gOP2C3ArmFence = 0U;
	/*
	 * b578 -- WHICH HALF OF THE PAIR THIS ARM IS. Arm 1 is the first of
	 * the first pair (it goes through the single-draw path, which does the
	 * same thing draw 1 does), so the compositing arm is the EVEN one.
	 *
	 * Set here and not in drawSurface() because drawSurface() is also
	 * called by the plugin's own draws, where gOP2ArmN is not an arm at
	 * all; the tick is the only place that knows a submission is an arm.
	 */
	gOP2C3PairSecond = ((gOP2ArmN & 1U) == 0U);
	if (gOP2FsAltOn || gOP2VsAlt) {
		return;
	}
	/*
	 * b567 -- F5 TEST 3b, THE OVERLAP. Three transitions; the first two are
	 * changes that apply to every rung after them, so they are not
	 * variables between rungs:
	 *
	 *   arm draw 1    FS page <- kIr3SamTex     one bind, all rungs
	 *                 mip[0]  <- page B         one draw, all rungs
	 *   arm draw 61   two draws per arm         the overlap
	 *   arm draw 91   blend ON                  the test
	 *
	 * Arms 1..60 are ONE draw of page B over the whole box. From 61 the box
	 * is drawn twice: page B over the whole box, then page A -- green at
	 * alpha 0x80 -- clipped to x < 32. The overlap is x 0..31 and it is the
	 * only place the two draws meet, so one frame carries all three regions:
	 *
	 *   rung 1  whole box     0xffff00ff   magenta, page B
	 *   rung 2  left/right    0x8000ff00 / 0xffff00ff   the last quad
	 *   rung 3  left/right    0x??7f807f / 0xffff00ff   the MIX
	 *
	 * The mix is computed per channel, not typed: with src_alpha = 0x80 =
	 * 128/255 and dst = magenta, R and B are 255*(255-128)/255 = 127 and G
	 * is 255*128/255 = 128 -- both exact, so the RGB of the mix is fixed at
	 * B=0x7f G=0x80 R=0x7f whatever rounding the RB uses. Alpha is NOT
	 * exact (128^2/255^2 does not land on an 8-bit boundary), so the verdict
	 * masks it and says why.
	 */
	if (!gOP2FsTex) {
		if (gOP2ShaderFsVirt == NULL || gOP2ShaderFsPhys == 0U ||
		    gOP2C3TexPhys == 0U || gOP2C3TexBPhys == 0U) {
			if (gOP2FsAltRefused++ == 0U) {
				IOLog("OP2 GPU8916 F4b-2b: b574 REFUSED at arm "
				    "draw %u: FS page %p/0x%08x, tex A 0x%08x "
				    "tex B 0x%08x -- the sampler is not "
				    "installed\n",
				    (unsigned)gOP2ArmN, gOP2ShaderFsVirt,
				    (unsigned)gOP2ShaderFsPhys,
				    (unsigned)gOP2C3TexPhys,
				    (unsigned)gOP2C3TexBPhys);
			}
			return;
		}
		/*
		 * b621 -- THE PAYLOAD WAS THE ONLY THING WRONG.
		 *
		 * b620 removed the probe write (§7.159) and the page came back as
		 * 0x8000ff00 -- A306_TEX_A_HALF_DW, "green, alpha 0x80", page A's
		 * texel -- because THIS write, at arm draw 1, had already replaced
		 * the declared program at arm draw 2's expense. There have been two
		 * unconditional writers to this page since b574, and the page has
		 * been one of THEM, never the declaration.
		 *
		 * The block must not be deleted: it is what sets gOP2FsCacheInv,
		 * gOP2FsRewrite and gOP2FsFlipPending, the re-arm of §7.106 without
		 * which a rewritten page is never re-fetched. The PROTOCOL is
		 * needed; only the PAYLOAD was wrong. So it now writes the program
		 * the plugin declared, and the re-arm runs over that.
		 *
		 * One expression. No call added or removed, no condition
		 * restructured -- the b608-b612 class that boots.
		 */
		memcpy(gOP2ShaderFsVirt, kOp2FsProgs[gOP2FsProg].prog,
		    A306_INSTRLEN * 8U);
		op2_flush_dcache((vm_offset_t)gOP2ShaderFsVirt, PAGE_SIZE);
		gOP2FsTex = true;
		gOP2FsCacheInv = true;
		gOP2FsRewrite = true;
		gOP2FsFlipPending = true;
		/*
		 * b567 -- and the PAGE, at the same arm. Both are "the whole
		 * rung samples page B", and both are one-shot. A tick that set
		 * only the program would leave mip[0] on page A until the
		 * overlap branch re-called drawPrepare(), which would make rung
		 * 1 a reading of page A's green and the transition at 61 a
		 * reading of two changes instead of one.
		 */
		gOP2TexB = true;
		IOLog("OP2 GPU8916 F4b-2b: b578 FS SAMPLER at arm draw %u: page "
		    "0x%08x <- the DECLARED program (b621), slot 14 mip[0] <- "
		    "page B 0x%08x. From arm 2 the frame is a PAIR of arms: "
		    "odd arms draw page B over the whole box, even arms "
		    "composite page A on the left half\n",
		    (unsigned)gOP2ArmN, (unsigned)gOP2ShaderFsPhys,
		    (unsigned)gOP2C3TexBPhys);
		return;
	}
	if (!gOP2Overlap) {
		if (gOP2ArmN <= A306_OVERLAP_ARM) {
			return;
		}
		gOP2Overlap = true;
		IOLog("OP2 GPU8916 F4b-2b: b578 OVERLAP ON at arm draw %u "
		    "(after %u): odd arms pre-fill and draw page B over the "
		    "WHOLE box; even arms skip the pre-fill and composite "
		    "PAGE A on x<%u over those pixels. The page moves in the "
		    "mip table (slot 14's mip[0]), INDX stays pinned at 14. "
		    "Right half must stay 0xffff00ff (the odd arm's output, "
		    "the control); left half is 0x8000ff00 unblended and "
		    "0x??7f807f blended if the state updates across the arm "
		    "boundary\n",
		    (unsigned)gOP2ArmN, (unsigned)A306_OVERLAP_ARM,
		    (unsigned)A306_OVERLAP_SPLIT);
		return;
	}
	/*
	 * b577 -- THE TRANSPORT RUNG IS GONE. b576 moved it (SS_INDIRECT ->
	 * SS_DIRECT at arm 91) and the frame did not move, on either half, in
	 * 28 frames per rung. A variable that has been measured as inert is
	 * not a rung any more: it is a second way for the boot to be wrong.
	 * `gOP2C3TexDirect` therefore stays false for the whole run and the
	 * SS_DIRECT branch in op2_c3_tex_state() is dead code kept only so
	 * the measurement stays reproducible by flipping one constant.
	 */
	gOP2C3TexDirect = false;
	/*
	 * b578 -- THE BLEND IS NO LONGER A TRANSITION HERE. It is a property of
	 * the compositing arm and is set in drawSurface() from gOP2ArmN, so a
	 * one-way tick here would either pre-empt it or fight it. The transition
	 * is still logged, from the place that uses it.
	 */
}

/*
 * A local compare rather than strcmp: this file includes no string header, and
 * a missing declaration for strcmp in a kext is a build failure at best. The
 * names are short, equal-length prefixes of each other, so the loop is also
 * exactly the semantics wanted -- full equality, no prefix match.
 */
static bool
op2_c3_streq(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b) {
		a++;
		b++;
	}
	return *a == *b;
}

/*
 * Resolve a name to a program index and select it. Returns -1 for a name the
 * table does not carry, and leaves the selection untouched in that case -- a
 * refusal must not change what the next draw would run.
 */
extern "C" int
op2_c3_fs_select(const char *name)
{
	if (name == NULL || name[0] == '\0') {
		return -1;
	}
	for (uint32_t i = 0; i < OP2_FS_PROG_COUNT; i++) {
		if (op2_c3_streq(name, kOp2FsProgs[i].name)) {
			gOP2FsProg = i;
			/*
			 * b552 -- a name now exists. The init bind waits for
			 * this, so the first fetch carries a named program
			 * instead of index 0's default.
			 */
			gOP2FsNamed = true;
			return (int)i;
		}
	}
	return -1;
}

/*
 * b554 -- NAME A PROGRAM WITHOUT DRAWING.
 *
 * This is the whole of b554's kernel side. It is op2_c3_fs_select() plus a log
 * line, and the log line is the experiment: `draws` is how many draws had
 * already reached drawInto when the name arrived. b553 proved the program is
 * decided by the page's content at the first draw of the boot, so the number
 * that decides this rung is whether that count is 0.
 *
 * It is printed BEFORE the selection is applied, because op2_c3_fs_select()
 * sets gOP2FsNamed and a count taken afterwards could not distinguish "no draw
 * had happened yet" from "a draw had happened and was already named".
 */
extern "C" int
op2_c3_fs_declare(const char *name)
{
	uint32_t draws = gOP2WaitN;
	bool wasNamed = gOP2FsNamed;
	bool wasBound = gOP2InitBound;
	int idx = op2_c3_fs_select(name);

	IOLog("OP2 GPU8916 F4b-2a: b554 DECLARE \"%s\" -> prog %d, "
	    "%u draw(s) before this name (named %u, initbound %u), "
	    "expect %08x\n",
	    (name != NULL) ? name : "(null)", idx, (unsigned)draws,
	    (unsigned)wasNamed, (unsigned)wasBound,
	    (idx >= 0) ? (unsigned)kOp2FsProgs[idx].expect : 0U);
	return idx;
}

extern "C" uint32_t
op2_c3_fs_expect(void)
{
	return kOp2FsProgs[gOP2FsProg].expect;
}

extern "C" const char *
op2_c3_fs_name(void)
{
	return kOp2FsProgs[gOP2FsProg].name;
}

/*
 * b401 -- THE CONSTANT READ LAST, INTO A BYTE THAT WAS JUST WRITTEN.
 *
 * b400 RESULT: the constant read first, three immediates after it, stored
 * 0xffffff00 uniformly over all 4,096 dwords -- `fences 4/4`, `changed 4097`,
 * `outside 0`, 1,130,496 samples. So the FS *completes* a program containing a
 * constant-source instruction: the three immediates after it executed and
 * reached `end`. That retires "the FS aborts on a constant read" for good.
 *
 * What b400 cannot say is whether the read WROTE ZERO or wrote NOTHING. Its
 * one non-0xff byte is byte 0, and byte 0 is r0.x -- the destination of the
 * constant move, which is also the one byte that was never written by an
 * immediate. In b397-b399 the stale r0.x read 0x00 in both observed per-thread
 * patterns, so "wrote 0" and "wrote nothing" both produce 0xffffff00.
 *
 * The fix is ordering, not a new field: write all four bytes with immediates
 * first (b396's exact control), then make the LAST instruction a constant read
 * into r0.w. Whatever the read does to r0.w now shows against a byte that was
 * 0xff one instruction earlier:
 *
 *   mov r0.x, 1.0
 *   mov r0.y, 1.0
 *   mov r0.z, 1.0
 *   mov r0.w, c0.x    <-- the read under test, into the byte just set to 0xff
 *   end
 *
 * The source is c0.x (0.25 = 0x40), not c0.w, because c0.w is 1.0 and would be
 * indistinguishable from "wrote nothing". DST is r0.w, byte 3 of the stored
 * dword -- the W/alpha slot under every channel order, so this test does not
 * depend on the byte order either.
 *
 * PRE-REGISTERED, in one dword:
 *
 *   0xffffffff  byte 3 is still 0xff: the constant move wrote NOTHING. It is
 *               a no-op, and every constant experiment since b343 has been
 *               reading the register file. Next: why a legal cat1 mov-const
 *               does not commit -- CONSTFOOTPRINT (we write 3, fd3 writes
 *               constlen+1 = 5) is the only field in the const path that
 *               differs from fd3.
 *   0x00ffffff  byte 3 became 0x00: the move executed and read ZERO. The
 *               instruction commits and the constant file is empty where it
 *               reads -- the upload's placement (DST_OFF 256 vs
 *               CONSTOBJECTOFFSET 128) is the target, not the instruction.
 *   0x40ffffff  byte 3 became 0x40: c0.x ARRIVED. The constant path works and
 *               b397's non-uniform store has some other cause entirely.
 *   non-uniform four immediates did not all land: the store is not the colour
 *               and the previous verdict lines have to be re-read.
 *
 * Encoding, re-derived rather than recalled, because this is the third boot
 * whose answer hangs on it: ir3-common.xml `#reg-const` puts SWIZ at 0:1 and
 * CONST at 2:10 (encoded as num >> 2), so c0.x is SWIZ 0 / CONST 0 = low dword
 * 0x00000000 and DST swizzle 3 in the high dword's low byte gives 0x20244003.
 * `mov-const` requires pattern 11:31 = 0, bits 53:54 = 01, OPC 57:58 = 00 --
 * all satisfied. Five instructions, so no length register moves.
 *
 * b421 -- TWO FIELDS OF THAT ENCODING HAVE BEEN ZERO FOR EVERY BOOT.
 *
 * SWIZ (0:1) has only ever been 0 and CONST (2:10) has only ever been 0,
 * so every constant read this driver has made is c0.x. ir3-common.xml:77-86
 * defines `CONST = src->num >> 2` and `SWIZ = src->num & 3`, so:
 *
 *   c0.x   CONST 0, SWIZ 0   low 0x00000000   (b396-b420)
 *   c0.z   CONST 0, SWIZ 2   low 0x00000002   <- b421, byte 2
 *   c1.x   CONST 1, SWIZ 0   low 0x00000004   <- b421, byte 3
 *
 * The two reads land on different channels, so one stored dword reports
 * both fields independently: 0x80bfffff means both are right.
 */
static const uint32_t kIr3FsProbe[10] = {
	0x3f800000U, 0x20444000U,   /* mov.f32f32 r0.x, 1.0                  */
	0x3f800000U, 0x20444001U,   /* mov.f32f32 r0.y, 1.0                  */
	0x00000002U, 0x20244002U,   /* mov.f32f32 r0.z, c0.z  (SWIZ 2)       */
	0x00000004U, 0x20244003U,   /* mov.f32f32 r0.w, c1.x  (CONST 1)      */
	0x00000000U, 0x03000000U,   /* end                                   */
};

/*
 * b543 -- THE PROGRAM WE WRITE, IN EVERY COPY, READING TWO CONSTANTS THAT
 * THE PROGRAM CURRENTLY RUNNING DOES NOT READ.
 *
 * WHY THIS BOOT EXISTS. b542 moved kFsConst c0 and the surface's R channel
 * followed it on three points (c0.z = 1.0 -> 0xff, 0.75 -> 0xbf, 0.0 -> 0x00
 * from the kFsConstZero arm). So the fragment stage is executing SOMETHING
 * that reads the constant file. Under the 'BGRA' format the shader's
 * component 2 lands in R, so the measured mapping is r0.z -> R and
 * r0.w -> A -- and those are exactly the two registers kIr3FsProbe reads
 * from constants. The two channels that did NOT move are the two the probe
 * fills with the immediate 1.0. Two for two on the tail, two for two missed
 * on the head: either the probe is executing and its immediate moves are not
 * landing, or a program with the same tail is executing and none of our
 * bytes are running at all. A boot that only moves constants cannot tell
 * those apart, because every candidate produces a permutation of the same
 * four values.
 *
 * WHAT CHANGES. Two dwords: r0.z now reads c0.x (SWIZ 0, low dword
 * 0x00000000) and r0.w now reads c0.y (SWIZ 1, low dword 0x00000001), where
 * the probe read c0.z (SWIZ 2) and c1.x (CONST 1). c0.x = 0.25 and
 * c0.y = 0.50 -- the two values the block already carries and that appear
 * NOWHERE in either measured table, because b542 proved only c0.z reaches
 * the surface.
 *
 *   instruction                before            after
 *   mov r0.z, c0.z / c0.x      0x00000002        0x00000000
 *   mov r0.w, c1.x / c0.y      0x00000004        0x00000001
 *
 * The length is unchanged at A306_INSTRLEN, so SP_FS_LENGTH_REG, the
 * OBJ_OFFSET, the HLSQ footprint and every packet length in the submission
 * are untouched.
 *
 * WHERE IT IS WRITTEN. All three copies of the fragment program carry these
 * bytes: the FS page (drawPrepare), the block-6 state-memory upload
 * (stateProbe) and the shader bind's own upload (op2_c3_shader_bind). The
 * third is the one b515 flagged as unjudgeable -- "nobody could tell whether
 * it mattered, because the page carried the same bytes" -- and it is the last
 * CP_LOAD_STATE in front of the bind, so if any copy reaches the SP this is
 * the one that would win. Writing all three is what makes a null result mean
 * "none of our copies is the program" instead of "the wrong copy moved".
 *
 * THE ONE COPY LEFT ALONE IS THE CONTROL. op2_c3_shader_bind_fd3 (arm 13's
 * bind) still uploads kIr3CopyConst. If arm 13 alone differs from the other
 * fourteen, the bind's upload is the program; if every arm agrees, it is not.
 *
 * PREDICTION. R = 0x3f (0.25 x 255 = 63.75, so 0x3f or 0x40) and A = 0x7f
 * (0.50 x 255 = 127.5, so 0x7f or 0x80), in the surface histogram AND in the
 * fill histogram, on every arm except possibly 13. R staying 0xbf and A
 * staying 0xff means a fourth copy of the program exists and the search moves
 * to it. A and R moving together is the proof that the bytes we wrote are the
 * bytes that ran; either one alone would be one instruction landing.
 */
/*
 * b547 -- kIr3FsProbeXY with the two leading nops that the fetch appears to
 * skip. Ten dwords, five instructions: the length registers do not move, so
 * the program is the only variable. The nop is 0x00000000/0x00000000, the same
 * encoding kIr3SamTex already uses for its padding.
 */
static const uint32_t kIr3FsPad2XY[10] = {
	0x00000000U, 0x00000000U,   /* nop                                    */
	0x00000000U, 0x00000000U,   /* nop                                    */
	0x00000000U, 0x20244000U,   /* mov.f32f32 r0.x, c0.x   B = 0x3f        */
	0x00000001U, 0x20244001U,   /* mov.f32f32 r0.y, c0.y   G = 0x7f        */
	0x00000000U, 0x03000000U,   /* end                                     */
};

static const uint32_t kIr3FsProbeXY[10] = {
	0x3f800000U, 0x20444000U,   /* mov.f32f32 r0.x, 1.0                  */
	0x3f800000U, 0x20444001U,   /* mov.f32f32 r0.y, 1.0                  */
	0x00000000U, 0x20244002U,   /* mov.f32f32 r0.z, c0.x  (SWIZ 0)  b543 */
	0x00000001U, 0x20244003U,   /* mov.f32f32 r0.w, c0.y  (SWIZ 1)  b543 */
	0x00000000U, 0x03000000U,   /* end                                   */
};


/*
 * c0 for the vertex shader: (0, 0, 0, 1) is the centre of clip space, so a
 * single point lands in the middle of the render target. The fragment colour
 * is (1, 0, 0, 1) -- pure red -- because a red pixel in a readback cannot be
 * confused with an untouched buffer the way white or black can.
 */
/*
 * c0 for the vertex shader: the centre of pixel (0,0), not the centre of clip
 * space, and that is deliberate.
 *
 * With XOFFSET 31.5 and XSCALE 32 (fd3's translate - 0.5), NDC x maps to
 * 32x + 31.5, so NDC -31/32 = -0.96875 lands on 0.5 -- the centre of pixel 0.
 * A point at clip origin would land on pixel 31, which is 8060 bytes into the
 * target; a point at the origin lands on byte 0 of it. That is what makes the
 * last experiment in drawSysmem() possible: point the target at the status page
 * and the pixel lands on its first dword, in the one region of memory this
 * driver has *proved* the GPU can write (every fence is a write there).
 *
 * The fragment colour is (1, 0, 0, 1) -- pure red -- because a red pixel in a
 * readback cannot be confused with an untouched buffer the way white or black
 * can.
 */
/*
 * b360 -- c0 is (0.5, 0.5, 0, 1), not (-0.96875, -0.96875, 0, 1).
 *
 * The old value was chosen so that a 31.5/32 viewport would put NDC -31/32 on
 * the centre of pixel 0: 32 * (-0.96875) + 31.5 = 0.5. That arithmetic is
 * still right, and it is still the reason the point lands on dword 0 of the
 * target. It is also the reason the point could not survive a broken
 * perspective divide: -0.96875 is a *clip* coordinate, and every draw this
 * project has submitted has depended on the clipper and the divide turning it
 * into a window coordinate.
 *
 * b360's clear-pass run disables both (see A306_D4_CLIP_CLEARPASS), so the
 * vertex shader has to emit a window coordinate directly. 0.5 is the centre
 * of pixel 0 with a 1:1 viewport, which is the same pixel the old value
 * produced through the transform -- so the run changes one thing, not two.
 *
 * Through the old 31.5/32 viewport the same 0.5 lands on 32 * 0.5 + 31.5 =
 * 47.5, i.e. pixel 47 -- still inside a 64x64 target, so the control run does
 * not depend on the clear-pass run's arithmetic.
 */
static const uint32_t kVsConst[16] = {
	/*
	 * b427 -- (240.5, 427.5), THE CENTRE OF THE PANEL.
	 *
	 * It was (0.5, 0.5) from b360 to b426, and b422 read the vertex at
	 * `dw 0` and concluded the VS was not reading this block. **That
	 * conclusion was wrong, and the arithmetic behind it was already
	 * stale when it was written.**
	 *
	 * The live stream writes the viewport as
	 *
	 *     XOFFSET 0.0, XSCALE 1.0, YOFFSET 0.0, YSCALE 1.0
	 *
	 * (vpOne in op2_c3_sysmem_stream -- b361 replaced the 31.5/32
	 * viewport with 1:1), and GRAS_CL_CLIP_CNTL = 0x003b0000 sets
	 * VP_XFORM_DISABLE and PERSP_DIVISION_DISABLE. So the shader's
	 * output is the window coordinate directly:
	 *
	 *     window = c0.xy * 1.0 + 0.0 = c0.xy
	 *
	 * (0.5, 0.5) is therefore pixel (0,0) -- dword 0 of the target,
	 * which is exactly where b422 measured the vertex. **`dw 0` was not
	 * evidence of a fault; it was the correct prediction.** The
	 * reasoning that called it a fault carried the 31.5/32 arithmetic
	 * (32 * 0.5 + 31.5 = 47.5, i.e. dw 1007/3055) forward from a
	 * viewport that no longer existed -- the same class of mistake as
	 * reading A306_D4_CENTRE_DW's comment instead of its array.
	 *
	 * So b427 does not test the VS output register. It tests the only
	 * thing left: does the vertex MOVE when the constant moves?
	 *
	 *   240.5, 427.5  ->  pixel (240, 427)  ->  dw 205,200
	 *   0.5, 0.5      ->  pixel (0, 0)      ->  dw 0        (b422's)
	 *
	 * Two outcomes, 205,200 dwords apart, and neither is subtle.
	 */
	0x43708000U, 0x43d5c000U, 0x00000000U, 0x3f800000U,
	0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
};
/*
 * The two UVs, in the low half of c0.
 *
 * They are 4.5/16 and 12.5/16, not 4/16 and 12/16. With NEAREST filtering a
 * coordinate of exactly 0.25 lands on the boundary between texel 3 and texel
 * 4, and "which side of a boundary" is not a thing to leave to rounding on
 * the first boot of a new block. 4.5/16 is the centre of texel 4 and
 * 12.5/16 the centre of texel 12, both a full texel from any edge.
 *
 *   0.28125 = 9/32  = 1.125  * 2^-2  -> 0x3e900000
 *   0.78125 = 25/32 = 1.5625 * 2^-1  -> 0x3f480000
 */
#define A306_TEX_UV_WHITE_X     0x3e900000U
#define A306_TEX_UV_BLACK_X     0x3f480000U
/*
 * b472 -- moved here from below the texture block. These two are used by
 * kFsConst, 240 lines ABOVE where they were defined, and a macro must be
 * defined before use: the working tree did not compile. Values unchanged.
 */
static const uint32_t kFsConst[16] = {
	/*
	 * b387 -- four DIFFERENT channel values, not (1,0,0,1).
	 *
	 * b386 stored 0x00ff0000 into a target whose fragment shader is
	 * `mov r0 <- c0` with c0 = (1,0,0,1). No permutation of a
	 * (1,0,0,1) input can produce a dword with a single 0xff byte:
	 * the input has two 1.0 channels and the stored value has one.
	 * So either the channel order is exotic or the stored dword is
	 * not the fragment colour at all, and (1,0,0,1) cannot tell
	 * those apart.
	 *
	 * (0.25, 0.5, 0.75, 1.0) can. As RGBA8 UNORM that is
	 * (0x40, 0x80, 0xbf, 0xff), and as a little-endian dword with
	 * identity channel order it is 0xffbf8040. Every other channel
	 * order is a different, immediately readable permutation:
	 *
	 *   identity RGBA  0xffbf8040      ABGR  0x4080bfff
	 *   BGRA           0xffbf8040? no -- see the readback
	 *
	 * and a value that is NOT a permutation of {40,80,bf,ff} means
	 * the stored dword is not the fragment colour, which is a much
	 * larger finding than a swap.
	 */
	/*
	 * b425 -- c0.z and c1.x both 1.0, so the FS produces (1,1,1,1).
	 *
	 * b424's fill was 0x80bfffff, i.e. (1, 1, 0.75, 0.5), and the user
	 * saw it as "a lighter tint of green/blue". That is the right reading
	 * and it was not deliberate: 0.75 blue and 0.5 alpha were b387/b421's
	 * probe values, chosen so four DIFFERENT channels would prove the
	 * constant file. Those probes are closed.
	 *
	 * (1,1,1,1) stores as 0xffffffff and displays as pure white, opaque.
	 * Three properties make it the right colour for this boot:
	 *
	 *   it cannot be mistaken for the bootloader's image, which is dark
	 *   it cannot be mistaken for b424's cyan
	 *   alpha 1.0 removes the one thing that could still hide the fill --
	 *   a 50% alpha over an unknown background is a blend, and a blend
	 *   that comes out looking like the background is a false negative
	 */
	/*
	 * b472 -- c0.xy IS NOW THE TEXTURE COORDINATE, not a colour.
	 *
	 * The value is unchanged in shape and changed in meaning: the FS is
	 * `mov r1.xy, c0.xy; sam r0, r1.xy`, so the constant no longer says
	 * what colour to write, it says WHERE TO READ IT. 0.28125 is the
	 * centre of texel 4, which is in the texture's white half, so the
	 * draw still produces 0xffffffff and every count in this file that
	 * expects white still means what it meant.
	 *
	 * c0.z and c0.w are kept at 1.0 although nothing reads them now. A
	 * program that reads two components of a four-component block is not
	 * a reason to change the other two, and a value that is unchanged is
	 * one less difference to explain if the boot goes wrong.
	 */
	/*
	 * b542 -- THE CONSTANT BLOCK BECOMES THE EXPERIMENT.
	 *
	 * b541 measured that the box is a patchwork: four values in 256
	 * changed dwords, R = 1.0 and A = 1.0 in every one of them, and G
	 * and B each taking 0.0 or 1.0 independently (red x138, yellow
	 * x59, magenta x41, one intermediate x2). No program in this
	 * driver produces that, and the question the next boot has to
	 * answer is whether the block below reaches the output at all --
	 * because if it does, the patchwork is a constant being dithered,
	 * and if it does not, the per-pixel source is something nobody has
	 * named yet.
	 *
	 * So c0 becomes four DISTINCT values, none of them 0 or 1:
	 *
	 *   0.25 0x3e800000 -> 0x40      (was 0.28125, the white texel)
	 *   0.50 0x3f000000 -> 0x80      (was 0.28125)
	 *   0.75 0x3f400000 -> 0xbf      (was 1.0)
	 *   1.00 0x3f800000 -> 0xff      (unchanged on purpose: alpha stays
	 *                                1.0 if c0.w is what feeds it, so a
	 *                                blend cannot be mistaken for a
	 *                                colour that did not arrive)
	 *
	 * THE PREDICTION IS SET MEMBERSHIP, NOT ARITHMETIC. Today the box
	 * holds 0xffff0000 / 0xffffff00 / 0xffff00ff / 0xffffff29 and
	 * nothing else. If any channel reads c0, one of 0x40, 0x80 or 0xbf
	 * appears in the histogram, and which channel it appears in names
	 * the swizzle. If the histogram is unchanged, the block does not
	 * reach the output and the search moves off the constants entirely.
	 *
	 * c0.xy also changes which texel a sampler would read -- 0.25 is
	 * texel 4 (the white half) and 0.5 is texel 8 (the first black
	 * one) -- so a sampler in the path shows up as a change in the
	 * white/black balance, which is a second, independent witness in
	 * the same direction.
	 */
	0x3e800000U, 0x3f000000U, 0x3f400000U, 0x3f800000U,
	/*
	 * b421: c1.x was 0, and a zero read is indistinguishable from an
	 * empty constant file -- the same reason b387 replaced (1,0,0,1)
	 * with four distinct channels. b425 takes it to 1.0 for the reason
	 * above; the b421 readback (0x80bfffff) already proved entry 1 is
	 * addressable, so this is a value change, not a probe.
	 */
	0x3f800000U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
};

/*
 * b437 -- the erase colour, and the reason it is a constant block rather than
 * a new shader or a clear packet.
 *
 * Nothing in this driver can remove a pixel. Every draw so far has only added
 * white, which is why b436's twelve frames produced a row instead of motion:
 * a frame can be drawn somewhere new, but the previous one cannot be taken
 * away. Until it can, "animation" is just accumulation at a higher rate.
 *
 * There are three ways to erase on this chip and two of them are ruled out
 * here. RB_COPY_CLEAR (A306_D4_CLEAR) is a GMEM copy-clear and this target is
 * sysmem. A CP_MEM_WRITE per pixel is 1,320 writes for one 30x44 block, i.e.
 * 3,960 dwords -- the entire ring for a single erase.
 *
 * What is left is the fragment shader's own output, and the one thing that
 * makes it cheap: the FS constants are emitted INLINE in the ring
 * (op2_c3_load_state, CP_STATE_SRC_DIRECT), not fetched from the constant
 * page. So a different colour is a different set of ring bytes, and the CP
 * re-reads the ring on every submission -- fourteen different streams have
 * now run correctly, so that is measured, not assumed. No new address, no
 * cache hazard, no invalidate.
 *
 * The prediction does not depend on knowing what the FS does with zero. The
 * measurement is "the count of 0xffffffff in this rectangle", and ANY output
 * other than 0xffffffff is an erase. If the RB discards an alpha-0 fragment
 * the white survives and the boot says so -- which is the other thing worth
 * learning, and it is distinguishable.
 */
static const uint32_t kFsConstZero[16] = {
	/*
	 * b472 -- the erase is now "sample the black half of the texture",
	 * so this block is a coordinate too: 0.78125 is the centre of texel
	 * 12. The predicate the damage model uses is unchanged -- the erase
	 * must write 0x00000000 and the texel at texel 12 is 0x00000000 --
	 * but the way it is produced is entirely different, which is the
	 * point of the boot.
	 *
	 * If the TP ignores the coordinate and always returns texel 0, this
	 * block returns WHITE, and the signature is unmistakable: the erase
	 * would paint white and `damage` would report the whole vacated
	 * rectangle as undamaged.
	 */
	A306_TEX_UV_BLACK_X, A306_TEX_UV_BLACK_X, 0U, 0U,
	0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
};

/*
 * b438 -- which constant block the NEXT submission's FS load names, as a byte
 * offset into the constant page. 0 is kFsConst (white), 128 is kFsConstZero.
 *
 * b437 selected a pointer instead, in the shader bind, and measured nothing:
 * A306_D4_BIND_IN_DRAW is 0, so that bind is never emitted in a drawing
 * stream, and the pointer was read by nothing. The live stream loads its
 * constants by SS_INDIRECT from gOP2ConstPhys at the HEAD of every
 * submission -- which is also why b403's wedge does not apply here: that
 * boot put a CP_LOAD_STATE immediately in FRONT OF THE DRAW and lost it.
 *
 * 128 is free: the FS block is bytes 0..63 and the VS block 64..127. A
 * different offset is used rather than rewriting offset 0 in place because
 * b436 measured this GPU's fetches to be cached per address -- the same
 * address with new contents returns the old data.
 */
static uint32_t gOP2C3FsConstOff;

struct op2_c3_state {
	bool     ran;
	uint32_t ringStart;     /* dword index where this submission began */
	uint32_t ringEnd;
	uint32_t fences[A306_S2_FENCES];
	uint32_t landed;        /* how many of them arrived */
	uint32_t rptr;
	uint32_t wptr;
	uint32_t rbStatus;
	uint32_t hwFault;
	uint32_t intStatus;
	uint32_t ahbError;
	uint32_t meCntlBefore;  /* ME state on entry to this submission */
	uint32_t meCntlAfter;
	uint32_t meStatusBefore;
	uint32_t meStatusAfter;
	/*
	 * b308: CP_RB_RPTR before and after the rewind. `Before` is the number
	 * of dwords the stream used to be shifted by -- the head skip, measured
	 * rather than inferred -- and `After` proves the write took.
	 */
	uint32_t rptrBeforeRewind;
	uint32_t rptrAfterRewind;
} gOP2C3S;

/* The shader page's physical address, set by 2b, used by every draw. */
static uint32_t gOP2ShaderPhys;

/*
 * b550 -- the FRAGMENT shader page's physical address. DECLARED ABOVE, next
 * to the b555 page-B globals, because op2_c3_fs_arm_tick() prints it in the
 * flip line and that function sits earlier in the file than this block did.
 * The reason it is a global at all is unchanged: op2_c3_shader_bind() is a
 * static free function and cannot read fShaderFsPhys.
 */

/*
 * b420 -- the constant block's physical address, for SS_INDIRECT.
 *
 * Every boot from b396 to b419 uploaded constants with SS_DIRECT: the CP
 * writes the payload dwords out of the ring itself. fd3 uses SS_INDIRECT for
 * BO-backed constants (fd3_emit_const_bo, fd3_emit.c:59-81), where the same
 * packet carries an ADDRESS and HLSQ fetches the data -- a different hardware
 * path, not a different encoding. Nothing in this driver has ever used it.
 *
 * kFsConst is kernel data and its physical address is not something this
 * driver can name, so the block is copied into a page of its own, exactly as
 * the shader program is. A page of its own, not the FS program's, so that the
 * indirect load cannot disturb the program it is testing.
 */
static void *gOP2ConstVirt;
static uint32_t gOP2ConstPhys;

/*
 * b428 -- the vertex buffer's physical address, and the page behind it.
 *
 * Every vertex this project has ever drawn came from a CONSTANT: the VFD was
 * configured as fd3's zero-attribute group, CONSTFILL on, FETCHSIZE 0, and the
 * decode delivered one filled component to r0 -- so the VS never read memory
 * and `mov r0, c0` was the whole of the geometry. b427 proved that path works
 * and that the position is exact, which leaves the VFD's *other* job untested:
 * fetching a vertex out of a buffer and delivering it to a register.
 *
 * One page, two vertices, tightly packed float32x2 at stride 8. Both the
 * address the fetch register names and the register the decode writes are
 * named in this file, so the only new thing is that the bytes come from
 * memory the GPU reads rather than from a constant the CP carried.
 */
/*
 * ===========================================================================
 * b472 -- THE TEXTURE PATH. TP/TL, WHICH HAS NEVER EXECUTED IN THIS DRIVER.
 * ===========================================================================
 *
 * Every draw this project has ever submitted has had exactly one way to
 * produce a colour: the fragment shader copies a constant. That is why the
 * last twelve boots could tune a frame time and why none of them could draw
 * anything a compositor needs -- a window is a textured, blended,
 * interpolated quad, and two of those three blocks do not exist here at all.
 *
 * This boot brings up the first of them: TP (texture processor) sampling.
 * The design deliberately reuses the whole live path -- the same vertex
 * fetch, the same quad, the same 480-wide panel fills, the same damage
 * verification that has been green since b469 -- and changes exactly one
 * thing: where the fragment shader's colour comes from.
 *
 *   before   FS = mov r0.xyzw, c0.xyzw        the colour IS the constant
 *   b472     FS = mov r1.xy, c0.xy; sam r0, r1.xy, s#0, t#0
 *                                             the colour IS the texel the
 *                                             constant names
 *
 * That makes the existing verification the test. `fills: 409,920 of
 * 0xffffffff` and `damage 0/138/6` are already written, already exact, and
 * already green; if they stay green the texture delivered the texels and if
 * they do not, the way they break names the fault (see the log lines).
 *
 * EVERY CONSTANT BELOW IS DERIVED FROM THE REFERENCE, NOT RECALLED.
 *
 * Registers      a3xx.xml: TPL1_TP_FS_TEX_OFFSET 0x2342 is
 *                  SAMPLEROFFSET 0:7, MEMOBJOFFSET 8:15, BASETABLEPTR 16:31
 *                and the descriptors are NOT registers -- they are HLSQ
 *                state blocks, loaded with CP_LOAD_STATE.
 *
 * State blocks   adreno_pm4.xml, the a3xx CP_LOAD_STATE enum:
 *                  SB_FRAG_TEX = 2, SB_FRAG_MIPADDR = 3, SB_FRAG_SHADER = 6
 *                which is also the second, independent confirmation that
 *                this driver's CP_STATE_BLOCK_VS/FS (4/6) are right.
 *
 * What goes where
 *                fd3_emit.c emit_textures() is the whole mechanism, and it is
 *                three CP_LOAD_STATEs plus the TEX_OFFSET register:
 *
 *                  samplers   block SB_FRAG_TEX, type ST_SHADER,
 *                             DST_OFF 16, 2 dwords a unit
 *                  texconst   block SB_FRAG_TEX, type ST_CONSTANTS,
 *                             DST_OFF 16, 4 dwords a unit
 *                  mipaddrs   block SB_FRAG_MIPADDR, type ST_CONSTANTS,
 *                             DST_OFF 14*16, 1 dword a unit
 *
 *                and then TEX_OFFSET = 16 | 16<<8 | (14*16)<<16.
 *
 *                The three unit sizes disagree (2, 4 and 1 dwords) and the
 *                unit size is a property of the BLOCK, not of the type. That
 *                is not a guess: fd3 writes both the packet length and
 *                NUM_UNIT, and they agree at 2, 4 and 1. Port the arithmetic,
 *                not a remembered constant.
 *
 * TRANSPORT: SS_INDIRECT, NOT SS_DIRECT. fd3 uses SS_DIRECT here, but this
 * driver measured that SS_DIRECT does not deliver in the submission that
 * draws (b419/b420) and that SS_INDIRECT does (b423). The descriptors are
 * therefore placed in the same constant page HLSQ has already been proved to
 * fetch from, and named. The packet is 3 dwords instead of 6, 10 and 16.
 *
 * THE ONE THING THIS BOOT CANNOT DERIVE: whether the SP re-fetches its
 * program when SP_FS_OBJ_START changes. It does not need to -- the program
 * page is replaced in place, at the same offset, and no offset register
 * moves, so the boot is the same shape as every other program swap this file
 * has done (b393, b400, b409). The risk is recorded in the runner instead.
 */

/*
 * The texture. 16x16 RGBA8, row-major, 64 bytes a row -- LINEAR tiling, so
 * the bytes in the page ARE the image and a wrong pitch or a wrong address
 * shows up as a wrong colour rather than as nothing.
 *
 * Left half (x < 8) is white, right half is black, and both halves are
 * uniform in y so the V coordinate is not load-bearing. Those two colours
 * are chosen because they are exactly what the live path already expects:
 * the draw is 0xffffffff and the erase is 0x00000000, so the compositor's
 * damage model needs no change at all.
 */
#define A306_TEX_W              16U
#define A306_TEX_H              16U
#define A306_TEX_PITCH          (A306_TEX_W * 4U)        /* 64 bytes     */
#define A306_TEX_BYTES          (A306_TEX_PITCH * A306_TEX_H)
#define A306_TEX_WHITE_DW       0xffffffffU
#define A306_TEX_BLACK_DW       0x00000000U
#define A306_TEX_SPLIT          8U                       /* first black x */
/*
 * b567 -- ONE GREEN TEXEL AT 50% ALPHA, and it is the whole reason the
 * composite can be measured with the pages that already exist.
 *
 * A blend needs a source whose alpha is not 1.0, or the second draw simply
 * replaces the first and the "overlap" is the last quad. Page B's four texels
 * are all opaque and kIr3MovHalf (0x80808080) is a different PROGRAM, which
 * would cost a bind per draw. Changing one texel of page A costs one dword and
 * no program at all: the fragment colour becomes green at alpha 0.5, so
 * SRC_ALPHA / ONE_MINUS_SRC_ALPHA mixes it with whatever the first draw left.
 *
 * GREEN, AND THE REASON IS THE PREDICTION, NOT THE PANEL. The destination is
 * page B's magenta (R=ff, G=00, B=ff), whose zero channel is GREEN -- so the
 * source that is farthest from it in every channel is green, and the midpoint
 * is near-grey: no single-writer path in this driver can produce a grey out of
 * a magenta and a green draw. White would have mixed to a pink two channels
 * away from the destination, which a mis-scaled factor could still produce.
 *
 * It is also the one colour for which the byte order of the texel does not
 * matter: 0x8000ff00 is R=00 G=ff B=00 under byte 0 = R AND under byte 0 = B,
 * and the mix of two colours whose R and B are equal is the same dword under
 * either convention. b565 could not settle the byte order -- magenta is
 * symmetric in R and B -- so this boot does not ask it to.
 *
 * It is written at the coordinate the sampler is now KNOWN to read -- (4,8),
 * from b565's answer -- rather than at all four the boundary allowed.
 */
#define A306_TEX_A_HALF_DW      0x8000ff00U  /* green, alpha 0x80 */

/*
 * The sampler, two dwords (A3XX_TEX_SAMP, a3xx.xml).
 *
 *   dword0  CLAMPENABLE 0, MIPFILTER_LINEAR 0, XY_MAG NEAREST(0),
 *           XY_MIN NEAREST(0), WRAP_S/T/R CLAMP_TO_EDGE(1), ANISO 1X(0),
 *           CUBEMAPSEAMLESSFILTOFF 1
 *   dword1  LOD_BIAS 0, MAX_LOD 0.125, MIN_LOD 0.125
 *
 * NEAREST on both filters and CLAMP_TO_EDGE on all three axes is the least
 * machinery that can return a texel: no bilinear blend, no mip selection,
 * no wrap arithmetic. MIN_LOD/MAX_LOD are 0.125 rather than 0 for the reason
 * fd3_sampler_state_create gives -- the hardware needs a slightly positive
 * LOD clamp to decide between min and mag filtering of level 0, and a zero
 * clamp is a decision it cannot make. 0.125 in ufixed radix 6 is 8.
 *
 * CUBEMAPSEAMLESSFILTOFF is fd3's default (it is set when the state is NOT
 * seamless) and is carried because it is fd3's value, not because a 2D
 * texture reads it.
 */
#define A306_TEXSAMP0           ((1U << 24) | (1U << 6) | (1U << 9) | \
                                 (1U << 12))
#define A306_TEXSAMP1           (((8U & 0x3ffU) << 22) | ((8U & 0x3ffU) << 12))

/*
 * The texture descriptor, four dwords (A3XX_TEX_CONST, a3xx.xml).
 *
 *   dword0  TILE_MODE LINEAR(0), SRGB 0, SWIZ X/Y/Z/W = 0/1/2/3,
 *           MIPLVLS 0 (one level), MSAATEX 1X, FMT TFMT_8_8_8_8_UNORM
 *           = 0x33, NOCONVERT 0, TYPE 2D(1)
 *   dword1  PITCHALIGN 2, WIDTH 16, HEIGHT 16
 *   dword2  INDX 0, PITCH 64 (bytes), SWAP WZYX(0)
 *   dword3  0 -- not an array, not 3D, not a buffer
 *
 * SWIZ 0/1/2/3 is identity and SWAP WZYX is 0, and both are what
 * fd3_tex_swiz/fd3_pipe2tex produce for R8G8B8A8_UNORM: the format's own
 * channel order IS the sample's channel order, so nothing is permuted and a
 * wrong colour cannot be blamed on a swap on this boot.
 *
 * PITCHALIGN is `log2(pitchalign / 16)` per the field's own doc, so a
 * 64-byte row is log2(4) = 2. INDX is the entry in the mip table, and the
 * table starts at BASETABLEPTR, so texture 0 is INDX 0.
 */
#define A306_TEXCONST0          ((1U << 30) | (0x33U << 22) | \
                                 (0U << 4) | (1U << 7) | (2U << 10) | \
                                 (3U << 13))
#define A306_TEXCONST1          ((2U << 28) | (A306_TEX_W << 14) | \
                                 A306_TEX_H)
#define A306_TEXCONST2          ((A306_TEX_PITCH & 0x3ffffU) << 12)
#define A306_TEXCONST3          0U

/*
 * b575 -- THE DESCRIPTOR PROBE: SWIZ_X = A3XX_TEX_ZERO.
 *
 * SWIZ_X is TEX_CONST_0 bits 4-6 (a3xx.xml:1713) and A306_TEXCONST0 leaves it
 * 0, which is identity. A3XX_TEX_ZERO is value 4, so OR-ing 4<<4 into the
 * dword sets that one field and nothing else -- SWIZ_Y starts at bit 7 and the
 * next set field in A306_TEXCONST0 is bit 7.
 *
 * WHY THIS FIELD AND NOT ANOTHER. b573 moved TEX_CONST_2.INDX between the two
 * draws and the second draw still read the first draw's slot; b574 re-armed
 * the program bind and nothing moved. Both are consistent with "the second
 * draw's descriptor never arrives" and with "it arrives and INDX is not the
 * selector". SWIZ is a descriptor field that changes the sampled COLOUR
 * without touching the mip table, the BASETABLEPTR or the page, so it asks
 * the first question on its own: does a descriptor written for draw 2 reach
 * the fetch that draw 2 performs?
 */
#define A306_TEX_SWIZ_X_ZERO    (4U << 4)

/*
 * TPL1_TP_FS_TEX_OFFSET (0x2342): SAMPLEROFFSET 16, MEMOBJOFFSET 16,
 * BASETABLEPTR 14 * 16 = 224. The 16 is fd3's FRAG_TEX_OFF, and the 14 is
 * A3XX_MAX_MIP_LEVELS -- the size of one texture's slice of each table, which
 * is what makes the sampler table, the descriptor table and the mip table
 * agree on where texture 0 lives.
 */
#define A306_TEX_OFF            16U
#define A306_MAX_MIP_LEVELS     14U
/*
 * b573 -- ONE TABLE SLOT PER PAGE, AND THE REFERENCE'S OWN SELECTOR.
 *
 * b571 moved the mip load's DESTINATION to 238 and b572 to 240. Both were
 * refused: the page-B draws returned one junk dword over every pixel
 * (0xaa1303e0 and 0xdeadbeef), while 224 kept returning page B to a draw that
 * had loaded page A there. The register moved the read -- the junk value
 * changed with the base -- and the load never landed anywhere but 224.
 *
 * fd3 does not move the base at all. It keeps BASETABLEPTR at
 * BASETABLE_SZ * FRAG_TEX_OFF and puts EVERY texture's table in ONE packet at
 * that address (NUM_UNIT = BASETABLE_SZ * num_textures), then selects with
 * TEX_CONST_2.INDX = BASETABLE_SZ * i. So:
 *
 *   slot 0  (dwords 224..237)  page A's table
 *   slot 14 (dwords 238..251)  page B's table
 *   the load                  28 units from const+280, on every draw
 *   the register              BASETABLEPTR 224, on every draw
 *   the selector              INDX 0 or 14, in the DESCRIPTOR
 *
 * The content is now INVARIANT -- both tables ride every load -- so a load
 * that is accepted once and dropped afterwards is harmless: the store holds
 * the same 28 dwords either way. The only thing that changes between the two
 * draws is a field of the descriptor, which is a different block at a
 * different destination (16).
 */
#define A306_TEX_MIP_DST        (A306_MAX_MIP_LEVELS * A306_TEX_OFF)
#define A306_TEX_MIP_UNITS      (2U * A306_MAX_MIP_LEVELS)
#define A306_TEX_MIP_INDX(b)    (A306_MAX_MIP_LEVELS * ((b) ? 1U : 0U))
#define A306_TPL1_FS_TEX_OFFSET \
    (A306_TEX_OFF | (A306_TEX_OFF << 8) | (A306_TEX_MIP_DST << 16))

/*
 * Where the descriptors sit in the constant page, in BYTES. The FS block is
 * 0..63, the VS block 64..127 and the erase block 128..191, and the FS's own
 * constant loads never reach past 255 (NUM_UNIT 8 = 128 bytes from either
 * offset). 256 is the first byte nothing else names.
 */
#define A306_TEX_PAGE_SAMP      256U
#define A306_TEX_PAGE_CONST     264U
#define A306_TEX_PAGE_MIP       280U
/*
 * b569 -- THE SECOND MIP TABLE, at a second address.
 *
 * b568 measured the table correctly holding page A after the second draw
 * (`mip0 0x91b78000` in all 60 arms) and the second draw still producing page
 * B's colour. The CPU did its part; the load did not reach the SP.
 *
 * The load is a CP_LOAD_STATE with SS_INDIRECT: the packet names a SOURCE
 * ADDRESS and a destination in the SP's state store. b568 sent the same
 * address, the same offset and the same count for both draws of an arm, so
 * the only thing that differed was the CONTENT behind that address -- and the
 * content is what did not arrive. That is the same law as b435/b557 one level
 * up: a rewrite at an address the part has already read is a null. There the
 * part was the SP reading a program; here it is the CP reading a state block.
 *
 * So the table gets TWO addresses and the load picks one by the same flag that
 * picks the page. Both tables hold the SELECTED page, so the content is never
 * stale; what changes between the two draws is the packet, which is the point.
 */
#define A306_TEX_PAGE_MIP_B     336U    /* 280 + 14 dwords, rounded up */

static void *gOP2VbVirt;
static uint32_t gOP2C3VbPhys;

/*
 * b472 -- the texture, in a page the TP can read.
 *
 * The same reason the vertex and constant pages exist: the image is kernel
 * data and its physical address is not something this driver can name, while
 * the mip table takes an address. One page holds a 16x16 RGBA8 image with
 * 3,072 bytes to spare, and the page is re-filled on every call so the
 * contents stay a boot-time input rather than something that survives a
 * previous boot.
 *
 * gOP2C3TexPhys is also the gate: when it is 0 the page could not be
 * allocated, and the drawing stream refuses to name a descriptor whose mip
 * table would point at address 0 -- which is a fault this boot did not ask
 * about. The FS still runs and stores whatever the TP returns for nothing.
 */

/*
 * b431 -- A PROGRESS BAR, BUILT AT RUNTIME.
 *
 * b428 and b429 used a static array of two or three vertices. That was the
 * right instrument for "does a vertex come out of memory" and "is the
 * primitive a triangle", but it cannot draw anything with a layout: every
 * vertex would have to be written out by hand, and the interesting content --
 * a bar with N slots of which K are done -- is a loop, not a literal.
 *
 * So the page is filled by code now. Each slot is two triangles (a quad); a
 * DONE slot is solid, a REMAINING slot is a 2 px ring so that the empty part
 * of the bar is drawn rather than implied. That is the difference between a
 * progress bar and a row of squares: the unlit slots have to be visible.
 *
 * COORDINATES ARE INTEGERS, deliberately. b430 measured the fill rule as
 * "the pixel centre must be strictly inside the edge", which for a vertex at
 * x.5 excludes the pixel whose centre sits on it. At integer coordinates a
 * quad from x0 to x1 covers exactly x0..x1-1, so the areas below are exact
 * instead of off by one per edge:
 *
 *   slot      30 x 44 px        gap 6       x from 27, y 600..644
 *   11 solid   11 x 1,320 = 14,520
 *   1 ring     1,320 - 26x40 = 280
 *   total                     14,800
 *
 * 12 slots for 12 stages of this port, 11 of them measured. The twelfth --
 * a quad that is not axis-aligned -- is what the hollow slot stands for, and
 * the bar is the first thing this panel has drawn that says something.
 */
/*
 * b432 -- A DIAMOND. SIX VERTICES, TWO TRIANGLES, NO AXIS ALIGNED.
 *
 * Every shape this panel has drawn is a union of axis-aligned rectangles: a
 * point sprite is one, a triangle list of right triangles makes one, and the
 * b431 bar is twelve of them. A diamond is the first shape whose EDGES ARE
 * DIAGONAL, and that is the property the probes are built to catch -- a
 * diamond fills half its bounding box, and the empty half is the four corners.
 *
 *   centre (240, 660), R 140
 *   v0 (240,520)  v1 (380,660)  v2 (240,800)   triangle 0
 *   v3 (240,520)  v4 (100,660)  v5 (240,800)   triangle 1
 *
 * Placed at y 520..800, BELOW LK's splash (r360-479), so the panel total is
 * the diamond plus the splash with no overlap to reason about. Placing it on
 * the centre line would have been prettier and would have put the splash
 * inside the diamond's bounding box, where an unknown number of its 4,120
 * dwords land inside the diamond itself and the count stops being exact.
 *
 * THE PREDICTION IS COMPUTED, NOT IDEALISED. Under b430's fill rule -- the
 * pixel centre strictly inside the edge -- the diamond |x-240|+|y-660| < 140
 * covers:
 *
 *   area      38,920 px       (2R^2 would be 39,200: the edge costs 280)
 *   box       r521-798 c101-378   278 x 278, not 281 -- the four tips are
 *             single points on the boundary and the strict rule drops them
 *   fraction  50.4% of the box, which is the signature: a rectangle is 100%
 *
 * That 278 is the whole reason this file computes its boxes in python before
 * the boot instead of trusting the vertex span.
 */
#define A306_D4_DIA_CX         240U
#define A306_D4_DIA_CY         660U
#define A306_D4_DIA_R          140U
/* six vertices, two triangles -- no worst case, the count is the count. */
#define A306_D4_DIA_VERTS        6U

static uint32_t gOP2C3Verts;

static uint32_t
op2_c3_fbits(float v)
{
	union { float f; uint32_t u; } c;

	c.f = v;
	return c.u;
}

/*
 * One triangle, three vertices, float32x2, appended at `n`. A quad would be
 * two of these; the diamond needs them separately because its two triangles
 * are not a rectangle.
 */
static uint32_t
op2_c3_vb_tri(uint32_t *vb, uint32_t n,
    float x0, float y0, float x1, float y1, float x2, float y2)
{
	const float v[3][2] = { { x0, y0 }, { x1, y1 }, { x2, y2 } };
	uint32_t i;

	for (i = 0U; i < 3U; i++) {
		vb[(n + i) * 2U] = op2_c3_fbits(v[i][0]);
		vb[(n + i) * 2U + 1U] = op2_c3_fbits(v[i][1]);
	}
	return n + 3U;
}

static uint32_t
op2_c3_vb_diamond(uint32_t *vb)
{
	const uint32_t cx = A306_D4_DIA_CX;
	const uint32_t cy = A306_D4_DIA_CY;
	const uint32_t r = A306_D4_DIA_R;
	uint32_t n = 0U;

	/* top, right, bottom, then top, bottom, left */
	n = op2_c3_vb_tri(vb, n, cx, cy - r, cx + r, cy, cx, cy + r);
	n = op2_c3_vb_tri(vb, n, cx, cy - r, cx, cy + r, cx - r, cy);
	return n;
}

/*
 * b511 -- A QUAD THAT COVERS THE TARGET, at the target's origin.
 *
 * Every other layout in this file is in PANEL pixels: the bar sits at
 * (27,600) and the diamond at (280,280), because until b510 the draw's
 * target was the panel. b510 pointed it at surface 2 -- 1242x2208 at
 * pitch 5120 -- while the geometry stayed at the 64x64 default, so the
 * bar at row 600 was outside a 64-row scissor and every fragment was
 * clipped. The reading was `fences 4/4 changed 0/4096`: the draw retired
 * and wrote nothing, which is the CORRECT result for that stream and not
 * a new fault. (The control draw was clipped the same way, so it too
 * retired with the page untouched.)
 *
 * This layout covers the target's own first 64x64 pixels, so the window
 * the measurement already uses -- box*box dwords from the target's base
 * -- is exactly the region the draw writes. Nothing else changes: same
 * stream, same fragment program, same 0xffffffff, same fences.
 *
 * 64 is written as a literal because A306_DRAW_BOX_MAX is defined far
 * below this point, next to the F4b code that owns it. The static
 * assertion below is what keeps the two in step.
 */
/*
 * b589 -- the M3 band, in device pixels, zero when no band is wanted.
 *
 * Set by op2_gpu8916_draw_into() for the length of its one draw and cleared
 * after it, so the sweep's 64x64 quad and every F5 measurement built on it are
 * untouched. Read by op2_c3_vb_quad() and by drawSurface()'s geometry.
 */
static uint32_t gOP2M3BandW, gOP2M3BandH;

/*
 * b599 -- THE FRAGMENT TAG FOR ONE DRAW, AND THE REASON IT IS A GLOBAL.
 *
 * b598 named the band's colour: `c0.z` is the ONLY thing that reaches a colour
 * channel (`c0.z -> r0.z -> RED`), and what is in it at draw time is
 * `op2_b582_arm_const(gOP2ArmN)` -- the last arm's number. So the band renders
 * arm 120's tag and no texture page can move it.
 *
 * The obvious way to write a different `c0.z` for one draw is to write it
 * before calling drawSurface(). That does not work, and the reason is worth
 * recording because it is the shape of three earlier mistakes: drawPrepare()
 * writes `c0.z` itself, on EVERY draw, from `gOP2ArmN` (:6341). A write placed
 * in front of drawSurface() is overwritten a few hundred lines later by the
 * code that owns the field -- the b560 shape ("a global that outlives its
 * draw") inverted: not a value that survives too long, but one that never
 * survives at all.
 *
 * So the override is a global with one writer (op2_gpu8916_draw_band, inside
 * the draw lock) and one reader (drawPrepare), nonzero for exactly one draw
 * and cleared on both of that function's exit paths. `gOP2M3BandW/H` above is
 * the same pattern for the geometry, and it is the same reason: the band is
 * one draw, and everything it changes must be un-changed when it returns.
 *
 * 0 means "no override" and the arm machinery keeps the field, which is why
 * the band's own draw (tag 0) is bit-identical to b596's.
 */
static uint32_t gOP2BandTag;

/*
 * b601 -- THE ALPHA CHANNEL FOR ONE DRAW, AND WHY IT IS A DIFFERENT FILE.
 *
 * kIr3FsProbe computes r0 = (1.0, 1.0, c0.z, c1.x) -- four instructions, two
 * immediates and two constants -- and the measured mapping is r0.z -> R and
 * r0.w -> A. So the colour and the alpha do NOT come from the same place:
 * `c0.z` is the red byte (b542, b598) and `c1.x` is the alpha byte, one dword
 * file over. The constant block is sixteen dwords, c0 = [0..3] and c1 = [4..7],
 * so `c1.x` is index 4.
 *
 * That is the whole lever. b599's override writes c[2] (c0.z); this one writes
 * c[4] (c1.x), and it is a separate global for the same reason: drawPrepare()
 * re-copies the block from kFsConst on every call and then writes c0.z from
 * gOP2ArmN, so anything written from outside is overwritten by the code that
 * owns the block. An override has to be a value drawPrepare() reads.
 *
 * ZERO MEANS NO OVERRIDE, and that is load-bearing: kFsConst's own c1.x is 1.0,
 * so layer A of the same boot keeps its alpha and stays the control.
 */
static uint32_t gOP2BandAlpha;

/*
 * b602 -- A DELIBERATE SCISSOR FOR ONE DRAW. M4's fourth element.
 *
 * This is the same global that cost five boots: b590's band was clipped to 32
 * px because `gOP2C3ScissorW` leaked out of the F5 pair block, and b593 found
 * it by printing the band's own submission (`scr 0x00ff001f` beside `w 1242`).
 * b594 stopped the leak by gating that block on `gOP2FsArm`. The register is
 * `GRAS_SC_SCREEN_SCISSOR_TL/BR` (0x2074/0x2075) and it is read on EVERY draw
 * from `gOP2C3ScissorW ? gOP2C3ScissorW : gOP2C3Geom->w` (:10449), with the
 * bottom-right corner computed as `(X + sw - 1) | ((sh - 1) << 16)`.
 *
 * So a clip is not a new mechanism: it is the old one, set on purpose. What
 * makes it a MEASUREMENT rather than a repeat of the bug is the sentinel.
 * b598 re-fills the sentinel over layer B's rectangle before B draws, so the
 * columns a scissor excludes are not "the colour B might have produced" --
 * they are 0xffab12cd, which the probe counts in `untouched`. A clipped draw
 * therefore has three numbers instead of two:
 *
 *   ours      layer A, untouched by any scissor   -> w * (h - half)
 *   other     layer B, inside the scissor         -> clipW * half
 *   untouched layer B, outside the scissor        -> (w - clipW) * half
 *
 * and they must sum to the extent b596 measured. A scissor that does not take
 * puts everything in `other` and `untouched` stays 0, which is b600's result
 * exactly -- so the two outcomes are one number apart and neither is a guess.
 *
 * Zero means no clip, which is why layer A of the same frame is the control.
 */
static uint32_t gOP2BandClipW;

/*
 * b603 -- THE VARYING, FOR ONE DRAW. M6.1's single variable.
 *
 * Same pattern as the three globals above, and for the same reason: this
 * changes what the fragment stage READS, so it has to be a value the code
 * that owns the field reads, not a poke. It is read in exactly two places,
 * both in drawPrepare():
 *
 *   :7236  selects kIr3FsVarTex into the FS page instead of the named
 *          program, so the fragment stage reads the varying instead of the
 *          constant.
 *   :6532  writes c0.x = 1/w and c0.y = 1/h, which are the SCALE the new
 *          program multiplies the varying by. They are written here rather
 *          than from outside because drawPrepare() re-copies the whole
 *          constant block from kFsConst on every call -- the b560 shape,
 *          inverted.
 *
 * AND THE FIVE STATE DORDS go into the stream only when this is nonzero
 * (`:11100`), so every other draw -- the whole 120-arm sweep, the canned
 * box, layer A of the same frame -- emits the byte stream it emitted in
 * b602. That is what makes layer A the control in the same boot.
 *
 * Zero means "no override" and the arm machinery keeps everything, which is
 * why the band's ordinary draw is still bit-identical to b596's.
 */
static uint32_t gOP2BandVar;
/*
 * b618 -- THE BAND'S OWN TEXTURE-STATE FLAG.
 *
 * The band's sampler state is emitted under `gOP2FsTex`, which is the
 * SWEEP's flag, with b603's `|| gOP2BandVar` term disabled for the b604
 * bisect and never restored -- because every build since wedged before
 * it could matter. b618 needs it: the band's fragment program now ends
 * in `sam` and layer B declares nothing, so `gOP2BandVar` is 0 and the
 * band would fetch from an unbound texture, which the b603 comment warns
 * is "a fault or a garbage texel" and either would be misread as "the
 * coordinate did not arrive".
 *
 * It is set and cleared in the band entry point, not in drawSurface(), so
 * it cannot leak the way b590's scissor did.
 */
static uint32_t gOP2BandTex;

static uint32_t
op2_c3_vb_quad(uint32_t *vb)
{
	/*
	 * b589 -- THE BAND, WHEN THE M3 DRAW ASKS FOR ONE.
	 *
	 * b588 closed the memory half of M3 with a 64x64 box and then measured
	 * why the panel never showed it: the compositor copies the CLIENT
	 * surface (1242x2208) over the panel buffer on every present, and 4,096
	 * px of 2,743,296 is 0.15% -- under one panel pixel after the 1242->480
	 * downsampler. The box was never visible and never could be.
	 *
	 * So the M3 draw gets its own geometry and nothing else changes: the
	 * sweep keeps its 64x64 quad (every F5 regression still means what it
	 * meant), and a draw with `gOP2FsArm` clear and a band requested gets
	 * `gOP2M3BandW x gOP2M3BandH` instead. The MEASUREMENT window stays
	 * 64x64 -- so `outside` becomes 1 on this boot BY CONSTRUCTION, and
	 * that is the proof the band wrote beyond the box rather than a fault.
	 */
	if (gOP2FsArm == 0U && gOP2M3BandW != 0U && gOP2M3BandH != 0U) {
		const float w = (float)gOP2M3BandW, h = (float)gOP2M3BandH;
		uint32_t n = 0U;

		n = op2_c3_vb_tri(vb, n, 0.0f, 0.0f, w, 0.0f, 0.0f, h);
		n = op2_c3_vb_tri(vb, n, w, 0.0f, w, h, 0.0f, h);
		return n;
	}

	{
	const float w = 64.0f, h = 64.0f;
	uint32_t n = 0U;

	/* (0,0) TL, TR, BL -- then TR, BR, BL */
	n = op2_c3_vb_tri(vb, n, 0.0f, 0.0f, w, 0.0f, 0.0f, h);
	n = op2_c3_vb_tri(vb, n, w, 0.0f, w, h, 0.0f, h);
	return n;
	}
}

/*
 * Which layout drawPrepare() fills. Zero is the old behaviour, so every
 * existing caller is unchanged; drawSurface() sets it for the length of
 * its two submissions and clears it afterwards.
 */
static uint32_t gOP2DrawQuad;

/*
 * b433 -- THE SCOREBOARD, ALL TWELVE.
 *
 * b431's bar was eleven solid slots and a ring, because the twelfth stage --
 * a shape with a diagonal edge -- had not been drawn. b432 drew it: a diamond
 * of exactly 39,200 px, exactly half its 280x280 box, with the corner probe
 * reading 0. So the twelfth slot is no longer a claim, and the bar can say so.
 *
 * ONE CONSTANT CHANGES FROM b431: A306_D4_BAR_DONE, 11 -> 12. The geometry,
 * the pitch, the height and the position are identical, which is what makes
 * the count difference attributable: 12 x 1,320 = 15,840 against b431's
 * 14,800, a difference of 1,040 = 1,320 - 280, the ring replaced by a block.
 *
 * The two probes are the same two rectangles as b431, and now both must read
 * full. b431 measured 400/0; this boot measures 400/400 or it does not.
 */
#define A306_D4_BAR_SLOTS       12U
#define A306_D4_BAR_DONE        12U
#define A306_D4_BAR_W           30U
#define A306_D4_BAR_H           44U
#define A306_D4_BAR_GAP          6U
#define A306_D4_BAR_X           27U
#define A306_D4_BAR_Y          600U
#define A306_D4_BAR_EDGE         2U

/*
 * b434 -- where the SECOND submission's bar goes, and whether it happens.
 *
 * 680 is chosen so the two bars cannot be confused: bar 1 covers rows
 * 600..643, bar 2 covers 680..723, and the 36-row gap is wider than any
 * rounding a viewport or a fill rule could produce. The panel is 854 rows, so
 * 723 leaves 130 rows below it untouched -- if anything appears at row 724
 * the second draw is not drawing what this file built.
 */
#define A306_D4_BAR2_Y          680U
#define A306_D4_RUN2            1

/*
 * b435 -- THE FRAME LOOP.
 *
 * b434 proved the ring can be reused: two submissions in one boot. This asks
 * the next question, which is not "two" but "many, over time": twelve more
 * submissions, one every 400 ms, each drawing one block, each measured on its
 * own.
 *
 * The position is the bottom of the panel because that is the only band the
 * console cannot reach in this boot. The text block starts at row 360 and
 * grows down with every IOLog; two bars already occupy 600-643 and 680-723.
 * 740-783 is clear, and the loop logs twice, so the console gains ~2 lines and
 * stays around row 495.
 *
 * 400 ms is chosen so the result is watchable: twelve blocks appearing one at
 * a time over 4.8 seconds is the first thing this driver will have done that
 * can be seen happening rather than seen after.
 *
 * Ring budget, checked rather than assumed: 138 dwords per stream, 2 already
 * submitted (WPTR 374), 12 more = 2,030 of the 4,096 the CP can address. No
 * wrap, so op2_gpu_ring_append never refuses and a stop would mean something
 * else went wrong.
 */
/*
 * b437 turns the loop off and asks the erase question on its own. The loop is
 * one define away and its result (b436) is recorded; running it again here
 * would add 4.8 s and twelve submissions to a boot whose subject is three.
 */
#define A306_D4_FRAMES           0U
#define A306_D4_ERASE            0
/*
 * b439 -- THE ANIMATION. Ten frames; each frame erases the block the previous
 * one drew and draws the next one one slot to the right.
 *
 * Every piece of this exists and is measured separately: a fresh vertex
 * address per submission (b436), an erase colour at page offset 128 (b438),
 * the ring reused nineteen times (b434/b435). What has never happened is the
 * sequence -- erase, then draw, then do it again -- and the sequence is the
 * only thing that makes a moving picture rather than a row of blocks.
 *
 * Ten frames, not twelve: nineteen submissions of 138 dwords is 2,622 on top
 * of the controls' 374, and the CP can only address 4,096. Twelve would still
 * fit, but the margin would be 100 dwords and a single extra packet would
 * turn "motion" into "no room in the ring" -- a failure that would read as
 * the animation being broken.
 */
#define A306_D4_PRIM             1
#define A306_D4_NOHALT           1
#define A306_D4_WITNESS          0
#define A306_D4_FILL             1
#define A306_D4_ANIM_FRAMES      10U
#define A306_D4_FRAME_Y         740U
/*
 * b441 -- THE DELAY GOES TO ZERO, and the loop measures itself.
 *
 * b439 and b440 both ran their frames 400 ms apart, which means the frame rate
 * of this driver has never been measured -- it has been *set*, by this
 * constant. Every number the two boots produced is independent of it, so the
 * only thing 400 ms ever did was hide the answer.
 *
 * The GPU's share of a frame is about 100 us: two draws of 1,320 fragments
 * against a <26 M/s scanned budget, which is ~2,640 fragments per frame. So if
 * the measured per-submission cost is anywhere near 400 ms the ring and the
 * rasteriser are both irrelevant and the cost is in the driver's own
 * handshake -- two IODelay(100) per submission, a halt/unhalt, and a fence
 * poll.
 *
 * PREDICTION
 *
 *   every submission still 4/4 and still exactly 1,320 fragments -- removing
 *   a delay cannot change what was drawn
 *   the wrap still happens at wptr 2,996 and 1,104, rptr 0 both times
 *   avg per submission 200 us to 2 ms
 *   lap 2 (pad 2,992) no slower than lap 1 (pad 1,100): the pad is walked by
 *   the CP at CP speed, not rasterised
 *
 *   RATE    avg <= 2,000 us and everything else unchanged. The frame rate is
 *           the driver's handshake, not the GPU, and the next lever is the two
 *           100 us delays and the halt/unhalt around every submission.
 *   SLOW    avg > 2,000 us. Something in the poll is quantised to milliseconds
 *           and the fence wait, not the delay, is the ceiling.
 *   STALLED anything that was exact at 400 ms and is not exact at 0 -- which
 *           would mean the gaps were doing work the code does not name.
 */
#define A306_D4_FRAME_MS          0U
/*
 * b436 -- one 64-byte line per frame, and why it is an address and not a flush.
 *
 * b435 rebuilt the vertex page in place every 400 ms and got twelve draws of
 * the SAME block: twelve times 1,320 fragments, one visible block at frame 0's
 * position, probe 400 at frame 0 and 0 at frame 11. The twelve streams were
 * byte-identical -- same BUF_BASE, same count, same state -- so the only thing
 * that changed was the contents of the page, and the GPU drew what it had
 * already fetched.
 *
 * The vertex fetch is cached. So this boot stops asking the same address to
 * mean something new: frame k gets its own 64-byte line, `base + k * 64`, and
 * each line is fetched exactly once in the whole boot. A 48-byte block fits in
 * 64, and twelve of them fit in 768 bytes of the same page.
 *
 * If all twelve blocks appear, the cache is per-address and the fix is an
 * address per frame. If frame 0 appears alone again, the cache is not
 * per-address and the fix is a CP cache invalidate -- which this driver has
 * never emitted and would be its own boot.
 */
#define A306_D4_FRAME_STRIDE     64U
#define A306_D4_FRAME_FENCE_DW 108U
#define A306_D4_FRAME_FENCE_V  (A306_D4_BASE + 600U)
/*
 * b467 -- THE ARENA. Sustained motion does not fit in a page.
 *
 * The compositor has been a four-frame script: three blocks, erase the old
 * rectangle and draw the new one, twenty-four quads at stride 64 from 1,280,
 * ending at 2,880 and clearing the fill block's quad at 3,000 inside one
 * 4 KiB page. Four frames is a demonstration, not a loop.
 *
 * Making it a loop is not a matter of raising a frame count. The fetch is
 * cached per ADDRESS (b453: same address plus new contents draws the old
 * vertices), so every quad needs its own line, and 48 frames x 3 blocks x 2
 * submissions is 288 quads -- 18,432 bytes at stride 64. One page holds 64.
 *
 * So the page becomes an arena of eight, and the compositor moves to a base
 * above everything the older blocks use:
 *
 *     0 .. 1,216      the b439 animation's nineteen slots
 *     1,280 .. 2,880  the four-frame compositor (retired by this boot)
 *     3,000 .. 3,048  the fill block's quad
 *     4,096 ..        the sustained compositor, 288 quads, ends at 22,528
 *
 * and 32,768 total, which leaves 10 KB spare.
 *
 * THE FLUSH HAD TO CHANGE WITH IT. Every writer cleaned the whole 4 KiB page
 * for a 48-byte quad, and at a base of 4,096 that flush would have covered
 * none of the compositor's quads at all -- a stale line fetched with no
 * evidence anywhere in the log. Narrowing it to the quad's own cache line is
 * both the fix and, at one line instead of sixty-four, cheaper than what it
 * replaces. Same shape as the ring flush, one boot later.
 */
#define A306_D4_VB_PAGES            8U
#define A306_D4_VB_ALLOC            (A306_D4_VB_PAGES * PAGE_SIZE)
#define A306_D4_VB_SUSTAIN_BASE     4096U
#define A306_D4_SUSTAIN_FRAMES      48U

/*
 * b468 -- THE INSTRUMENT COMES OFF THE HOT PATH.
 *
 * b467 measured a frame at 2,548 us and the GPU work in it at 1,704 us, and
 * accounted for the difference as six panel counts at 137 us each. That was a
 * SUBTRACTION between two different blocks of the log, and this project has
 * been wrong about a subtraction four times (b452, b459, b465, b466). So b468
 * does not assume it: it counts on one frame in A306_D4_SUSTAIN_SAMPLE, times
 * the counted and the uncounted frames separately, and reports the cost of one
 * count as a MEASURED difference inside a single loop.
 *
 * Eight is chosen so the run still samples seven frames (0, 8, ..., 40, plus
 * the last at 47), which is 21 rectangle pairs for the trail assertion -- far
 * more than the four-frame script ever had -- while 41 of 48 frames run at the
 * loop's own speed.
 */
#define A306_D4_SUSTAIN_SAMPLE      8U

/*
 * b440 -- THE WRAP. The ceiling b439 ran into without touching it.
 *
 * b439 made a moving picture out of nineteen submissions and finished with
 * WPTR at 2,996. The CP could only address A306_RB_CP_DWORDS = 4,096 then
 * (16,384 since b461), so
 * op2_gpu_ring_append refuses the twenty-ninth and logs "ring full". Motion
 * is therefore capped at 29 submissions -- about fourteen frames -- and no
 * amount of drawing work changes that. The ring has to wrap.
 *
 * The driver has never wrapped, and three boots died trying (b316 "RPTR=128,
 * zero fences", b317 "wptr=51, zero fences", b318 "start=112, fences 0/3").
 * Those were not wraps. They were WPTR written BELOW RPTR with the gap
 * between them still holding old streams, so the CP computed a delta of
 * nearly the whole ring and walked stale packets on the way round. The
 * recorded rule -- "WPTR never goes backwards" -- is the right rule for a
 * driver that leaves gaps. It is the wrong rule for a circular buffer.
 *
 * The CP's work is (WPTR - RPTR) mod 4,096. That arithmetic is correct if and
 * only if every dword between RPTR and WPTR was written, in order, with
 * something safe. So the wrap is not "write zero and hope": it is PAD the
 * remaining dwords to the end of the ring with a one-dword no-op, THEN write
 * WPTR = 0. The pad is what makes the modular delta equal the real work.
 *
 * A zero dword is a type-0 packet with count 0 -- the no-op this ring's own
 * tail has been full of since b316, which is why those boots' zero-filled
 * tails never executed anything.
 *
 * PREDICTION
 *
 *   wptr before wrap  2,996        (b439's last write)
 *   pad               1,100 dwords of zero, ring[2996..4095]
 *   RPTR after drain  0            it must wrap, not stop at 4,096
 *   submissions       12 (6 frames, erase + draw)
 *   every one         4/4 fences, +1,320 fragments
 *   final wptr        1,656        (12 x 138, measured from 0)
 *   panel             ONE block at slot 3, the walk going backwards
 *                     from slot 9 to slot 3
 *
 *   WRAPPED     12/12 4/4, every increment 1,320, RPTR reads < 64, wptr 1,656.
 *               The ring is circular and motion is unbounded.
 *   NO WRAP     "ring full" or "ring inconsistent" from the append, or RPTR
 *               still reading >= 2,996. RPTR is monotonic on this hardware
 *               and the re-arm needs CP_RB_RPTR written as well.
 *   STALE       fences 4/4 but fragments wrong or pixels outside the box. The
 *               pad was not clean and the CP executed something on the way
 *               round -- the b316 failure, now with a probe that can see it.
 */
#define A306_D4_WRAP             1
#define A306_D4_WRAP_FRAMES      6U

/*
 * b450 -- the wedge instruments. Both are failure-path only: on a clean boot
 * they cost a branch and nothing else, so a clean boot is still a clean
 * measurement of everything else and also counts toward b449's clean streak.
 *
 *   A306_D4_WALK 1  on a fence timeout, walk the stream the CP was reading
 *                   and print every packet boundary with the offset the CP
 *                   stopped at. Answers "boundary or mid-payload".
 *   A306_D4_REVIVE 1 on the same timeout, try CP_ME_CNTL=0 and then
 *                   halt/unhalt, and print whether either brings the fences
 *                   back. Answers "is a wedge fatal or recoverable".
 *
 * The register line (rb_cntl / wptr_delay / rb_base) is NOT gated: three
 * reads at the head of the panel block, once a boot, and it tests the race
 * theory b449's header named and then never checked.
 */
#define A306_D4_WALK             1

/*
 * b453 -- the compositor. Off is a control: with it clear the boot is b452
 * plus a relabel, which is what makes "the frame is composed" attributable to
 * the block and not to the boot.
 */
#define A306_D4_COMPOSE          1

/*
 * b457 -- pad the ring with one type-3 CP_NOP instead of N executable zero
 * dwords. Clear is the b456 behaviour and a control: same boot, same block,
 * one pad.
 *
 * KEPT AT 0. b457 set this to 1 and the CP wedged on the first submission
 * after the first padded wrap, reproducibly: RPTR stopped 80 dwords into a
 * 138-dword stream, INSIDE a packet, `me=0x20000000`, and neither revive
 * stage cleared it. b456 had run the same block at the same WPTRs with 1100
 * and 2992 ZERO dwords and printed `rptr 0` after both, so the variable is
 * the pad's content and not its length. The value stays here because it is
 * the record of what was tried, and because a future boot may want to
 * re-test the type-3 form against a different pad size.
 */
#define A306_D4_NOP_PAD          0

/*
 * b458 -- pad with a type-2 skip plus a header-only type-3 NOP in the last
 * dword. This is the packet the daily log's b456 plan actually named; b457
 * tested the type-3 form of the same idea instead, and b457's result does not
 * predict this one.
 *
 * KEPT AT 0. b458 set it to 1 and the CP wedged at the same dword b457 died
 * at -- rptr 80 of 138, INSIDE a packet, me=0x20000000 -- while b456 had run
 * the same block at the same WPTRs with zero pads and stayed clean. So the
 * variable is not which skip encoding: it is executed vs skipped. Both forms
 * are closed, and both were closed by measurement.
 *
 * The value stays for the same reason A306_D4_NOP_PAD does: it is the record,
 * and the two headers it wrote (8000044b, 800002bf) are the arithmetic a
 * future boot would want to reuse if the desync is ever understood.
 */
#define A306_D4_TYPE2_PAD        0

/*
 * One quad as two triangles. Only the bar uses it now -- the diamond is two
 * triangles that are not a rectangle -- but it is the shape any future layout
 * will want, so it stays beside the bar that needs it.
 */
static uint32_t
op2_c3_vb_quad(uint32_t *vb, uint32_t n, float x0, float y0, float x1, float y1)
{
	n = op2_c3_vb_tri(vb, n, x0, y0, x1, y0, x0, y1);
	return op2_c3_vb_tri(vb, n, x1, y0, x1, y1, x0, y1);
}

/*
 * b434 -- `y` is an argument now, not A306_D4_BAR_Y.
 *
 * The second submission has to draw something the first one did not, or its
 * delta is zero and the measurement cannot say whether the ring was reused or
 * the draw was silently dropped. Moving the same twelve-block bar down the
 * panel is the smallest change that makes the second draw's pixels its own:
 * every vertex is the same vertex, every count is the same count, and the only
 * thing the hardware sees differently is where they land.
 */
static uint32_t
op2_c3_vb_bar(uint32_t *vb, uint32_t y)
{
	uint32_t n = 0U, s;

	for (s = 0U; s < A306_D4_BAR_SLOTS; s++) {
		const uint32_t x0 = A306_D4_BAR_X +
		    s * (A306_D4_BAR_W + A306_D4_BAR_GAP);
		const uint32_t x1 = x0 + A306_D4_BAR_W;
		const uint32_t y0 = y;
		const uint32_t y1 = y0 + A306_D4_BAR_H;

		if (s < A306_D4_BAR_DONE) {
			n = op2_c3_vb_quad(vb, n, x0, y0, x1, y1);
		} else {
			/* the ring path is kept so b431 can be reproduced exactly */
			const uint32_t e = A306_D4_BAR_EDGE;

			n = op2_c3_vb_quad(vb, n, x0, y0, x1, y0 + e);
			n = op2_c3_vb_quad(vb, n, x0, y1 - e, x1, y1);
			n = op2_c3_vb_quad(vb, n, x0, y0 + e, x0 + e, y1 - e);
			n = op2_c3_vb_quad(vb, n, x1 - e, y0 + e, x1, y1 - e);
		}
	}
	return n;
}

/*
 * Which layout this boot draws. b432's diamond and b433's bar are both live
 * code; the define picks one so a boot is always exactly one shape and the
 * probes always describe the thing that was drawn.
 */
#define A306_D4_LAYOUT_BAR      1

/*
 * b435 -- one block, at slot k, at the loop's row.
 *
 * Six vertices, not seventy-two: the loop draws ONE block per frame, so
 * VFD_INDEX_MAX is 5 rather than 71. That is deliberate. The rule this file
 * keeps relearning is that a field which has only ever held one value is
 * unexercised, and VFD_INDEX_MAX has held 71 for two boots running. A second
 * value that still produces the right count is worth more than a second boot
 * at the same value.
 */
static uint32_t
op2_c3_vb_frame(uint32_t *vb, uint32_t k)
{
	const uint32_t x0 = A306_D4_BAR_X +
	    k * (A306_D4_BAR_W + A306_D4_BAR_GAP);
	const uint32_t y0 = A306_D4_FRAME_Y;

	return op2_c3_vb_quad(vb, 0U, x0, y0, x0 + A306_D4_BAR_W,
	    y0 + A306_D4_BAR_H);
}

/*
 * b472 -- the texture image, built by code rather than memcpy'd from a
 * literal, for the same reason the vertex page is: a layout that is computed
 * cannot disagree with the descriptor that describes it. The pitch, the
 * width, the split column and the two colours are one set of defines, and
 * A306_TEXCONST1 is derived from A306_TEX_W -- so a texture that is 16 wide
 * and a descriptor that says 16 wide are the same number, not two numbers
 * that happen to match.
 *
 * The image is row-major with a 64-byte stride and 4 bytes a texel, which is
 * what TILE_MODE LINEAR means and what PITCH 64 says. Every texel left of
 * A306_TEX_SPLIT is 0xffffffff and every texel at or right of it is
 * 0x00000000, uniform in y -- so the V coordinate cannot change the result
 * and the boot does not depend on the sign or the origin of V.
 */
static void
op2_c3_tex_fill(uint32_t *tex)
{
	for (uint32_t y = 0; y < A306_TEX_H; y++) {
		uint32_t *row = tex + (y * A306_TEX_W);

		for (uint32_t x = 0; x < A306_TEX_W; x++) {
			row[x] = (x < A306_TEX_SPLIT) ?
			    A306_TEX_WHITE_DW : A306_TEX_BLACK_DW;
		}
	}
	/*
	 * b567 -- the one texel the composite needs, at the coordinate b565
	 * MEASURED rather than at the 2x2 block the boundary allowed: the
	 * colour that came back named (4,8), so (4,8) is the dword this
	 * writes -- A306_TEX_B_X0 + 1, A306_TEX_B_Y0 + 1. Writing the block's
	 * lower-left corner instead would have left the sampled texel at the
	 * page's own white and made a correct blend read as "no second draw".
	 * Everything else on this page is unchanged, so the page still reads
	 * "white for x < split" and the b561 line stays true apart from this
	 * single dword, which the tick names.
	 */
	{
		const uint32_t idx = (A306_TEX_B_Y0 + 1U) * A306_TEX_W +
		    (A306_TEX_B_X0 + 1U);

		tex[idx] = A306_TEX_A_HALF_DW;
		/*
		 * b567 -- READ IT BACK, once. This value is a STORE OF AN
		 * IMMEDIATE, so the four bytes 0x8000ff00 never appear
		 * contiguously in the kernel and no preflight can see them: a
		 * stale build and this one are indistinguishable by `strings`.
		 * Reading the dword out of the page after the store is a
		 * measurement of the WRITER, not of the reader (the reader is
		 * the colour the arm table reports), but it is what separates
		 * "the texel was wrong" from "the blend was wrong" in one
		 * line -- and the whole mix depends on this one dword.
		 */
		if (!gOP2TexASaid) {
			gOP2TexASaid = true;
			IOLog("OP2 GPU8916 F4b-2b: b574 TEXEL A at dword %u "
			    "(x=%u y=%u) = 0x%08x -- the second draw's "
			    "fragment, green at alpha 0x80\n",
			    idx, A306_TEX_B_X0 + 1U, A306_TEX_B_Y0 + 1U,
			    tex[idx]);
		}
	}
}

/*
 * b565 -- F5 TEST 2b. THE SAME TEXTURE WITH FOUR TEXELS CHANGED.
 *
 * The sampler reads u = c0.x = 0.25 and v = c0.y = 0.5, and BOTH are texel
 * boundaries (0.25 * 16 = 4.0, 0.5 * 16 = 8.0). Which side of a boundary a
 * NEAREST sampler rounds to is a centering convention this driver does not
 * set, so the texel it reads is one of FOUR: (3,7), (4,7), (3,8), (4,8).
 *
 * That is why this page changes a 2x2 block and not one texel. The four are
 * the complete set of texels consistent with the coordinate, so changing all
 * four keeps the test single-variable -- "the texels at the sampled
 * coordinate" -- while removing an ambiguity that would otherwise make a
 * correct sampler look like a null on three of its four possible answers.
 *
 * AND THEY ARE FOUR DIFFERENT COLOURS, which turns the ambiguity into an
 * instrument: the colour that comes back NAMES the texel, so this boot reads
 * the coordinate out of the hardware instead of assuming the convention.
 *
 * Everything else is identical to page A, including texel (12,7) -- the one
 * arm 6 reads through kFsConstZero -- so arm 6 must stay BLACK on both pages
 * and remains the control that says the sampler is reading a coordinate.
 *
 * Byte order is RGBA8 little-endian: byte 0 R, byte 1 G, byte 2 B, byte 3 A.
 */

static void
op2_c3_tex_fill_b(uint32_t *tex)
{
	op2_c3_tex_fill(tex);
	tex[(A306_TEX_B_Y0 + 0U) * A306_TEX_W + A306_TEX_B_X0 + 0U] =
	    A306_TEX_B_RED;
	tex[(A306_TEX_B_Y0 + 0U) * A306_TEX_W + A306_TEX_B_X0 + 1U] =
	    A306_TEX_B_GREEN;
	tex[(A306_TEX_B_Y0 + 1U) * A306_TEX_W + A306_TEX_B_X0 + 0U] =
	    A306_TEX_B_BLUE;
	tex[(A306_TEX_B_Y0 + 1U) * A306_TEX_W + A306_TEX_B_X0 + 1U] =
	    A306_TEX_B_MAGENTA;
}


/*
 * A fence is a CP_MEM_WRITE to a distinct word of the pre-filled status page.
 * Distinct words matter: one shared word would let a later fence overwrite the
 * evidence of an earlier one, so a single landing value could hide three
 * dropped packets.
 *
 * `off` is a DWORD index; CP_MEM_WRITE takes a byte address. b299 passed the
 * dword index straight through, so eight fences wrote into bytes 4..11 (the
 * middle of dword 1) while the reader looked at dwords 4..11 -- every fence
 * landed and all eight read back as the fill. An address unit is exactly the
 * kind of thing that is silent in both directions, so it is spelled out here.
 */
static uint32_t
op2_c3_fence(uint32_t *ring, uint32_t w, uint32_t statusPhys, uint32_t off,
    uint32_t value)
{
	ring[w++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ring[w++] = statusPhys + (off * 4U);
	ring[w++] = value;
	return w;
}

/*
 * CP_LOAD_STATE: header, two control dwords, then the payload inline.
 *
 *   dword0  DST_OFF[15:0] STATE_SRC[18:16] STATE_BLOCK[21:19] NUM_UNIT[31:22]
 *   dword1  STATE_TYPE[1:0] EXT_SRC_ADDR[31:2]
 *
 * NUM_UNIT counts 2-dword units (fd3 passes instrlen for a shader and
 * sizedwords/2 for constants, and a shader instruction is 8 bytes), so for
 * the shader below it is 5 and for the 16-dword constant block it is 8.
 */
static uint32_t
op2_c3_load_state(uint32_t *ring, uint32_t w, uint32_t block, uint32_t type,
    uint32_t dstOff, uint32_t numUnit, const uint32_t *data, uint32_t dwords)
{
	ring[w++] = cp_type3_packet(CP_LOAD_STATE_OP, 2 + dwords);
	ring[w++] = (dstOff & 0xffffU) | (CP_STATE_SRC_DIRECT << 16) |
	    ((block & 7U) << 19) | ((numUnit & 0x3ffU) << 22);
	ring[w++] = (type & 3U);
	for (uint32_t i = 0; i < dwords; i++) {
		ring[w++] = data[i];
	}
	return w;
}

/*
 * b420 -- the same load with SS_INDIRECT: the packet NAMES the data instead
 * of carrying it.
 *
 * fd3_emit_const_bo (fd3_emit.c:59-81) is this packet exactly --
 * OUT_PKT3(CP_LOAD_STATE, 2), SS_INDIRECT in dword 0, and dword 1 holding the
 * buffer address with ST_CONSTANTS in bits 1:0. EXT_SRC_ADDR is low=2 shr=2
 * (adreno_pm4.xml:703), so the raw field is (addr >> 2) << 2 = addr & ~3: the
 * address is dword-aligned, not shifted. NUM_UNIT still counts 2-dword units,
 * so 16 dwords is 8, the same value the direct form passes.
 *
 * Three dwords against the direct form's nineteen. That is the whole
 * difference in the stream, and it is why the length check is w=138.
 */
static uint32_t
op2_c3_load_state_indirect(uint32_t *ring, uint32_t w, uint32_t block,
    uint32_t type, uint32_t dstOff, uint32_t numUnit, uint32_t srcPhys)
{
	ring[w++] = cp_type3_packet(CP_LOAD_STATE_OP, 2);
	ring[w++] = (dstOff & 0xffffU) | (CP_STATE_SRC_INDIRECT << 16) |
	    ((block & 7U) << 19) | ((numUnit & 0x3ffU) << 22);
	ring[w++] = (srcPhys & ~3U) | (type & 3U);
	return w;
}

/*
 * b472 -- THE WHOLE TEXTURE BIND, IN FOUR PACKETS AND FIFTEEN DWORDS.
 *
 * This is fd3_emit.c's emit_textures() plus the TEX_OFFSET register that
 * fd3_emit_restore() writes once, and the only thing changed is the
 * transport: fd3 carries the descriptors in the ring (SS_DIRECT) and this
 * driver names them in the constant page (SS_INDIRECT), because b420
 * measured that SS_DIRECT does not deliver in the submission that draws and
 * b423 measured that SS_INDIRECT does. That is a substitution of a proved
 * mechanism for an unproved one, not a change of the state being described.
 *
 * The three loads differ in exactly the three ways the block enum says they
 * do, and each of the three numbers is copied from the reference's own
 * arithmetic rather than reasoned about:
 *
 *   samplers  block SB_FRAG_TEX     ST_SHADER     DST 16   NUM 1   -> 2 dwords
 *   texconst  block SB_FRAG_TEX     ST_CONSTANTS  DST 16   NUM 1   -> 4 dwords
 *   mipaddrs  block SB_FRAG_MIPADDR ST_CONSTANTS  DST 224  NUM 14  -> 14 dwords
 *
 * The unit size differs per block -- 2, 4 and 1 dwords -- which looks like a
 * mistake and is not: fd3 writes both the CP_LOAD_STATE packet length and
 * NUM_UNIT for each of the three, and they agree at 2, 4 and 1. A unit is
 * whatever the block is made of, not a fixed number of dwords.
 *
 * The 224 is BASETABLE_SZ * FRAG_TEX_OFF = 14 * 16, and the same product is
 * TPL1_TP_FS_TEX_OFFSET's BASETABLEPTR below. They are the same number
 * because they are the same address seen from two sides -- the table's base
 * and the offset the table is loaded at -- and writing them from one
 * expression is what stops them disagreeing.
 */
static uint32_t
op2_c3_tex_state(uint32_t *ring, uint32_t w, uint32_t constPhys)
{
	if (constPhys == 0U) {
		return w;
	}
	/*
	 * b576 -- THE TRANSPORT, AS A RUNG.
	 *
	 * b575 proved that no FIELD of this block reaches a second draw: the
	 * constant page held TEX_CONST_0 with SWIZ_X = ZERO (desc 0x4cc068c0,
	 * SWIZ-PAGE, 60/60) and draw 2's fetch still returned the unswizzled
	 * texel. So the block itself is loaded once and never re-read.
	 *
	 * The one thing this port does differently from the reference for this
	 * block is the transport. fd3_emit.c:171-228 emits the sampler and the
	 * descriptor with SS_DIRECT -- the data rides in the ring -- and it
	 * works on this silicon. This driver substitutes SS_INDIRECT for all
	 * three texture loads, on b420's measurement that SS_DIRECT does not
	 * deliver in the submission that draws. b420 measured that for the FS
	 * CONSTANTS block; nobody has measured it for SB_FRAG_TEX.
	 *
	 * So when gOP2C3TexDirect is set, the sampler and the descriptor go in
	 * the direct form and the mip table stays indirect -- the table's
	 * content is invariant across draws, so moving it too would make a
	 * null unreadable.
	 */
	if (gOP2C3TexDirect && gOP2ConstVirt != NULL) {
		/* samplers: 2 dwords a unit, one unit */
		w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS_TEX,
		    CP_STATE_TYPE_SHADER, A306_TEX_OFF, 1U,
		    (const uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_SAMP), 2U);
		/* texture descriptor: 4 dwords a unit, one unit */
		w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS_TEX,
		    CP_STATE_TYPE_CONSTANTS, A306_TEX_OFF, 1U,
		    (const uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_CONST), 4U);
	} else {
		/* samplers: 2 dwords a unit, one unit */
		w = op2_c3_load_state_indirect(ring, w, CP_STATE_BLOCK_FS_TEX,
		    CP_STATE_TYPE_SHADER, A306_TEX_OFF, 1U,
		    constPhys + A306_TEX_PAGE_SAMP);
		/* texture descriptor: 4 dwords a unit, one unit */
		w = op2_c3_load_state_indirect(ring, w, CP_STATE_BLOCK_FS_TEX,
		    CP_STATE_TYPE_CONSTANTS, A306_TEX_OFF, 1U,
		    constPhys + A306_TEX_PAGE_CONST);
	}
	/* mip address table: 1 dword a unit, TWENTY-EIGHT units.
	 *
	 * b569 varied the SOURCE, b571/b572 the DESTINATION, and all three
	 * were refused while 224 kept working. b573 stops moving anything the
	 * part refuses to move: one packet at 224 carries BOTH tables (page A
	 * in slot 0, page B in slot 14), so the store's content is invariant
	 * across draws and a load that is accepted only once is harmless.
	 * The selection is TEX_CONST_2.INDX in the descriptor.
	 */
	w = op2_c3_load_state_indirect(ring, w, CP_STATE_BLOCK_FS_MIPADDR,
	    CP_STATE_TYPE_CONSTANTS, A306_TEX_MIP_DST, A306_TEX_MIP_UNITS,
	    constPhys + A306_TEX_PAGE_MIP);
	{
		const uint32_t v = A306_TPL1_FS_TEX_OFFSET;

		w = op2_c3_type0(ring, w, 0x2342U, &v, 1);
	}
	return w;
}

#define A306_DRAW_TGT_BYTES    16384U /* the control target: 64x64 at 256 B */
#define A306_DRAW_TGT_PATTERN  0xcdcdcdcdU

/*
 * b500 -- the draw's pages, obtainable on demand.
 *
 * A draw needs three things this driver allocates: the page the vertex program
 * lives in (which also carries kIr3MovOne at offset 984, where
 * op2_c3_shader_bind points the FS), the page the fragment and vertex
 * constants are copied into, and the vertex buffer the VFD fetches from.
 * Until now stateProbe() was the only place that made them, which was fine
 * while stateProbe was the only place that drew.
 *
 * F4b's draw runs at -commit instead, and on that boot stateProbe never runs
 * at all -- the b499 log has no C3S line -- so every one of those addresses
 * would be 0 and the draw would be b428's fault exactly: SP_VS_OBJ_START and
 * VFD_FETCH pointed at address 0, no vertex produced, the draw retires, and
 * nothing in the log says why.
 *
 * This is b496's lesson in a new place. A PRECONDITION THAT IS A MEASUREMENT
 * ("the pages exist") must be obtainable by whoever needs it, not by whoever
 * happened to ask first. So the three allocations move here unchanged and in
 * the same order, and both callers ask for them.
 *
 * Idempotent: each block allocates only when its pointer is NULL, and the
 * contents are re-copied on every call so the programs stay a boot-time input.
 *
 * The return value covers only the two failures that were fatal before, the
 * shader page and the constant page. The vertex page's absence was never
 * fatal here and still is not: a caller about to draw checks gOP2C3VbPhys
 * itself and refuses by name, because a fetch from address 0 would measure a
 * fault that boot did not ask about.
 */
/*
 * b582 -- THE ARM NUMBER AS AN IEEE754 FLOAT, WITHOUT FLOATING POINT.
 *
 * The instrument is "put the arm number in c0.z and read the red channel
 * back", and c0.z is a float the fragment program moves to r0.z. But this
 * kext cannot compute a float: the kernel runs with FP/SIMD disabled and the
 * port has said so since b559 ("a kext has no floating point here"). So the
 * bit pattern is built with integer arithmetic instead of `(float)arm / n`.
 *
 * THE VALUE. x = m / 512 with m = ceil(arm * 512 / 255). That is dyadic, so
 * it is exact in a float, and m is chosen so that
 *
 *     x * 255  in  [arm, arm + 0.5)
 *
 * which means the RB produces arm whether it TRUNCATES or ROUNDS the unorm8
 * conversion -- a mode this port has never established, and one that would
 * otherwise make every reading off by one.
 *
 * THE BITS. For a positive x = (1 + f) * 2^e with m = 2^j + r:
 *   exponent field = 127 + j - 9
 *   mantissa       = r << (23 - j)
 * All integer, no FP register touched.
 *
 * arm is 1..120 here, so j is 0..7 and the shift is 16..23: no overflow.
 */
static uint32_t
op2_b582_arm_const(uint32_t arm)
{
	uint32_t m, j = 0U, k;

	if (arm == 0U) {
		return 0U;                      /* +0.0 -> red 0 */
	}
	m = (arm * 512U + 254U) / 255U;     /* ceil(arm * 512 / 255) */
	k = m;
	while (k > 1U) {
		k >>= 1;
		j++;
	}
	return ((127U + j - 9U) << 23) | ((m - (1U << j)) << (23U - j));
}

bool
OP2GPU8916::drawPrepare(void)
{
	/*
	 * b343 -- the program in real memory.
	 *
	 * fd3 executes shaders out of state memory, not out of the
	 * CP_LOAD_STATE upload: it points SP_VS_OBJ_START_REG at the shader's
	 * BO (fd3_program.c:274, OUT_RELOC(ring, vp->bo, 0, 0, 0)) and leaves
	 * INSTRBUFFERMODE at its default of BUFFER (fd3_program.c:98,
	 * `vpbuffer = BUFFER`).
	 *
	 * This file had the BUFFER *offsets* -- SHADEROBJOFFSET 0 for the VS
	 * and 128-5 for the FS, which is exactly fd3's fsoff -- but wrote the
	 * CACHE mode bit and left both OBJ_START registers at 0. So the SP
	 * was told to execute a program at physical address 0. Nothing faults,
	 * the draw retires, and no vertex is ever produced: the shape of every
	 * boot in this project.
	 *
	 * The five instructions go in a page the GPU can reach, because
	 * kIr3CopyConst is kernel text and its physical address is not
	 * something this driver can name. They are copied at BOTH offsets the
	 * SP can be told to use -- 0 (the VS's) and (128-5)*8 = 984 (the FS's)
	 * -- which is free because both stages run the same program.
	 */
	if (fShaderVirt == NULL) {
		fShaderVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE,
		    &fShaderPhys);
		if (fShaderVirt == NULL) {
			IOLog("OP2 GPU8916 C3S: no shader page\n");
			return false;
		}
	}
	/*
	 * b428 -- which five instructions the VERTEX stage runs. kIr3CopyConst
	 * takes the position from c0; kIr3FetchVertex takes x and y from r1,
	 * where VFD_DECODE(0).REGID now points. Both are ten dwords, so the
	 * SP_VS_LENGTH_REG, the OBJ_OFFSET and the HLSQ footprint written
	 * below are the same numbers either way -- the program is the only
	 * thing this switch moves.
	 *
	 * The FS is deliberately NOT switched: it keeps kIr3FsProbe on its
	 * own page (b400), so the colour path stays exactly as b427 measured
	 * it and the fill is still 0xffffffff.
	 */
	/*
	 * b516 -- arm 4 puts the SELECTED program at offset 0, the VS's slot.
	 *
	 * drawPrepare's own note has said it since b343: the program goes to
	 * both offsets "because both stages run the same program". If the FS
	 * reads offset 0, then every "fragment program" this project has
	 * claimed to change was a copy nobody reads, and the white box is the
	 * VS program's own r0. Arm 4 is the direct test: the geometry moves
	 * with it (the VS is that program now), so the answers are "grey" or
	 * "nothing drawn", and those are different statements.
	 */
	const uint32_t *sel = kOp2FsProgs[gOP2FsProg].prog;

	/*
	 * b546 -- at +16, not at +0. See A306_PROG_SHIFT_B546: the fetch starts
	 * two instructions past whatever address this driver declares, and the
	 * only compensation that does not depend on knowing the units of the
	 * entry field is to move the bytes. Offset 0 is deliberately left
	 * untouched, so a black box means the SP really does read it.
	 */
	/*
	 * b548 -- THE VERTEX PROGRAM GOES BACK. b547 wrote the FS's padded
	 * program here too, and because this page is what the VERTEX stage
	 * executes (A306_D4_VS_FETCH is 1, so it is kIr3FetchVertex), the clip
	 * position collapsed and NOT ONE PIXEL was drawn: all 120 arm samples
	 * read `changed 0/4096` and `first 0xa5a5a5a5`, the untouched sentinel,
	 * in both the surface and the fill.
	 *
	 * That null is the strongest positive result in this series: changing
	 * these bytes changed what the vertex stage did, so the bytes we write
	 * here ARE the program. What it could not answer is the FRAGMENT
	 * question -- with no geometry there are no fragments to colour, so
	 * b547 destroyed its own instrument. This line puts it back.
	 */
	/*
	 * b558 -- from arm draw 61 the vertex stage is handed the OTHER
	 * program. The bytes are the variable, the address is not: the bind
	 * still declares fShaderPhys, and the mode pair is what asks the SP
	 * to fetch them again.
	 */
	memcpy(fShaderVirt,
	    gOP2VsFlip ? kIr3CopyConst :
	    (gOP2FsWhere == 4U) ? sel :
	    (A306_D4_VS_FETCH ? kIr3FetchVertex : kIr3CopyConst),
	    A306_INSTRLEN * 8U);
	/*
	 * b514 -- F4b-2a. The FS program is now whatever the NAME selected
	 * (kOp2FsProgs[gOP2FsProg]), not the fixed kIr3MovOne. Everything else
	 * about this copy is unchanged: same offset 984, same ten dwords, so
	 * every length/offset register in the submission is untouched and the
	 * program is the only variable.
	 *
	 * b515 -- unless the arm puts the selection in the UPLOAD instead. Then
	 * this copy keeps kIr3MovOne deliberately: the two copies must DIFFER
	 * or the boot cannot say which one the SP read. Arm 2 writes both, and
	 * is the control that proves 0.5 can reach the output at all.
	 */
	memcpy((void *)((uintptr_t)fShaderVirt +
	    (128U - A306_INSTRLEN) * 8U),
	/*
	 * b561 -- from arm draw 61 this slot holds the SAMPLER instead of
	 * an immediate. Same ten dwords, so every length and offset
	 * register in the submission is untouched and the program is the
	 * only variable -- the same property kIr3MovHalf and kIr3MovOne
	 * have had since b514, which is what makes the colour attributable.
	 *
	 * b563 -- THIS SLOT IS DEAD FOR THE FRAGMENT STAGE, and has been
	 * since b396 gave it a page of its own. The bind declares
	 * fShaderFsPhys with SHADEROBJOFFSET 0, so the FS reads
	 * fShaderFsVirt + 0 and never this offset. b561 and b562 wrote
	 * here, which is why neither moved the colour; the live write is in
	 * op2_c3_fs_arm_tick(). Kept because the shared page is still the
	 * vertex stage's and a reader should see what the old arrangement
	 * was rather than an unexplained hole.
	 */
	    gOP2FsTex ? kIr3SamTex :
	    gOP2FsEighth ? kIr3MovEighth :
	    (gOP2FsWhere == 1U || gOP2FsWhere == 3U || gOP2FsWhere == 4U ||
	        gOP2FsWhere == 5U || gOP2FsWhere == 7U ||
	        gOP2FsWhere == 8U || gOP2FsWhere == 9U ||
	        gOP2FsWhere >= 10U)
	        ? kIr3MovOne : sel,
	    A306_INSTRLEN * 8U);
	/*
	 * b549 -- THE ADDRESS THE BIND DECLARES, WRITTEN WITH OUR BYTES.
	 *
	 * b548 settled two things at once: the vertex stage executes the shared
	 * page from instruction 2 (the pad put the two constant moves there and
	 * the clip position became exactly (c0.x, c0.y, undefined, undefined) --
	 * no pixels at all, 120/120 arms at first 0xa5a5a5a5), and the fragment
	 * stage reads NONE of its own three copies (the same pad on the FS page,
	 * the block-6 upload and the bind upload moved the box by zero values:
	 * R=0xbf, A=0xff, B/G the 00/ff patchwork, byte for byte b542-b545).
	 *
	 * What is left is the address the bind declares. op2_c3_shader_bind sets
	 * fsObjStart = shaderPhys with SHADEROBJOFFSET 123, i.e. shared + 984 --
	 * and +984 holds kIr3MovOne. With the entry two instructions in, the
	 * fragment fetch would land at shared + 1000.
	 *
	 * So: write the padded program at +1000, and change NOTHING else. The
	 * vertex program at +0 and MovOne at +984 stay exactly as they are, so
	 * the box cannot collapse and the only variable is this write.
	 *
	 * PREDICTION. If the FS reads the address the bind declares, its fetch
	 * lands on instruction 0 of this program and B goes to 0x3f with G to
	 * 0x7f -- neither value has appeared in any table this project has
	 * taken. If nothing moves, the declared address is dead for the fragment
	 * stage as well, and the only page left is the one the vertex stage
	 * uses.
	 */
	memcpy((void *)((uintptr_t)fShaderVirt +
	    (128U - A306_INSTRLEN) * 8U + A306_PROG_SHIFT_B546),
	    kIr3FsPad2XY, A306_INSTRLEN * 8U);
	/*
	 * b516 -- arm 3's own page. Written only when that arm is selected, so
	 * no other arm pays for the allocation or can be explained by it.
	 */
	if (gOP2FsWhere == 3U || gOP2FsWhere == 5U || gOP2FsWhere == 7U ||
	    gOP2FsWhere == 8U || gOP2FsWhere == 9U || gOP2FsWhere >= 10U) {
		if (gOP2FsPageVirt == NULL) {
			gOP2FsPageVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE,
			    &gOP2FsPagePhys);
			if (gOP2FsPageVirt == NULL) {
				IOLog("OP2 GPU8916 F4b-2a: no FS page for arm 3\n");
				return false;
			}
		}
		memcpy(gOP2FsPageVirt, sel, A306_INSTRLEN * 8U);
		op2_flush_dcache((vm_offset_t)gOP2FsPageVirt, PAGE_SIZE);
	}
	/*
	 * b523 -- THE CONTROL FOR b522's PANIC. THE PAGE WRITE IS REMOVED.
	 *
	 * b522 wrote the page the FS executes with the name-selected program
	 * (logged, 17 times, with the right program) and the output did not
	 * move -- so the fetch is cached per address. But that boot then took a
	 * kernel data abort AFTER a successful control draw, and two
	 * explanations fit: a latent fault in the render path that b520/b521
	 * never reached because their pipe wedged at arm 13, or the page write
	 * itself.
	 *
	 * This boot is that same kernel with the write gone and arm 13 still
	 * retired. ONE variable.
	 *
	 *   it panics too   the fault is pre-existing, the wedge was hiding
	 *                   it, and b522's measurement stands unchanged.
	 *   it does not     the write is the cause, and b522's result has to
	 *                   be re-read before anything is built on it.
	 *
	 * The b522 source is preserved in the b522 image and in docs/11 7.29.
	 */
	op2_flush_dcache((vm_offset_t)fShaderVirt, PAGE_SIZE);
	gOP2ShaderPhys = (uint32_t)fShaderPhys;
	/*
	 * b550 -- the FS page, published the same way and in the same place,
	 * so the bind declares a page that was filled on this very call.
	 */
	gOP2ShaderFsPhys = (uint32_t)fShaderFsPhys;
	/*
	 * b552 -- and its VIRTUAL address, because the deferred init bind has
	 * to write the named program onto this page immediately before it
	 * declares it. A physical address cannot be written through.
	 */
	gOP2ShaderFsVirt = fShaderFsVirt;

	/*
	 * b420 -- the fragment constants in a page HLSQ can reach, for the
	 * indirect form of CP_LOAD_STATE. Allocated once and cached; the
	 * contents are re-copied on every call because kFsConst is the
	 * experiment's input and may change between boots.
	 */
	if (gOP2ConstVirt == NULL) {
		uint64_t constPhys = 0;

		gOP2ConstVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE,
		    &constPhys);
		if (gOP2ConstVirt == NULL) {
			IOLog("OP2 GPU8916 C3S: no constant page\n");
			return false;
		}
		gOP2ConstPhys = (uint32_t)constPhys;
	}
	memcpy(gOP2ConstVirt, kFsConst, 16U * 4U);
	/*
	 * b423 -- the VS block at offset 64 of the same page. Two blocks in
	 * one page rather than a second allocation: the FS's 16 dwords are
	 * bytes 0..63, so 64 is the next free dword and the page is already
	 * proved reachable by HLSQ (b420). The VS block is kVsConst, the
	 * same 16 dwords the state submission has been uploading by
	 * SS_DIRECT -- which b422 showed the VS is not reading.
	 */
	memcpy((void *)((uintptr_t)gOP2ConstVirt + 64U), kVsConst, 16U * 4U);
	/*
	 * b518 -- arm 6's SECOND fragment constant block, at byte 128.
	 *
	 * b438 built this for the erase and it is the one instrument in this
	 * file that can ask a question about the FRAGMENT STAGE rather than
	 * about a page. kFsConst c0.xy is 0.25/0.5, which are texel
	 * BOUNDARIES (0.25*16 = 4.0, 0.5*16 = 8.0), so the texel read is one
	 * of (3,7)/(4,7)/(3,8)/(4,8) -- all of them x<8, the white half;
	 * kFsConstZero c0.xy is 0.78125, texel 12, in the black half. So a
	 * fragment program that READS c0 changes
	 * colour when this block is the one the load names -- and one that
	 * does not (kIr3MovOne and kIr3MovHalf are both immediates) cannot.
	 *
	 * That is exactly the question b514-b517 left open. Every arm so far
	 * changed an INSTRUCTION PAGE and nothing moved, which is consistent
	 * with two very different worlds: the SP is executing a latched
	 * program nobody can replace, or the white is not the fragment
	 * program's output at all. This arm moves no instruction. It moves
	 * the DATA a const-reading program would read, and it does so at a
	 * DIFFERENT ADDRESS (page + 128, not page + 0), so b436's per-address
	 * fetch cache cannot answer for it.
	 *
	 * b476 already measured this on the panel path: the zero block at 128
	 * turned a white rect black and the count of 0xffffffff fell. So the
	 * mechanism works on this silicon and the prediction is not a guess.
	 */
	if (gOP2FsWhere == 6U) {
		memcpy((void *)((uintptr_t)gOP2ConstVirt + 128U),
		    kFsConstZero, 16U * 4U);
	}
	/*
	 * b582 -- THE FRAME NAMES ITS OWN ARM.
	 *
	 * b581 (§7.112) proved the anomaly is a COUNT of exactly 30 submissions
	 * and not a clock, so the question is no longer WHEN but WHAT THE DRAW
	 * READ. This is the cheapest possible read of that: kIr3FsProbe computes
	 * r0 = (1.0, 1.0, c0.z, c1.x) and r0.z is the RED channel -- b542
	 * measured the mapping by moving c0.z and reading 0xbf back -- so c0.z
	 * IS a red byte the surface can be read from.
	 *
	 * Storing the arm number there gives three outcomes per half, and they
	 * are all distinguishable:
	 *
	 *   the arm's own number -> the draw read its own constant block
	 *   a DIFFERENT number   -> stale state, and the distance is the number
	 *                           in the channel (30 back? one back?)
	 *   0xa5a5a5a5           -> the draw never happened; that is the
	 *                           pre-fill, which this boot keeps for exactly
	 *                           this reason (b578's lesson)
	 *
	 * So "the frame is wrong" becomes "the frame is wrong because it read
	 * arm N's constants", which is a mechanism instead of an absence.
	 *
	 * Nothing else moves: the page is pinned to B, the blend is off, and the
	 * program is the probe on BOTH arms, so the program cannot be the
	 * variable (b579 measured that one already).
	 */
	if (gOP2ConstVirt != NULL) {
		static uint32_t saidArm;
		/*
		 * b584 -- THE TAG GOES WHERE THE LOAD POINTS.
		 *
		 * b583 (§7.116) dissolved the anomaly. `off 128` is not a
		 * driver decision: gOP2FsWhere has exactly one setter
		 * (op2_c3_fs_where, :3986) and one caller (OP2AGX.cpp:310,
		 * in.fsWhere), and userspace fills that field from
		 * kWhere[] -- slot 6 of the sixteen-slot sweep, whose label
		 * is "CONST@128    predict BLACK". The sweep refuses slot 14
		 * by name, so a pass is 15 draws, and slot 6 of pass p is
		 * arm 15p+7: 7, 22, 37, 52, 67, 82, 97, 112 -- the eight.
		 *
		 * kFsConstZero is (0.78125, 0.78125, 0, 0) in c0 with zeros
		 * in c1, so the probe r0 = (1.0, 1.0, c0.z, c1.x) predicts
		 * R=0, G=ff, B=ff, A=0 on exactly those eight: 0x0000ffff.
		 * That is what b582 measured and read as a lost load, and
		 * what the sampler program reads as 0x00000000 -- "predict
		 * BLACK", predicted in this file's own comment at :6180.
		 *
		 * THIS BOOT IS THAT READING'S FALSIFICATION, ONE VARIABLE:
		 * the tag is written at the offset the load names.
		 *
		 *   tag at +0    (b582)  8 arms read the zero block 0x0000ffff
		 *   tag at +off  (b584)  8 arms should read the tag 0x00<arm>ffff
		 *
		 * A is c1.x and kFsConstZero's c1.x is 0, so the alpha byte
		 * on those eight is 0x00 and not 0xff. That is the only
		 * difference between the two families and it is predicted
		 * here, before the boot, not discovered after it.
		 *
		 * If the eight stay 0x0000ffff, the block the load reads is
		 * NOT the block this write reaches, and §7.114's stale load
		 * is right after all. Both outcomes are a measurement.
		 *
		 * The offset is computed HERE rather than read from
		 * gOP2C3FsConstOff: that global is assigned at :6411, below
		 * this block, so at this point it still holds the PREVIOUS
		 * arm's offset. Reading it here would be the b565 defect
		 * class -- a capture from another arm presented as this one.
		 */
		const uint32_t tagOff = (gOP2FsWhere == 6U) ? 128U : 0U;
		uint32_t *c = (uint32_t *)((uintptr_t)gOP2ConstVirt + tagOff);
		/*
		 * b599 -- WHOSE TAG GOES IN THE FIELD.
		 *
		 * `gOP2BandTag` is nonzero for exactly one draw (its
		 * definition says why the override cannot be written from
		 * outside this function), and this is its only reader. The
		 * print below names the source as well as the value, because
		 * a line that says "arm 120" while writing arm 255's
		 * constant is the stale-label defect this file has paid for
		 * before: the number that matters is `c0z`, and the words
		 * around it must not contradict it.
		 */
		const uint32_t tagN = (gOP2BandTag != 0U) ? gOP2BandTag :
		    gOP2ArmN;

		c[2] = op2_b582_arm_const(tagN);    /* c0.z -> r0.z -> RED */
		if (saidArm != tagN) {
			saidArm = tagN;
			IOLog("OP2 GPU8916 F4b-2b: b584 C arm %u off %u "
			    "c0z 0x%08x expect 0x%02x%02xffff -- the RED "
			    "byte is the arm (tag %u from %s)\n",
			    (unsigned)gOP2ArmN, (unsigned)tagOff,
			    (unsigned)c[2],
			    (unsigned)((tagOff == 0U) ? 0xffU : 0x00U),
			    (unsigned)(tagN & 0xffU),
			    (gOP2BandTag != 0U) ? "the b599 override" :
			    "the sweep");
		}
		/*
		 * b601 -- THE ALPHA BYTE, WHICH COMES FROM c1 AND NOT c0.
		 *
		 * The program is r0 = (1.0, 1.0, c0.z, c1.x), and the mapping
		 * measured in b542 is r0.z -> R, r0.w -> A. So the colour and
		 * the alpha are two different files: the tag above writes
		 * c[2] = c0.z, and this writes c[4] = c1.x. A boot that moved
		 * only c0.z could never move the alpha byte, and the b599
		 * result shows it did not -- every band pixel is 0x??xxxxff.
		 *
		 * `gOP2BandAlpha == 0` means no override, so layer A keeps
		 * kFsConst's own 1.0 and is the control in the same frame.
		 *
		 * The print names the value that was WRITTEN and whether the
		 * blend is on, because those are the two things the result
		 * depends on and they are set in two different places
		 * (`gOP2BandAlpha` here, `gOP2BlendOn` in the draw). A line
		 * that printed the request rather than the write would be the
		 * b593 defect -- a label contradicting the draw.
		 */
		if (gOP2BandAlpha != 0U) {
			static uint32_t saidAlpha;

			c[4] = gOP2BandAlpha;    /* c1.x -> r0.w -> ALPHA */
			if (saidAlpha != gOP2BandAlpha) {
				saidAlpha = gOP2BandAlpha;
				IOLog("OP2 GPU8916 F4b-2b: b601 ALPHA c1x "
				    "0x%08x -> r0.w -> A, blend %u\n",
				    (unsigned)c[4],
				    (unsigned)(gOP2BlendOn ? 1U : 0U));
			}
		}
		/*
		 * b603 -- THE SCALE FOR THE VARYING: c0.x = 1/w, c0.y = 1/h.
		 *
		 * kIr3FsVarTex multiplies the interpolated position by these two
		 * to turn pixels into 0..1 UV. They are written HERE, in the
		 * block that owns the constant file, because drawPrepare()
		 * re-copies the whole block from kFsConst on every call and then
		 * writes c0.z from the arm -- a value written from outside would
		 * never survive. That is the b560 shape inverted: not a value
		 * that outlives its draw, but one that never survives at all.
		 *
		 * The geometry comes from `gOP2M3BandW/H`, which the band sets
		 * around this call. The guard tests them as well as the flag, so
		 * a request with no geometry cannot divide by zero and cannot
		 * write a scale the draw will not use.
		 *
		 * Nothing else in this driver reads c0.x/c0.y: kIr3FsProbe reads
		 * c0.z and c1.x, kIr3CopyConst reads c0.z/c0.w, and kIr3SamTex
		 * -- the one other reader -- is not selected while
		 * `gOP2BandVar` is set. So the two fields are free for the one
		 * draw that needs them.
		 */
		/*
		 * b606 BISECT -- THE SCALE BLOCK IS BACK. The gate term is not.
		 *
		 * b605 (pv select + state words) booted, and b603 (those plus
		 * this block plus the gate term) panicked. So exactly two
		 * candidates remain, and this build carries one of them.
		 *
		 *   b606 panics -> the SCALE BLOCK is causal. It writes c[0]/
		 *                  c[1] and owns a function-local static, both
		 *                  of which change what the compiler emits for
		 *                  the whole of drawPrepare().
		 *   b606 boots  -> the GATE TERM is causal, and it is a
		 *                  one-line condition in a different function.
		 */
		/*
		 * b608 -- THE SCALE IS OUT AGAIN, AND DELIBERATELY.
		 *
		 * b607 delivered it from op2_c3_band_scale() and panicked with
		 * b603/b606's exact registers at arm 1, before the block could
		 * run. b608 is not that experiment: it goes back to b605 -- no
		 * scale, no helper, no call -- and changes ONE thing instead,
		 * the FS program. A build carrying both would answer neither.
		 *
		 * c0.x/c0.y therefore hold kFsConst's 0.25/0.5 on this boot. The
		 * band will paint one colour; that is the expected reading, not a
		 * failure, and verdict (K) must not be run on this capture.
		 */
	}
	/*
	 * b561 -- F5 TEST 2a: THE TEXTURE PAGE AND ITS THREE TABLES.
	 *
	 * Everything below existed as code since b472 and had NO CALLER: the
	 * page was never allocated, the tables were never written, and
	 * op2_c3_tex_state() was never in a stream. So TPL1 has never returned
	 * a texel in this port, and "change one texel and that pixel changes"
	 * could not be asked until the sampler produced anything at all.
	 *
	 * THE PAGE. 16x16 RGBA8, 64 bytes a row, left half white and right half
	 * black, both uniform in y -- so the U coordinate is the only one that
	 * can be wrong and the V coordinate is not load-bearing. It is a page
	 * of its own, not a corner of the vertex or constant page: a fetch that
	 * read a neighbour's bytes would look exactly like a texture bug.
	 *
	 * THE MIP TABLE IS A LIST OF RAW ADDRESSES, and that is read out of the
	 * reference rather than reasoned about: fd3_emit.c emits one
	 * OUT_RELOC(ring, rsc->bo, slice->offset, 0, 0) per level and pads the
	 * rest with zeros, so entry 0 is the texture's own address and the
	 * other thirteen are 0. A single-level texture needs exactly that.
	 *
	 * THE SAMPLER AND THE DESCRIPTOR are A306_TEXSAMP0/1 and
	 * A306_TEXCONST0..3, whose derivations are at their defines. They go in
	 * the constant page at 256/264/280 because op2_c3_tex_state() loads them
	 * by SS_INDIRECT from there -- the same mechanism b423 measured as the
	 * only one that delivers in the submission that draws.
	 */
	if (gOP2TexVirt == NULL) {
		uint64_t texPhys = 0;

		gOP2TexVirt = IOMallocContiguous(A306_TEX_BYTES, PAGE_SIZE,
		    &texPhys);
		if (gOP2TexVirt != NULL) {
			gOP2C3TexPhys = (uint32_t)texPhys;
			op2_c3_tex_fill((uint32_t *)gOP2TexVirt);
			op2_flush_dcache((vm_offset_t)gOP2TexVirt,
			    A306_TEX_BYTES);
		}
	}
	/*
	 * b565 -- page B: the same 16x16 image with the four texels the
	 * coordinate can reach changed to four distinct colours. A separate
	 * allocation, not an offset in page A, because b435 measured that a
	 * rewrite at an address the part has already read is a null -- the
	 * fetch is keyed by ADDRESS.
	 */
	if (gOP2TexBVirt == NULL && gOP2C3TexPhys != 0U) {
		uint64_t texBPhys = 0;

		gOP2TexBVirt = IOMallocContiguous(A306_TEX_BYTES, PAGE_SIZE,
		    &texBPhys);
		if (gOP2TexBVirt != NULL) {
			gOP2C3TexBPhys = (uint32_t)texBPhys;
			op2_c3_tex_fill_b((uint32_t *)gOP2TexBVirt);
			op2_flush_dcache((vm_offset_t)gOP2TexBVirt,
			    A306_TEX_BYTES);
		}
	}
	if (gOP2C3TexPhys != 0U) {
		uint32_t *t = (uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_SAMP);
		uint32_t *d = (uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_CONST);
		uint32_t *m = (uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_MIP);
		uint32_t *mb = (uint32_t *)((uintptr_t)gOP2ConstVirt +
		    A306_TEX_PAGE_MIP_B);
		uint32_t i;

		t[0] = A306_TEXSAMP0;
		t[1] = A306_TEXSAMP1;
		/*
		 * b575 -- the SWIZ probe rides here, in the same dword as the
		 * format and the channel order. Zero outside the overlap
		 * branch, so the descriptor is the one every earlier boot
		 * measured; SWIZ_X = ZERO only for a draw that asked for it.
		 */
		d[0] = A306_TEXCONST0 | gOP2C3DescSwiz;
		d[1] = A306_TEXCONST1;
		/*
		 * b573 -- the selector: INDX names the table slot inside the
		 * 28-dword block the mip load writes, 0 for page A and 14 for
		 * page B. The reference does exactly this (fd3: INDX =
		 * BASETABLE_SZ * i) and it is the only field of the texture
		 * state that still differs between the two draws.
		 *
		 * b575 -- and it is NOT a variable this boot: both draws of
		 * the overlap arm read page B, so INDX is 14 in both and the
		 * mip table cannot explain anything the frame shows.
		 */
		/*
		 * b577 -- THE SELECTOR IS NO LONGER A VARIABLE. It is pinned at
		 * slot 14 on every draw, which is the value the first load of
		 * the boot already latched (b576: the descriptor is a register
		 * file and nothing this port issues re-latches it, in either
		 * transport). Pinning it makes the descriptor BYTE-IDENTICAL on
		 * both draws of an overlap arm, so the frame has exactly one
		 * variable left: the mip table's own content.
		 *
		 * This is the b576 lesson turned into a design rule: do not move
		 * a field that is latched, and do not need it to move.
		 */
		d[2] = A306_TEXCONST2 | A306_TEX_MIP_INDX(1U);
		d[3] = A306_TEXCONST3;
		/*
		 * b565 -- mip[0] follows the SELECTION, the same way the FS
		 * page follows the program name. This line runs on every
		 * drawPrepare, so a tick that only set the flag would be
		 * overwritten here; the table is written from one expression
		 * so the two cannot disagree.
		 *
		 * b569 -- and BOTH tables get that same value. The selection is
		 * carried by which table the load reads (op2_c3_tex_state), so
		 * a table that held a different page would be a second way for
		 * the two to disagree. One expression, two copies.
		 */
		/*
		 * b573 -- the two tables no longer follow the flag: slot 0 is
		 * page A and slot 14 is page B, always, so the 28-dword block
		 * the load carries is the same on every draw. The selection
		 * moved to the descriptor's INDX, above.
		 */
		/*
		 * b577 -- SLOT 14's mip[0] FOLLOWS THE FLAG, which is the b565
		 * mechanism restored on the half of the block the descriptor
		 * pins (INDX 14 -> table B -> mb[]).
		 *
		 * WHY THIS AND NOT THE DESCRIPTOR. b565 moved mip[0] from page A
		 * to page B at draw 91 of the same boot -- no program change, no
		 * bind re-arm -- and the colour followed white -> magenta. So the
		 * table is read THROUGH the base pointer and its content is live.
		 * b573's INDX, b575's SWIZ_X and b576's transport all failed, and
		 * b576 proved the transport is not the reason. The asymmetry is
		 * the field: a memory structure is live, a latched register is
		 * not. So the page rides in the memory structure.
		 *
		 * `gOP2TexB` true  -> slot 14's mip[0] is page B (magenta);
		 * `gOP2TexB` false -> slot 14's mip[0] is page A (green, a 0x80).
		 * Table A (slot 0) stays page A and is not read by this boot.
		 */
		m[0] = gOP2C3TexPhys;
		mb[0] = ((gOP2TexB || gOP2C3TexBPhys == 0U) ?
		    gOP2C3TexBPhys : gOP2C3TexPhys);
		for (i = 1U; i < A306_MAX_MIP_LEVELS; i++) {
			m[i] = 0U;
			mb[i] = 0U;
		}
		if (gOP2TexSaid++ == 0U) {
			IOLog("OP2 GPU8916 F4b-2b: b561 TEX page 0x%08x, %ux%u "
			    "RGBA8 pitch %u, left half white (x<%u) right half "
			    "black; mip[0] 0x%08x; sampler/descriptor at "
			    "const+%u/+%u, mip at +%u. c0.xy is 0.25/0.5 -- "
			    "texel BOUNDARIES (4.0, 8.0), so the texel read "
			    "is one of (3,7)/(4,7)/(3,8)/(4,8), all white\n",
			    (unsigned)gOP2C3TexPhys, A306_TEX_W, A306_TEX_H,
			    A306_TEX_PITCH, A306_TEX_SPLIT,
			    (unsigned)m[0], A306_TEX_PAGE_SAMP,
			    A306_TEX_PAGE_CONST, A306_TEX_PAGE_MIP);
		}
	}
	/*
	 * b585 -- THE FLUSH, REMOVED, ON A NAMED RANGE OF ARMS.
	 *
	 * The per-arm latch (§7.106) says a second draw's texture state is
	 * never re-read, while a state change ACROSS an arm boundary is. Both
	 * are submission boundaries -- drawInto() kicks and fences per call --
	 * so the boundary is not what differs. This line was the candidate:
	 * it is the only thing that flushes the constant page, and that page
	 * holds every input the latch is about.
	 *
	 * b585 REFUTED IT (§7.118), and it refuted the premise first: this
	 * function runs TWICE per arm, not once. b581 measured `subs == 2` and
	 * b585's own line count confirms it -- 238 lines for 120 arms, two per
	 * arm -- so there is no arm in which the flush is skipped between the
	 * two draws. The hypothesis "a second draw has no flush in front of
	 * it" was therefore false before the boot ran.
	 *
	 * And with the flush genuinely removed on arms 30..59, **28 of those
	 * 30 arms still read what the CPU wrote**. The state reaches the GPU
	 * without this flush, so the flush is not the delivery mechanism and
	 * the latch is something else. What the boot did find is that the page
	 * is not reliably coherent without it: 2 of the 30 read STALE, each by
	 * exactly the age of the line it read (the +128 block is written only
	 * on the sweep's slot-6 arms, so its stale copy was 15 arms old; the
	 * +0 block is written every arm, so its stale copy was 1 arm old).
	 *
	 * So the flush STAYS -- it is a real safety net, 2 wrong reads out of
	 * 30 without it -- but it is not the answer to §7.106. The instrument
	 * is kept because it costs one line and it is how that was measured.
	 *
	 *   unflushed arms do NOT name themselves -> the flush IS the
	 *       delivery, and the latch is explained: within an arm nothing
	 *       pushes the rewrite, so the second draw reads the first's
	 *       state. The fix is a flush (or a non-cached write) per draw.
	 *   unflushed arms DO name themselves   -> this part snoops its own
	 *       memory and the flush is belt-and-braces. The latch is then
	 *       in the SP/RB capture of the descriptor and the next boot
	 *       looks there.
	 *
	 * The second answer is the one the boot gave (28/30), so the latch's
	 * remaining candidate is b436's per-address fetch cache -- the same
	 * shape, "same address, new contents, old bytes" -- which is also
	 * consistent with every null in b570..b577.
	 */
	/*
	 * b586 -- THE FLUSH IS BACK ON EVERY ARM, AND THE SKIP IS THE CONTROL.
	 *
	 * b585 removed this flush on arms 30..59 and measured the result:
	 * 28 of those 30 arms still read what the CPU wrote, so the flush is
	 * not what delivers the state -- but 2 of them read STALE, each by
	 * exactly the age of the line (arm 37 at +128 read arm 22, fifteen
	 * back, because the +128 block is written only on the sweep's slot-6
	 * arms; arm 39 at +0 read arm 38, one back, because the +0 block is
	 * written every arm).
	 *
	 * That skip is a DELIBERATE DEFECT and it does not stay in the driver.
	 * It is reverted here, and the revert is also b585's reversal test:
	 *
	 *   with the flush restored, 37 and 39 name themselves -> b585's
	 *       attribution is confirmed in the other direction, and the two
	 *       stale reads were caused by removing the flush.
	 *   37 and 39 are STILL stale -> the staleness was not the flush,
	 *       b585's reading is wrong, and the cause is elsewhere. Also a
	 *       result, and the reason this is worth a boot.
	 *
	 * The line is kept so the capture still says, per arm, that the flush
	 * ran and what the CPU wrote -- a boot whose flush state is not printed
	 * cannot be compared with b585's at all.
	 */
	{
		const bool doFlush = true;   /* b586: every arm, as before b585 */

		if (doFlush) {
			op2_flush_dcache((vm_offset_t)gOP2ConstVirt, PAGE_SIZE);
		}
		if (gOP2FsArm) {
			const uint32_t tOff = (gOP2FsWhere == 6U) ? 128U : 0U;
			const uint32_t wrote = (gOP2ConstVirt != NULL) ?
			    ((const uint32_t *)
			    ((uintptr_t)gOP2ConstVirt + tOff))[2] : 0U;

			IOLog("OP2 GPU8916 F4b-2b: b586 F arm %u flush %u "
			    "off %u c0z 0x%08x -- CPU wrote this, the draw "
			    "must read it\n",
			    (unsigned)gOP2ArmN, doFlush ? 1U : 0U,
			    (unsigned)tOff, (unsigned)wrote);
		}
	}
	/*
	 * b518 -- which block the NEXT submission's fragment load names.
	 * Set here, per call, because drawPrepare() runs immediately before
	 * every draw and gOP2C3FsConstOff is a global the other paths also
	 * write: leaving it at 128 would silently move the panel paths'
	 * constants too.
	 */
	gOP2C3FsConstOff = (gOP2FsWhere == 6U) ? 128U : 0U;

	/*
	 * b428 -- the vertex buffer, in a page the VFD can fetch from.
	 *
	 * A page for sixteen bytes, for the same reason the constants got one:
	 * The vertex data is kernel memory and its physical address is not something
	 * this driver can name, while VFD_FETCH(0) takes an address. The page
	 * is allocated once and re-filled on every call, so the positions stay
	 * a boot-time input like kVsConst.
	 *
	 * The whole page is flushed, not the sixteen bytes: the VFD reads at
	 * the granularity of its own fetch, and a line that is half-written is
	 * a fetch that depends on what happened to be in the cache.
	 *
	 * Allocation failure is not fatal here -- the caller checks
	 * gOP2C3VbPhys and refuses to draw, because a fetch from address 0
	 * would measure a fault this boot did not intend to ask about.
	 */
	if (gOP2VbVirt == NULL) {
		uint64_t vbPhys = 0;

		/*
		 * b467 -- eight pages, not one. See A306_D4_VB_PAGES: the
		 * sustained compositor needs 288 quads at stride 64 and a
		 * page holds 64 of them.
		 */
		gOP2VbVirt = IOMallocContiguous(A306_D4_VB_ALLOC, PAGE_SIZE,
		    &vbPhys);
		if (gOP2VbVirt != NULL) {
			gOP2C3VbPhys = (uint32_t)vbPhys;
		}
	}
	if (gOP2VbVirt != NULL) {
		/*
		 * b431 -- the page is filled by code now, not memcpy'd from
		 * a literal. The count is a runtime value for the same
		 * reason: a layout that changes with the progress has a
		 * vertex count that changes with it, and VFD_INDEX_MAX has
		 * to follow or the last slot is silently clipped.
		 */
		if (gOP2DrawQuad != 0U) {
			/*
			 * b511 -- the layout has to match the target, and the
			 * log below has to say which one ran: a line that
			 * always claims "bar at (27,600)" while the page
			 * holds a quad at the origin is the same class of
			 * defect as a flag the decode does not print.
			 */
			gOP2C3Verts = op2_c3_vb_quad((uint32_t *)gOP2VbVirt);
		} else {
			gOP2C3Verts = A306_D4_LAYOUT_BAR ?
			    op2_c3_vb_bar((uint32_t *)gOP2VbVirt, A306_D4_BAR_Y) :
			    op2_c3_vb_diamond((uint32_t *)gOP2VbVirt);
		}
		op2_flush_dcache((vm_offset_t)gOP2VbVirt, PAGE_SIZE);
	}
	/*
	 * b560's second vertex page USED TO BE ALLOCATED HERE, and it is gone
	 * because nothing fetches it any more. b560 (F5 test 1) moved
	 * VFD_FETCH to a page holding the quad with its right edge at x=32 and
	 * closed the rung; b561 asks a different question and leaves the
	 * geometry alone, so an allocation whose only reader was that boot's
	 * tick would be a page this file fills and never uses -- and its log
	 * line ("Nothing fetches it until arm draw 60") would be FALSE, which
	 * is worse than no line at all.
	 *
	 * The mechanism is not lost: §7.72-73 records it, gOP2VsAlt and
	 * gOP2VsAltPhys still exist as its record, and the stream's fetch
	 * address still tests them -- so re-arming it is an allocation and a
	 * writer, not a rewrite.
	 */
	if (gOP2DrawQuad != 0U) {
		/*
		 * b589 -- the line says which geometry the PAGE holds, so a
		 * band boot cannot be read as a box boot. A log that claims
		 * 64x64 while the page holds a band is the b511 defect again.
		 */
		if (gOP2FsArm == 0U && gOP2M3BandW != 0U && gOP2M3BandH != 0U) {
			IOLog("OP2 GPU8916 C3S: b511 vb page 0x%08x, %u vertices, "
			    "b589 BAND at (0,0) %ux%u -- the measurement window "
			    "stays 64x64, so `outside` is expected to be 1\n",
			    gOP2C3VbPhys, gOP2C3Verts,
			    (unsigned)gOP2M3BandW, (unsigned)gOP2M3BandH);
		} else {
			IOLog("OP2 GPU8916 C3S: b511 vb page 0x%08x, %u vertices, "
			    "QUAD at (0,0) 64x64 covering the target\n",
			    gOP2C3VbPhys, gOP2C3Verts);
		}
	} else {
	IOLog("OP2 GPU8916 C3S: b476 vb page 0x%08x, %u vertices, %u of %u "
	    "slots solid, bar %ux%u at (%u,%u)\n",
	    gOP2C3VbPhys, gOP2C3Verts, A306_D4_BAR_DONE,
	    A306_D4_BAR_SLOTS, A306_D4_BAR_W, A306_D4_BAR_H,
	    A306_D4_BAR_X, A306_D4_BAR_Y);
	}

	/*
	 * b501 -- the control target. A page the driver owns, drawn into by the
	 * same stream before the surface is touched, so that a hang can be
	 * attributed. See DrawResult's ctl fields for the two readings.
	 *
	 * Prefilled with a sentinel rather than zeroed: zero is a legitimate
	 * pixel value (b392 measured 00000000 among the fragment program's
	 * outputs), so "the draw wrote nothing" and "the draw wrote black" are
	 * the same reading against a zeroed page and different ones against
	 * this.
	 */
	if (fDrawTgtVirt == NULL) {
		uint64_t t = 0;

		fDrawTgtVirt = IOMallocContiguous(A306_DRAW_TGT_BYTES,
		    PAGE_SIZE, &t);
		if (fDrawTgtVirt != NULL) {
			fDrawTgtPhys = t;
		}
	}
	if (fDrawTgtVirt != NULL) {
		uint32_t *q = (uint32_t *)fDrawTgtVirt;
		uint32_t i;

		for (i = 0; i < A306_DRAW_TGT_BYTES / 4U; i++) {
			q[i] = A306_DRAW_TGT_PATTERN;
		}
		op2_flush_dcache((vm_offset_t)fDrawTgtVirt,
		    A306_DRAW_TGT_BYTES);
	}

	return true;
}

bool
OP2GPU8916::stateProbe(void)
{
	gOP2C3S.ran = true;

	/*
	 * Precondition, checked not assumed: this appends to the ring the C2
	 * step set up, so if that submission did not land there is nothing to
	 * append to and a failure here would be blamed on the state path.
	 */
	if (!gOP2C2.magicSeen || !gOP2C2.scratchOk) {
		IOLog("OP2 GPU8916 C3S: C2 did not complete (exec=%u mem=%u) - "
		    "not uploading state\n",
		    gOP2C2.scratchOk ? 1 : 0, gOP2C2.magicSeen ? 1 : 0);
		return false;
	}

	uint32_t *ring = (uint32_t *)fRingVirt;
	uint32_t *st32 = (uint32_t *)fStatusVirt;
	uint32_t statusPhys = (uint32_t)fStatusPhys;
	uint32_t w = gOP2C2.wptr;      /* continue where C2 stopped */

	/* Words 4..11 hold this step's eight fences; clear them to the fill. */
	for (uint32_t i = 0; i < 32; i++) {
		st32[i] = A306_FILL;
	}
	op2_flush_dcache((vm_offset_t)fStatusVirt, PAGE_SIZE);

	/*
	 * Re-arm the ring rather than append to it.
	 *
	 * b301-b304 all appended a second submission to the armed ring and none
	 * of it executed: RPTR reached WPTR, ME_CNTL read BUSY, and not one
	 * fence landed -- including a control fence at dword 0, the address
	 * C2's fence uses successfully in the same boot. Ruled out along the
	 * way: addressing (control fence), caching (dc civac), the C4 sweep
	 * (b303), 0xaa filler decoded as a type-2 skip (b304), and the missing
	 * halt->publish->run transition (b304).
	 *
	 * What is left is that this CP will only run the submission that
	 * follows an arming. So do exactly what ringStart does, which is known
	 * to work: halt, rewind both pointers, fill the ring from index 0, then
	 * publish and unhalt.
	 *
	 * b308: the rewind was the bug all along. CP_RB_RPTR is read-only, so
	 * "reset both pointers" reset only WPTR and the CP resumed at its own
	 * position. See op2_gpu_rewind() for the full evidence chain -- it
	 * accounts for the head skip, for b306's "moving the fences did not
	 * help", and for b307's pad making things worse.
	 */
	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	gOP2C3S.rptrBeforeRewind = op2_gpu_rewind(fGPU);
	gOP2C3S.rptrAfterRewind = op2_rd(fGPU, AXXX_CP_RB_RPTR);

	/*
	 * b308 measured the shape of the problem; b309 and b310 measured the
	 * two things that do not fix it.
	 *
	 * b308 (stream written from dword 0): 5/8. Every fence at ring dword
	 * 16 or above landed and none below it -- including fence 2, which used
	 * to land when the CP resumed at 11. So the first 64-byte line is a
	 * dead zone for a submission that follows a rewind.
	 *
	 * b309 (one-line CP_NOP pad, stream at 32): 0/8, RPTR stuck at 48, ME
	 * busy, and the boot never returned to fastboot. b307's 16-dword pad
	 * produced the identical signature, so a multi-dword CP_NOP at the head
	 * of a stream stops this CP dead, at any size.
	 *
	 * b310 (stream written at 16, nothing at 0): 0/8 again, RPTR 48 again.
	 * The difference from b308 is that dwords 0..15 still held the *stale*
	 * C2 stream and C3 indirect buffer, which the CP re-executed -- a
	 * second CACHE_FLUSH_TS, the packet the reference measured as wedging
	 * the pipe before 3D init.
	 *
	 * The proof that the rewind took is fence 2: it sits at ring dwords
	 * 13..15 and landed every time the CP resumed at 11, so its absence in
	 * b308 means the pointer really did move to 0.
	 *
	 * b311 (b308's layout shifted by 16, head = 4 fences + 2 type-0 writes,
	 * total 131 dwords): 0/8 and RPTR 48 again. So the head's *content* is
	 * not the variable either.
	 *
	 * b312 (b308's head, 16 harmless dwords appended to the END, total 131)
	 * executed and landed the same 5/8 with RPTR=131. Length is not the
	 * variable either.
	 *
	 * What is left is the one thing all five boots agree on: the packet the
	 * CP *executes first* after a rewind. It starts at dword 16, and
	 *
	 *   b308, b312   dword 16 = type-0 register write  -> executed
	 *   b309         dword 16 = CP_NOP pad             -> wedge, RPTR 48
	 *   b310, b311   dword 16 = CP_MEM_WRITE fence     -> wedge, RPTR 48
	 *
	 * A type-0 write goes straight to the ME; a type-3 packet has to go
	 * through the PFP's queue, which is not usable yet. So the stream below
	 * opens with a 16-dword sacrificial line (the line the rewind loses)
	 * followed by a type-0 primer, and every real fence sits after that.
	 * The primer writes CP_SCRATCH_REG0 -- GPU-internal, no VBIF, no DRAM.
	 */
	w = 0;
	{
		uint32_t i;
		const uint32_t zero = 0;

		/* the lost line: fences + config groups, none of it load-bearing */
		for (i = 0; i < 3; i++) {
			w = op2_c3_fence(ring, w, statusPhys,
			    A306_S2_SCRATCH_DW, 0U);
		}
		{
			const uint32_t v[4] = {
				A306_HLSQ0, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
		}
		{
			const uint32_t v[2] = {
				(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
				(A306_CONSTLEN & 0x3ffU) |
				    (A306_FS_CONST_BASE_VEC4 << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, v, 2);
		}
		/* the primer: first packet the CP executes, type 0, no memory */
		w = op2_c3_type0(ring, w, A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
	}

	gOP2C3S.ringStart = w;

	IOLog("OP2 GPU8916 C3S: rewind: RPTR %u -> %u (RB_CNTL=0x%08x), "
	    "primer at %u\n",
	    gOP2C3S.rptrBeforeRewind, gOP2C3S.rptrAfterRewind,
	    op2_rd(fGPU, AXXX_CP_RB_CNTL), w);

	/*
	 * b305-b307 lost the first two fences of every re-armed stream because
	 * the rewind was a no-op; the residue was the prefetched line, which
	 * starting at the CP's own pointer avoids entirely. Every fence should
	 * land now, so 8/8 is the expected result.
	 */

	/*
	 * b298 taught the order the hard way: the four CP_LOAD_STATE packets
	 * went first, the CP consumed the whole submission, and NOT ONE fence
	 * landed -- while the C2 fence in the same boot did. AHB_ERR moved off
	 * its pre-existing 0x9c to 0x36110004. The upload's destination comes
	 * from SP_VS_LENGTH / SP_VS_OBJ_OFFSET, which at reset are zero, so
	 * HLSQ was told to store a program in a zero-length buffer. freedreno's
	 * order is the opposite of what I wrote: emit_shader() is at
	 * fd3_program.c:420, after every one of these registers is set.
	 *
	 * So the configuration goes first, in three groups, and only then the
	 * uploads. Eight fences, each on its own word, so one boot names the
	 * group that stopped the CP rather than leaving it to guesswork.
	 */
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[0], A306_S2_ALIVE);

	{
		const uint32_t v[4] = {
			A306_HLSQ0, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
		};
		w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
	}
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[1], A306_S2_HLSQ_CTL);

	{
		const uint32_t v[2] = {
			(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
			    ((A306_INSTRLEN & 0xffU) << 24),          /* VS */
			(A306_CONSTLEN & 0x3ffU) |
			    (A306_FS_CONST_BASE_VEC4 << 12) |
			    ((A306_INSTRLEN & 0xffU) << 24),          /* FS */
		};
		w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, v, 2);
	}
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[2], A306_S2_HLSQ_VSFS);

	{
		const uint32_t sp = (1U << 20);                   /* SLEEPMODE 1 */
		w = op2_c3_type0(ring, w, A3XX_SP_SP_CTRL_REG, &sp, 1);
	}
	/*
	 * b500 -- the three pages, asked for by name. See drawPrepare() for why
	 * this is a function and not three blocks of allocation here.
	 */
	if (!drawPrepare()) {
		return false;
	}

	/*
	 * b396 -- the fragment program at offset 0 of its OWN page.
	 *
	 * Everything about the FS's program has been excluded by measurement:
	 * the constant file (b387, b393), the instruction stream itself (b393
	 * -- an immediate program changed nothing), delivery in the drawing
	 * submission (b394), the invalidate in front of it (b395), and every
	 * register field against fd3. The one thing never tested is the FS
	 * fetching from an OBJ_START that *is* the program.
	 *
	 * Both stages have shared one page: the VS at offset 0 and the FS at
	 * (128 - 5) * 8 = 984 with SHADEROBJOFFSET 123, which is fd3's fsoff.
	 * If that arithmetic is not how the SP composes the address -- if
	 * SHADEROBJOFFSET is not in 8-byte units, or is not added to
	 * OBJ_START at all -- the FS reads something that is not this program,
	 * and every boot from b343 to b395 would look exactly as it does.
	 *
	 * This page makes the address unambiguous: FS OBJ_START = this page,
	 * SHADEROBJOFFSET = 0, program at offset 0. The VS keeps the shared
	 * page and the FS's state-memory upload (block 6, offset 0) is
	 * unchanged, so both remaining paths still carry the same five
	 * instructions and the program stays the only variable.
	 */
	if (fShaderFsVirt == NULL) {
		fShaderFsVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE,
		    &fShaderFsPhys);
		if (fShaderFsVirt == NULL) {
			IOLog("OP2 GPU8916 C3S: no fragment shader page\n");
			return false;
		}
	}
	/*
	 * b555 -- PAGE B: A DIFFERENT ADDRESS, WRITTEN ONCE.
	 *
	 * The flip declares this page instead of the one above from a known arm
	 * draw onwards. Its content is a constant of the boot -- written here
	 * and never again -- so that a change in the read-back can only be the
	 * address and cannot be the bytes. That is the opposite of page A,
	 * which drawPrepare's caller rewrites on every draw with the named
	 * program, and it is why the two are separate allocations rather than
	 * two offsets in one.
	 *
	 * The constants are unaffected: the declaration keeps CONSTOBJECTOFFSET
	 * 128 and SHADEROBJOFFSET 0, exactly as page A's, so a black box would
	 * mean the program did not load rather than that c0 went missing.
	 */
	if (gOP2FsAltVirt == NULL) {
		gOP2FsAltVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE,
		    &gOP2FsAltPhys);
		if (gOP2FsAltVirt == NULL) {
			gOP2FsAltPhys = 0;
			IOLog("OP2 GPU8916 F4b-2a: b555 NO PAGE B -- the flip "
			    "will refuse and say so; this boot measures "
			    "nothing about the address\n");
		} else {
			memcpy(gOP2FsAltVirt, kIr3MovEighth,
			    A306_INSTRLEN * 8U);
			op2_flush_dcache((vm_offset_t)gOP2FsAltVirt,
			    PAGE_SIZE);
			IOLog("OP2 GPU8916 F4b-2a: b555 PAGE B 0x%08x holds "
			    "kIr3MovEighth 0.125 (dwords %08x %08x), page A "
			    "0x%08x, flip after %u arm draws\n",
			    (unsigned)gOP2FsAltPhys,
			    kIr3MovEighth[0], kIr3MovEighth[1],
			    (unsigned)fShaderFsPhys,
			    (unsigned)A306_FS_ALT_ARM);
		}
	}
	/*
	 * b400/b401 -- kIr3FsProbe, not kIr3CopyConst: the FS page carries the
	 * probe program (b401: three immediates then the constant read last).
	 * The VS page above still carries kIr3CopyConst, so the two stages no
	 * longer run the same five instructions -- which is the variable under
	 * test. The length is unchanged at A306_INSTRLEN, so no length or
	 * offset register moves.
	 */
	/*
	 * b546 -- the same +16 shift on the FS's own page. If this is the page
	 * the SP reads, the box becomes R=0x3f A=0x7f (kIr3FsProbeXY's tail
	 * reads c0.x and c0.y), which is a different answer from the shared
	 * page's 0xffbf7f3f and therefore separates the two candidates.
	 */
	/*
	 * b551 -- THE NAME SELECTS THE PROGRAM, ON THE PAGE THE SP ACTUALLY
	 * READS.
	 *
	 * b550 proved the register is honoured: the FS page's kIr3FsPad2XY,
	 * entered at instruction 2, produced B=c0.x=0x40 and G=c0.y=0x80 in
	 * every enumerated dword. So this page is live. The one thing still
	 * fixed is its CONTENT -- b550 wrote the same five instructions for
	 * every draw, so the name could not matter and all sixteen arms drew
	 * the same colour.
	 *
	 * gOP2FsProg is set by op2_c3_fs_select() from the name QuartzCore
	 * asked for, and OP2AGX calls it immediately before drawSurface, so
	 * at this point it names THIS draw's program. Writing
	 * kOp2FsProgs[gOP2FsProg].prog here is one variable: the page's
	 * contents follow the name instead of a constant.
	 *
	 * THE ENTRY IS +2 INSTRUCTIONS, SO THE PREDICTION IS NOT `expect`.
	 * All three table programs are mov x, mov y, mov z, mov w, end --
	 * entered at 2 they execute the Z and W movs and leave B and G
	 * unwritten. So:
	 *
	 *   fo1 (kIr3MovHalf,    0.5)  -> R = 0x80, A = 0x80
	 *   fo2 (kIr3MovQuarter, 0.25) -> R = 0x40, A = 0x40
	 *   fo0 (kIr3MovOne,     1.0)  -> R = 0xff, A = 0xff
	 *
	 * `expect` in the table still says 0x80808080 etc. -- it describes the
	 * program run from instruction 0, so the arm table will print a
	 * MISMATCH for a CORRECT answer. The verdict reads R and A, never
	 * `first` against `expect`.
	 *
	 * Every arm sends fo1 except arm 9, which sends fo2. The answer is
	 * therefore two colours differing by exactly the ratio the table
	 * names, and neither is 0xffffffff (the untouched box) nor 0x00008040
	 * (b550's). A boot where every arm agrees is not a null about the
	 * name -- it says the page write is not being seen, which is a
	 * different and equally useful finding.
	 */
	/*
	 * b603 -- ONE DRAW GETS THE VARYING PROGRAM INSTEAD OF THE NAMED ONE.
	 *
	 * This is the live write: the bind declares fShaderFsPhys with
	 * SHADEROBJOFFSET 0, so the FS executes fShaderFsVirt + 0, and this
	 * memcpy is what puts bytes there. `gOP2BandVar` is nonzero for
	 * exactly one draw (its definition says why), so every other draw
	 * takes the branch it took in b602 -- including layer A of the same
	 * frame, which is the control.
	 *
	 * kIr3FsVarTex is the same length as every table program, so
	 * A306_INSTRLEN and both length registers are untouched and the
	 * program is the only variable.
	 */
	/*
	 * b608 -- THE VARYING PROGRAM IS OUT; THE VARYING WIRING STAYS IN.
	 *
	 * b605's capture shows the GPU WEDGING, and names the moment: the first
	 * draw whose submission carries the varying. The 1242x512 band draw
	 * (gOP2BandVar clear) retires 4/4 and writes 4096/4096. The very next
	 * draw -- 1242x256, `b603 VAR` printed, so gOP2BandVar is set -- gets
	 * `fences 3/4 changed 2048/4096`, and after it the ring's rptr is
	 * FROZEN at 8400 while wptr climbs 8479 -> 9914. `busy` reads
	 * `CP_ME,CP_NRT,PC_DCALL,VPC,SP,HLSQ,GPU_NOHC,GPU`. Eleven further
	 * band draws then report `fences 0/4` and `first 0xcdcdcdcd`.
	 *
	 * VPC and SP in that busy set is the interpolator and the shader
	 * processor. So either the FS program that READS the varying (`ldlv`)
	 * wedges the SP, or the four state words that DECLARE it wedge the
	 * VPC. This build separates those two halves and nothing else: the
	 * state words, `PRIMVTX 0x241` and the varying FS page stay exactly as
	 * b605 had them; only the program written into that page goes back to
	 * the named one.
	 *
	 *   b608 draws (flat colour, no varying) -> the WIRING is fine and
	 *        `kIr3FsVarTex` -- `ldlv` reading l[8] -- is what wedges the
	 *        SP. The next build then moves the read, not the declaration.
	 *   b608 still wedges -> the WIRING is what wedges the VPC, and the
	 *        program is exonerated. Then the five dwords are wrong, and
	 *        the cheapest one to doubt is TOTALVSOUTVAR in SP_VS_PARAM_REG.
	 *
	 * Either way this is a measurement of the GPU's own behaviour, not of
	 * the kernel: the console stays alive through the wedge, so the log
	 * survives even though nothing draws.
	 */
	memcpy((void *)((uintptr_t)fShaderFsVirt + A306_PROG_SHIFT_B547),
	    kOp2FsProgs[gOP2FsProg].prog,
	    A306_INSTRLEN * 8U);
	op2_flush_dcache((vm_offset_t)fShaderFsVirt, PAGE_SIZE);
	{
		/*
		 * LENGTH is the instruction count; INSTRBUFFERMODE = BUFFER
		 * (bit 1) means the shader executes out of the state memory at
		 * OBJ_START, which is what fd3 does and what the offsets below
		 * were always laid out for. Footprints are 1 register because
		 * these shaders touch r0 only.
		 */
		const uint32_t v[3] = {
			(0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
			    (0U << 20) | (1U << 21) |
			    ((A306_INSTRLEN & 0xffU) << 24),          /* VS_CTRL0 */
			(A306_CONSTLEN & 0x3ffU) |
			    (A306_CONSTFOOTPRINT << 10) |
			    (A306_VS_TOTAL_IN << 24),                 /* VS_CTRL1 */
			/*
			 * b341 -- SP_VS_PARAM_REG. POSREGID 0 is right: the
			 * shader writes r0 as its clip position. PSIZEREGID
			 * 0 is NOT right, and it is the same mistake as the
			 * VFD sentinel in b333: 0 is regid(0,0) = r0.x, not
			 * "no register".
			 *
			 * fd3 sets it to ir3_find_output_regid(vp,
			 * VARYING_SLOT_PSIZ) (fd3_program.c:149), which
			 * returns regid(63,0) = 0xFC when the vertex shader
			 * does not write gl_PointSize. Ours does not. So the
			 * hardware was being told the point size lives in
			 * r0.x -- and r0.x is the clip position's x,
			 * -0.96875 from kVsConst. A negative point size
			 * covers nothing, the draw retires, no fault is
			 * raised and the target is untouched: exactly the
			 * signature b337/b340 finally isolated.
			 */
			(0U << 0) | (0xFCU << 8),                 /* VS_PARAM */
		};
		w = op2_c3_type0(ring, w, A3XX_SP_VS_CTRL_REG0, v, 3);
	}
	{
		/*
		 * b343: OBJ_START is the address the SP fetches from. It was 0
		 * -- physical address 0 -- for both stages. See the b343 note
		 * above SP_VS_CTRL_REG0.
		 */
		const uint32_t v[2] = {
			0U,                                       /* OBJ_OFFSET  */
			(uint32_t)fShaderPhys,                    /* OBJ_START   */
		};
		w = op2_c3_type0(ring, w, A3XX_SP_VS_OBJ_OFFSET_REG, v, 2);
	}
	{
		const uint32_t v = A306_INSTRLEN;
		w = op2_c3_type0(ring, w, A3XX_SP_VS_LENGTH_REG, &v, 1);
	}
	{
		/*
		 * b406 -- back to INSTRBUFFERMODE BUFFER (bit 1 = 1), which is
		 * what fd3 uses for any shader under 128 instructions and what
		 * this driver has always written.
		 *
		 * b405 put this in CACHE mode to see whether the FS would take
		 * its program from the upload instead of the page. It stored
		 * 0x00ffffff -- the page program -- and fd3_program.c:486 then
		 * explained why: in BUFFER mode the program is COPIED into the
		 * SP's instruction buffer and executed from there; in CACHE
		 * mode nothing is uploaded and the SP fetches from OBJ_START.
		 * The pre-registration had the two modes the other way round,
		 * so b405's answer was fixed before it booted: both modes end
		 * up running the page program when the upload and the page
		 * hold the same bytes.
		 *
		 * The revert was not a new variable. b405 measured nothing it
		 * could have measured; the boot's only result is the meaning of
		 * the two modes, and that is now in the DST_OFF define.
		 *
		 * b408 -- THE QUESTION b405 SHOULD HAVE ASKED. BUFFER mode,
		 * SHADEROBJOFFSET 0, DST_OFF 0, and block 6 type SHADER
		 * uploaded with kIr3MovOne (0xffffffff) while the page keeps
		 * kIr3FsProbe (0x00ffffff). If BUFFER means "execute the
		 * instruction buffer", the two copies now differ and the store
		 * names which one ran. b406 and b407 both stored the PAGE
		 * program's result with a constant program in both places,
		 * which cannot separate the two, so this is the first boot
		 * that can say whether any CP_LOAD_STATE on this part has ever
		 * been executed.
		 */
		/*
		 * b556 -- the mode pair is now a function of the flip. Before
		 * it, BUFFER with CACHEINVALID clear: the value b343-b555
		 * wrote. From the flip on, CACHE + CACHEINVALID, so the SP is
		 * told the cached copy is stale on the same draw that first
		 * names page B. See op2_fs_ctrl0_mode() for why the bit that
		 * was never written is the one worth writing.
		 *
		 * THIS SITE IS NOT IN THE ARM SWEEP'S PATH -- stateProbe() is
		 * the F4b-1 probe, and the sweep's draws never reach it (its
		 * `b555 DECL page B` line has never printed). The write that
		 * b556 measured is the bind's; this one is correct for the
		 * path that does draw through here, and the verdict names only
		 * the bind.
		 */
		const uint32_t v[3] = {
			(0U << 0) | op2_fs_ctrl0_mode() | (1U << 4) |
			    (1U << 10) | (1U << 18) | (1U << 20) | (1U << 21) |
			    ((A306_INSTRLEN & 0xffU) << 24),          /* FS_CTRL0 */
			(A306_CONSTLEN & 0x3ffU) |
			    (A306_CONSTFOOTPRINT << 10) |
			    (63U << 24),                              /* FS_CTRL1 */
			/*
			 * FS constants start at A306_FS_CONST_BASE_VEC4 in
			 * on-chip constant RAM -- 128 is fd3's value, and
			 * b402 sets it to 0. See the define.
			 *
			 * b396 -- SHADEROBJOFFSET is 0 here, not 123. The FS
			 * has its own page and the program is at offset 0 of
			 * it, so the address is OBJ_START with no arithmetic
			 * in between. If the FS executes from this, then 123
			 * was never the right number (or not in 8-byte units)
			 * and the fault was ours from b343 on.
			 */
			(A306_FS_CONST_BASE_VEC4 << 16) | (0U << 25),
		};
		w = op2_c3_type0(ring, w, A3XX_SP_FS_CTRL_REG0, v, 3);
	}
	{
		/*
		 * b343: SP_FS_OBJ_START_REG. Never written before, so it was
		 * 0 -- the same fault as the VS side.
		 *
		 * b396: it points at the FS's own page now, whose offset 0 is
		 * the program, and SHADEROBJOFFSET is 0 to match. Until this
		 * boot the FS shared the VS's page with its program at +984.
		 *
		 * b555 -- AND FROM THE FLIP ONWARDS, IT POINTS AT PAGE B.
		 *
		 * This is the declaration the SP sees immediately before it
		 * executes, so it is the one that has to move: b550 measured
		 * that the fragment stage runs the program at the address this
		 * register names, and b552 measured that the same address with
		 * new bytes does not move it. A different address is the one
		 * question neither of those asked.
		 *
		 * The line is printed once, on the first draw that carries the
		 * new value, because a verdict that reads "unchanged" from a
		 * stream that never wrote page B would be a verdict about a
		 * build that was not this one.
		 *
		 * IT DOES NOT FIRE FOR THE SWEEP, and b555 proved that by not
		 * printing it: stateProbe() is the F4b-1 probe, and the arm
		 * sweep does not draw through it. The writers that matter for a
		 * DRAWING submission are op2_c3_shader_bind() and the eight
		 * slots' own re-bind. The ternary is kept because it is correct
		 * if this path ever draws; the silence is not a failure.
		 */
		const uint32_t v = (gOP2FsAltOn && gOP2FsAltPhys != 0U)
		    ? (uint32_t)gOP2FsAltPhys : (uint32_t)fShaderFsPhys;

		if (gOP2FsAltOn && gOP2FsAltPhys != 0U &&
		    gOP2FsAltLogged == 0U) {
			gOP2FsAltLogged = 1U;
			IOLog("OP2 GPU8916 F4b-2a: b555 DECL page B 0x%08x in "
			    "the drawing submission (page A is 0x%08x, arm "
			    "draws seen %u)\n", (unsigned)v,
			    (unsigned)fShaderFsPhys, (unsigned)gOP2ArmN);
			/*
			 * b556 -- the mode bits are declared in the SAME
			 * submission as the address, and said separately, so
			 * "the address moved and the mode did not" cannot be
			 * read as one thing.
			 */
			if (gOP2FsCacheInv) {
				IOLog("OP2 GPU8916 F4b-2a: b556 DECL "
				    "CACHE|CACHEINVALID in the drawing "
				    "submission (mode bits 0x%08x)\n",
				    (unsigned)op2_fs_ctrl0_mode());
			}
		}
		w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG + 1U, &v, 1);
	}
	{
		const uint32_t v = (63U << 8);                    /* no depth */
		w = op2_c3_type0(ring, w, A3XX_SP_FS_OUTPUT_REG, &v, 1);
	}
	{
		/* b544 -- the FS instruction count, the one variable this boot. */
		const uint32_t v = A306_FS_LEN_NOW;
		w = op2_c3_type0(ring, w, A3XX_SP_FS_LENGTH_REG, &v, 1);
	}
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[3], A306_S2_SP_CFG);

	/*
	 * Now the uploads, in the order freedreno uses: vertex program, then
	 * fragment program, each followed by its constant block.
	 */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS,
	    CP_STATE_TYPE_SHADER, 0, A306_INSTRLEN, kIr3CopyConst, 10);
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[4], A306_S2_VS_SHADER);

	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS,
	    CP_STATE_TYPE_CONSTANTS, 0, 8, kVsConst, 16);
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[5], A306_S2_VS_CONST);

	/*
	 * b409 -- back to kIr3FsProbe, the same bytes as the page. b408 settled
	 * that the uploaded copy is never executed (the page program ran with a
	 * different program in block 6 and BUFFER selected), so a differing
	 * copy would only re-ask a question that is now answered. One variable
	 * this boot: SPSHADERRESTART/SPCONSTFULLUPDATE are no longer asserted
	 * after the uploads.
	 */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
	    CP_STATE_TYPE_SHADER, 0, A306_INSTRLEN, kIr3FsPad2XY, 10);
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[6], A306_S2_FS_SHADER);

	/*
	 * b406 -- DST_OFF is A306_FS_CONST_DSTOFF, now 0. See the define:
	 * ir3_const.h bounds regid by the stage's own constlen, so the field
	 * is stage-relative and the SP adds CONSTOBJECTOFFSET (128 vec4)
	 * itself. 256 was dword 512 of a 16-dword window -- outside the
	 * footprint, which is why the read came back zero.
	 */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
	    CP_STATE_TYPE_CONSTANTS, A306_FS_CONST_DSTOFF, 8, kFsConst, 16);
	w = op2_c3_fence(ring, w, statusPhys, kFenceDw[7], A306_S2_FS_CONST);

	gOP2C3S.ringEnd = w;

	op2_flush_dcache((vm_offset_t)fRingVirt, A306_RB_BYTES);
	op2_barrier();

	IOLog("OP2 GPU8916 C3S: submitting %u dwords at ring[%u] "
	    "(head %u sacrificial, SP/HLSQ config via type-0, then 4x "
	    "CP_LOAD_STATE)\n",
	    w - gOP2C3S.ringStart, gOP2C3S.ringStart, A306_S2_HEAD);

	/*
	 * Re-unhalt before publishing.
	 *
	 * C2 ends by writing CP_ME_CNTL = 0 to start the ME, and its packets
	 * then run. b299/b300/b301 appended a second submission to the same
	 * ring and nothing in it executed -- while C2's fence, in the same
	 * boot and the same page, did. The cheapest explanation is that the ME
	 * is no longer running by the time the second submission is published,
	 * and the cheapest test is to read CP_ME_CNTL here and unhalt again.
	 * The control fence at dword 0 then separates "not executing" from
	 * "writing to the wrong place": if dword 0 lands too, the ME was fine
	 * and the address was the problem.
	 */
	gOP2C3S.meCntlBefore = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C3S.meStatusBefore = op2_rd(fGPU, AXXX_CP_ME_STATUS);

	/*
	 * Halt, publish, then run.
	 *
	 * C2 works because it publishes WPTR *and then* unhalts, so the ME
	 * starts with the ring already advanced. Simply bumping WPTR on a
	 * running ME did nothing in b301: RPTR reached 120 (the PFP), and no
	 * packet executed. So the second submission gets the same shape as the
	 * first -- halt, write WPTR, unhalt -- rather than a bare WPTR write.
	 *
	 * The halt bit is 28 (CP_ME_CNTL.HALT, adreno_common.xml:176); bit 29
	 * is BUSY, which is why the readback below is not a failure signal.
	 */
	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();

	op2_ring_publish(fGPU, w, "sub-a");
	IODelay(100);
	op2_barrier();

	op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();
	gOP2C3S.wptr = op2_rd(fGPU, AXXX_CP_RB_WPTR);

	/*
	 * Wait on the last fence, then read every word. In-order execution
	 * means the last landing implies the rest, but reading all eight is
	 * what turns that into a measurement -- and if execution stopped
	 * early, the pattern of hits names the group.
	 */
	for (uint32_t i = 0; i < 400; i++) {
		op2_flush_dcache((vm_offset_t)fStatusVirt, 64);
		if (st32[kFenceDw[A306_S2_FENCES - 1]] == A306_S2_FS_CONST) {
			break;
		}
		IODelay(1000);
	}

	gOP2C3S.landed = 0;
	for (uint32_t i = 0; i < A306_S2_FENCES; i++) {
		gOP2C3S.fences[i] = st32[kFenceDw[i]];
		if (gOP2C3S.fences[i] == A306_S2_BASE + 1U + i) {
			gOP2C3S.landed++;
		}
	}

	gOP2C3S.rptr = op2_rd(fGPU, AXXX_CP_RB_RPTR);
	gOP2C3S.meCntlAfter = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C3S.meStatusAfter = op2_rd(fGPU, AXXX_CP_ME_STATUS);
	gOP2C3S.rbStatus = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2C3S.hwFault = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2C3S.intStatus = op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS);
	gOP2C3S.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	IOLog("OP2 GPU8916 C3S: fences %u/%u alive=0x%08x hlsqctl=0x%08x "
	    "vsfs=0x%08x spcfg=0x%08x\n",
	    gOP2C3S.landed, A306_S2_FENCES, gOP2C3S.fences[0],
	    gOP2C3S.fences[1], gOP2C3S.fences[2], gOP2C3S.fences[3]);
	/*
	 * The page's first cache line, raw. b305 had two fences there read back
	 * as the fill while later ones landed, so whatever occupies these words
	 * is worth seeing rather than inferring.
	 */
	IOLog("OP2 GPU8916 C3S: status[0..7]=%08x %08x %08x %08x %08x %08x "
	    "%08x %08x\n",
	    st32[0], st32[1], st32[2], st32[3], st32[4], st32[5], st32[6],
	    st32[7]);
	IOLog("OP2 GPU8916 C3S: fences vssh=0x%08x vsc=0x%08x fssh=0x%08x "
	    "fsc=0x%08x\n",
	    gOP2C3S.fences[4], gOP2C3S.fences[5], gOP2C3S.fences[6],
	    gOP2C3S.fences[7]);
	IOLog("OP2 GPU8916 C3S: ME_CNTL 0x%08x -> 0x%08x ME_STATUS 0x%08x -> "
	    "0x%08x RPTR=%u WPTR=%u RBBM=0x%08x HW_FAULT=0x%08x INT0=0x%08x "
	    "AHB_ERR=0x%08x\n",
	    gOP2C3S.meCntlBefore, gOP2C3S.meCntlAfter, gOP2C3S.meStatusBefore,
	    gOP2C3S.meStatusAfter, gOP2C3S.rptr, gOP2C3S.wptr,
	    gOP2C3S.rbStatus, gOP2C3S.hwFault, gOP2C3S.intStatus,
	    gOP2C3S.ahbError);
	/*
	 * b308's discriminator, in one line: if the rewind took (after == 0)
	 * and fence 0 still did not land, the CP is dropping packets, not
	 * starting late. If the rewind did not take, `before` is the offset the
	 * stream used to be shifted by and everything from b305 on is explained.
	 */
	IOLog("OP2 GPU8916 C3S: rewind %u -> %u, fence0=%s\n",
	    gOP2C3S.rptrBeforeRewind, gOP2C3S.rptrAfterRewind,
	    (gOP2C3S.fences[0] == A306_S2_BASE + 1U) ? "landed" : "lost");

	if (gOP2C3S.landed == A306_S2_FENCES) {
		IOLog("OP2 GPU8916 C3S: the whole chain retired - CP type-0 "
		    "reaches the pipe window AND HLSQ accepts CP_LOAD_STATE\n");
	} else {
		IOLog("OP2 GPU8916 C3S: stopped after %u fences - the first "
		    "missing one names the group\n", gOP2C3S.landed);
	}

	return gOP2C3S.landed == A306_S2_FENCES;
}

/* =========================================================================
 * C3 step 2c -- the minimal draw state
 *
 * 2b proved the two mechanisms a draw needs: CP type-0 writes reach the PIPE
 * window, and HLSQ accepts CP_LOAD_STATE. 2c programs the *state* those
 * mechanisms will be used to program, in four groups, each closed by its own
 * fence so the last landed fence names the group that stopped the CP.
 *
 * Deliberately no draw yet, and deliberately no render target: 2c answers
 * "does the 3D register file accept a draw configuration", and a target would
 * add RB_MRT[0].BUF_BASE, whose shift is the one field not yet settled (see
 * docs/08). Everything here is a value that cannot fault if it is merely
 * wrong -- tests off, blend off, one sample, no fetches.
 *
 * The values are freedreno's for a point with no vertex buffer, reduced to
 * what a first pixel needs. Where a field's encoding is not yet pinned the
 * value is 0 and the comment says so, rather than guessing a bitfield: 2c is
 * about acceptance, and 2d/2e will correct the encodings that a pixel cares
 * about.
 * ========================================================================= */
#define A306_D2_BASE            0xc3d20000U
#define A306_D2_G1              (A306_D2_BASE + 1U)   /* GRAS/VSC      */
#define A306_D2_G2              (A306_D2_BASE + 2U)   /* RB            */
#define A306_D2_G3              (A306_D2_BASE + 3U)   /* PC/VFD        */
#define A306_D2_G4              (A306_D2_BASE + 4U)   /* VPC/SP        */
#define A306_D2_FENCES          4U
/* Fence words 32..35: clear of C3S's 16..23 so both stay readable. */
static const uint32_t kDrawFenceDw[A306_D2_FENCES] = { 32, 33, 34, 35 };

/*
 * b536 -- the bind-only submission's own four fence words, 36..39.
 *
 * Clear of C3S's 16..23 and of the draw's 32..35, in both directions: a bind
 * that wedges must not be able to overwrite the draw's evidence, and a draw
 * that lands must not make a wedged bind look retired. The status page is 384
 * dwords, so this is free space.
 */
#define A306_D5_BIND_DW         36U
#define A306_D5_BIND_VAL        0x60000000U

#define A306_D2_FENCE_ALL       0x0000ffffU   /* "every group ran" */

/*
 * RB_MSAA_CONTROL (0x20c2) -- the field this driver never wrote, and the last
 * silent-discard candidate in the render backend.
 *
 * a3xx.xml: DISABLE pos 10, SAMPLES 12:15, SAMPLE_MASK **16:31**. This file
 * wrote 0 here since 2c, under the comment "one sample" -- and 0 in
 * SAMPLE_MASK masks out every sample. A fragment with no covered sample is
 * discarded by the RB without a fault, the draw retires, and the target is
 * untouched: the exact signature of every boot in this project.
 *
 * fd3 never writes 0 here. Both places it touches the register send
 * DISABLE | SAMPLES(MSAA_ONE) | SAMPLE_MASK(0xffff):
 *
 *   fd3_emit.c:871   fd3_emit_restore()   (once per batch)
 *   fd3_gmem.c:220   the gmem path
 *
 * 0xffff0400 is that value: bit 10 (MSAA disabled), samples 0 (one sample),
 * mask 0xffff (every sample covered).
 */
#define A306_RB_MSAA_ONCE       ((1U << 10) | (0xffffU << 16))

struct op2_c3_draw {
	bool     ran;
	uint32_t landed;
	uint32_t fences[A306_D2_FENCES];
	uint32_t rptr, wptr;
	uint32_t meCntl;
	uint32_t rbStatus;
	uint32_t hwFault, intStatus, ahbError;
} gOP2C3D;

bool
OP2GPU8916::drawState(void)
{
	gOP2C3D.ran = true;

	/*
	 * 2c sits on top of 2b: if the upload chain did not retire, the state
	 * path is not ready and a failure here would be blamed on the draw
	 * registers. Say so instead of producing a null result.
	 */
	if (gOP2C3S.landed != A306_S2_FENCES) {
		IOLog("OP2 GPU8916 C3D: 2b landed %u/%u fences - not programming "
		    "draw state\n", gOP2C3S.landed, A306_S2_FENCES);
		return false;
	}

	uint32_t *ring = (uint32_t *)fRingVirt;
	uint32_t *st32 = (uint32_t *)fStatusVirt;
	uint32_t statusPhys = (uint32_t)fStatusPhys;
	uint32_t w;

	for (uint32_t i = 0; i < 48; i++) {
		st32[i] = A306_FILL;
	}
	op2_flush_dcache((vm_offset_t)fStatusVirt, PAGE_SIZE);

	/* Rewind, exactly as 2b does: CP_RB_RPTR is read-only. */
	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	{
		uint32_t rwBefore, rwAfter, rwCntl;

		/*
		 * b463 -- NO REWIND. START WHERE THE CP IS.
		 *
		 * b462 measured what op2_gpu_rewind actually does here:
		 * `rewind 136 -> 144, cntl 0x0800000e, wptr 0`. The
		 * read-modify-write around CP_RB_RPTR_WR is honoured as a
		 * register write and ignored as a pointer write -- RPTR went
		 * 136 -> 144, i.e. it advanced, it did not reset. C3S shows
		 * the same thing (`11 -> 16`) and has all along.
		 *
		 * So the helper's name is a lie on this CP, and its
		 * `CP_RB_WPTR = 0` is the b316 hazard written down: WPTR
		 * below RPTR with the gap still holding old streams. At
		 * 4,096 that gap is (0 - 136) mod 4096 = 3,960 dwords of
		 * stale walk which happens to end on 0 and is then
		 * overwritten by the real submit -- harmless, and invisible
		 * for as long as the ring stayed 4,096. At 16,384 the same
		 * gap is 16,248 dwords and the CP ends up at RPTR=16,416,
		 * past the end of the ring, BUSY, with no fence landed
		 * (b461).
		 *
		 * b463 TRIED THAT FIX AND IT DOES NOT WORK EITHER. Starting
		 * the stream at RPTR made the arithmetic exactly right --
		 * `start 136`, `RPTR=229 WPTR=229`, i.e. the CP walked
		 * precisely the 93 dwords -- and the draw still landed 0/4
		 * with AHB_ERR moved from its resting 0x9c to 0x33100940.
		 * So this stream depends on being at ring[0] for a reason
		 * the probe does not state, and moving it is not a one-line
		 * change.
		 *
		 * Hence: the rewind call is restored and the ring stays at
		 * 4,096. This path works by modulo luck and that luck is
		 * part of the boot; the ring size cannot grow until this
		 * placement is reworked properly. See the b463 record.
		 */
		rwBefore = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		(void)op2_gpu_rewind(fGPU);
		rwAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		rwCntl = op2_rd(fGPU, AXXX_CP_RB_CNTL);
		/*
		 * b462 -- WHAT THE REWIND ACTUALLY DID.
		 *
		 * b461 moved the ring to 16,384 dwords and this submission --
		 * the first in the boot that rewinds and then writes a fresh
		 * stream at ring[0] -- left the CP BUSY with RPTR=16,416,
		 * 32 dwords PAST the end of the ring, and no fence landed.
		 * C2's scratch test and C3S's 8/8 fences both pass at
		 * 16,384, so the ring is not broken; this path is.
		 *
		 * C3S prints the same pair and shows the rewind landing on
		 * 16 rather than 0 -- the CP consumes the sacrificial head.
		 * So the value here is not assumed: if it is not small, the
		 * rewind did not latch and the 93-dword delta the submit
		 * relies on was never the delta the CP used. If it IS small,
		 * the rewind worked and the CP walked 16,416 dwords from a
		 * start it should have stopped at, which is a different bug
		 * and a different fix.
		 */
		IOLog("OP2 GPU8916 C3D: rewind %u -> %u, cntl 0x%08x, "
		    "wptr %u\n", rwBefore, rwAfter, rwCntl,
		    op2_rd(fGPU, AXXX_CP_RB_WPTR));
	}

	/*
	 * The template b313 proved: 16 sacrificial dwords (the line a rewind
	 * loses) and then a type-0 primer, because the first packet the CP
	 * executes after a rewind must be a type-0 register write.
	 *
	 * b463 tried writing the stream at RPTR instead of ring[0] and it did
	 * not work; see the note above. The head stays and the stream stays at
	 * ring[0], which is the layout every boot in this project has measured.
	 */
	w = 0;
	{
		uint32_t i;
		const uint32_t zero = 0;

		for (i = 0; i < 3; i++) {
			w = op2_c3_fence(ring, w, statusPhys,
			    A306_S2_SCRATCH_DW, 0U);
		}
		{
			const uint32_t v[4] = {
				A306_HLSQ0_KICK, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
		}
		{
			const uint32_t v[2] = {
				(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
				(A306_CONSTLEN & 0x3ffU) |
				    (A306_FS_CONST_BASE_VEC4 << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, v, 2);
		}
		w = op2_c3_type0(ring, w, A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
	}

	/* G1 -- geometry: clip, viewport, scissor, no polygon offset. */
	{
		const uint32_t clip = 0U;                 /* no user planes    */
		/*
		 * 64x64 target, y flipped the way GL wants it. Floats, because
		 * GRAS_CL_VPORT_* is a float register (a3xx.xml).
		 */
		const uint32_t vp[6] = {
			0x42000000U,   /* XOFFSET 32.0f */
			0x42000000U,   /* XSCALE  32.0f */
			0x42000000U,   /* YOFFSET 32.0f */
			0xc2000000U,   /* YSCALE  -32.0f */
			0x3f000000U,   /* ZOFFSET 0.5f  */
			0x3f000000U,   /* ZSCALE  0.5f  */
		};
		const uint32_t scissor[2] = { 0U, 0x003f003fU };  /* 0,0..63,63 */
		const uint32_t sc = 0U;                   /* no discard        */
		const uint32_t su = 0U;                   /* offset off        */

		w = op2_c3_type0(ring, w, 0x2040U, &clip, 1);
		w = op2_c3_type0(ring, w, 0x2048U, vp, 6);
		w = op2_c3_type0(ring, w, 0x2079U, scissor, 2);
		w = op2_c3_type0(ring, w, 0x2072U, &sc, 1);
		w = op2_c3_type0(ring, w, 0x2070U, &su, 1);
	}
	w = op2_c3_fence(ring, w, statusPhys, kDrawFenceDw[0], A306_D2_G1);

	/* G2 -- render backend: no GMEM, one sample, no depth, no blend. */
	{
		/*
		 * ENABLE_GMEM (bit 13) clear means BUF_BASE is a system memory
		 * address, which is what removes binning and the resolve pass
		 * from the first draw. ALPHA_TEST_FUNC stays NEVER (0).
		 */
		const uint32_t rc = 0U;
		/*
		 * b342: was 0, which is SAMPLE_MASK 0 -- every sample
		 * masked out. See A306_RB_MSAA_ONCE.
		 */
		const uint32_t msaa = A306_RB_MSAA_ONCE;
		const uint32_t mrtc = 0x0f000000U;        /* COMPONENT_ENABLE  */
		const uint32_t blend = 0U;
		const uint32_t depth = 0U;                /* test off          */
		const uint32_t stencil = 0U;              /* test off          */
		const uint32_t woff = 0U;
		const uint32_t zclamp[2] = { 0U, 0x3f800000U };  /* 0 .. 1.0f  */
		const uint32_t bref[4] = { 0U, 0U, 0U, 0U };

		w = op2_c3_type0(ring, w, 0x20c1U, &rc, 1);
		w = op2_c3_type0(ring, w, 0x20c2U, &msaa, 1);
		w = op2_c3_type0(ring, w, 0x20c4U, &mrtc, 1);   /* MRT0.CONTROL */
		w = op2_c3_type0(ring, w, 0x20c7U, &blend, 1);  /* MRT0.BLEND   */
		w = op2_c3_type0(ring, w, 0x2100U, &depth, 1);
		w = op2_c3_type0(ring, w, 0x2104U, &stencil, 1);
		w = op2_c3_type0(ring, w, 0x210eU, &woff, 1);
		w = op2_c3_type0(ring, w, 0x2114U, zclamp, 2);
		w = op2_c3_type0(ring, w, 0x20e4U, bref, 4);
	}
	w = op2_c3_fence(ring, w, statusPhys, kDrawFenceDw[1], A306_D2_G2);

	/* G3 -- primitive assembly and the vertex fetch block (no fetches). */
	{
		const uint32_t reuse = 0x0000000bU;       /* fd3_draw.c        */
		/*
		 * PRIMTYPE uses the same enum as the PM4 VGT_DRAW_INITIATOR,
		 * so 9 is POINTLIST; 2d sends the same number in the packet.
		 */
		const uint32_t prim = 9U;
		const uint32_t restart = 0xffffffffU;
		const uint32_t vfd = 0U;                  /* no fetches        */
		const uint32_t bounds[4] = { 0U, 0U, 0U, 0U };  /* min,max,inst,off */

		w = op2_c3_type0(ring, w, 0x21eaU, &reuse, 1);
		w = op2_c3_type0(ring, w, 0x21ecU, &prim, 1);
		w = op2_c3_type0(ring, w, 0x21edU, &restart, 1);
		w = op2_c3_type0(ring, w, 0x2240U, &vfd, 1);
		w = op2_c3_type0(ring, w, 0x2242U, bounds, 4);
	}
	w = op2_c3_fence(ring, w, statusPhys, kDrawFenceDw[2], A306_D2_G3);

	/* G4 -- varyings and the shader's private memory windows. */
	{
		const uint32_t cyl[2] = { 0U, 0U };
		const uint32_t pvt[3] = { 0U, 0U, 0U };

		w = op2_c3_type0(ring, w, 0x228aU, cyl, 2);
		w = op2_c3_type0(ring, w, 0x22d6U, pvt, 3);   /* SP_VS_PVT_MEM */
		w = op2_c3_type0(ring, w, 0x22e4U, pvt, 3);   /* SP_FS_PVT_MEM */
	}
	/*
	 * b412 RESULT: THE DRAW WEDGED. drawState() itself landed 4/4 -- so
	 * the CP walked the packet below and the G4 fence proves it -- and
	 * then the wide draw, one submission later, came back `fences 2/4`
	 * with the sample counter never written and the target untouched at
	 * 0xa5a5a5a5.
	 *
	 * The draw's ring start is derived, not fixed (98 -> 117 that boot), so
	 * this is not an offset assumption. It is the same signature as b403
	 * (a CP_LOAD_STATE 18 dwords before CP_DRAW_INDX) and b367 (two
	 * scratch writes ahead of the draw): ONE extra packet anywhere between
	 * the state writes and the draw loses the draw. Three boots, three
	 * different packet types, the same result -- so the packet is not the
	 * problem, and neither is the pipe: something in how this driver
	 * positions or submits the draw stream is.
	 *
	 * The packet is therefore REMOVED. It is not a field question and no
	 * constant value can be read out of a boot that produces no fragments.
	 * The next question about it is structural -- what the draw stream
	 * assumes about its own position -- and it needs the CP's own view of
	 * the ring (rptr/wptr across the submission boundary), not another
	 * constant.
	 *
	 * The position it occupied -- inside drawState(), after the
	 * HLSQ_CONTROL_0 write carrying SPSHADERRESTART, a whole submission
	 * ahead of the draw -- was the last untried one and it is now measured.
	 */
#if 0
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
	    CP_STATE_TYPE_CONSTANTS, A306_FS_CONST_DSTOFF, 8, kFsConst, 16);
#endif

	w = op2_c3_fence(ring, w, statusPhys, kDrawFenceDw[3], A306_D2_G4);

	op2_flush_dcache((vm_offset_t)fRingVirt, A306_RB_BYTES);
	op2_barrier();

	IOLog("OP2 GPU8916 C3D: submitting %u dwords (2c state, 4 groups)\n",
	    w);

	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_ring_publish(fGPU, w, "sub-b");
	IODelay(100);
	op2_barrier();
	op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();

	for (uint32_t i = 0; i < 300; i++) {
		op2_flush_dcache((vm_offset_t)fStatusVirt, 256);
		if (st32[kDrawFenceDw[A306_D2_FENCES - 1]] == A306_D2_G4) {
			break;
		}
		IODelay(1000);
	}

	gOP2C3D.landed = 0;
	for (uint32_t i = 0; i < A306_D2_FENCES; i++) {
		gOP2C3D.fences[i] = st32[kDrawFenceDw[i]];
		if (gOP2C3D.fences[i] == A306_D2_BASE + 1U + i) {
			gOP2C3D.landed++;
		}
	}
	gOP2C3D.rptr = op2_rd(fGPU, AXXX_CP_RB_RPTR);
	gOP2C3D.wptr = op2_rd(fGPU, AXXX_CP_RB_WPTR);
	gOP2C3D.meCntl = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C3D.rbStatus = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2C3D.hwFault = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2C3D.intStatus = op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS);
	gOP2C3D.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	IOLog("OP2 GPU8916 C3D: groups %u/%u gras=0x%08x rb=0x%08x pc=0x%08x "
	    "vpc=0x%08x\n",
	    gOP2C3D.landed, A306_D2_FENCES, gOP2C3D.fences[0],
	    gOP2C3D.fences[1], gOP2C3D.fences[2], gOP2C3D.fences[3]);
	IOLog("OP2 GPU8916 C3D: RPTR=%u WPTR=%u ME_CNTL=0x%08x RBBM=0x%08x "
	    "HW_FAULT=0x%08x INT0=0x%08x AHB_ERR=0x%08x\n",
	    gOP2C3D.rptr, gOP2C3D.wptr, gOP2C3D.meCntl, gOP2C3D.rbStatus,
	    gOP2C3D.hwFault, gOP2C3D.intStatus, gOP2C3D.ahbError);

	if (gOP2C3D.landed == A306_D2_FENCES) {
		IOLog("OP2 GPU8916 C3D: the 3D register file accepts a draw "
		    "configuration - VSC/GRAS, RB, PC/VFD and VPC/SP all took "
		    "their state through CP type-0\n");
	} else {
		IOLog("OP2 GPU8916 C3D: stopped after %u of 4 groups - the first "
		    "missing fence names the block\n", gOP2C3D.landed);
	}

	return gOP2C3D.landed == A306_D2_FENCES;
}

/* =========================================================================
 * C3 step 2d -- the first draw
 *
 * 2c proved the register file accepts a draw configuration. Fences cannot
 * answer the next question, because a fence is a CP_MEM_WRITE: it says the CP
 * executed the packet, not that the 3D pipe did anything with it. 2d asks the
 * pipe to *produce* something and then looks for it in memory.
 *
 * The whole design is one sentence: render into system memory, and search for
 * the pixel rather than assert where it must be.
 *
 * - Bypass. RB_MODE_CONTROL.GMEM_BYPASS (bit 7) plus RB_RENDER_CONTROL with
 *   ENABLE_GMEM clear means BUF_BASE is a system address. No binning pass, no
 *   bin data, no VSC, no resolve -- the first draw is the only draw, and the
 *   buffer the GPU writes is the buffer we read.
 *
 * - A target bigger than the target. RB_MRT[0].BUF_BASE is the one encoding
 *   the XML does not settle: the bitfield is low=4 high=31 shr=5, and the
 *   generator turns that into pack() = (addr >> 5) << 4, i.e. addr/2 -- but
 *   freedreno's linear path writes the same register with a plain relocation
 *   (OUT_RELOC(ring, rsc->bo, offset, 0, -1), fd3_gmem.c:131), which is the raw
 *   address. The two differ by a factor of two, and either writes a plausible
 *   address. So: allocate 64 KiB, pre-fill all of it with a pattern, and scan
 *   all of it afterwards. Wherever the pixel lands says which encoding the
 *   silicon used -- the address is measured, not assumed.
 *
 * - A colour that cannot be a coincidence. The fragment shader writes
 *   (1,0,0,1); with R8G8B8A8_UNORM and COLOR_SWAP=WZYX that is the dword
 *   0xff0000ff. Against a 0xa5a5a5a5 fill, "the GPU wrote red" and "the fill
 *   was already there" cannot be confused, and "wrote 0" cannot either.
 *
 * - Two fences around the draw. The one before it proves the state writes
 *   retired; the one after it separates "the draw wedged the pipe" from "the
 *   draw ran and produced nothing", which are different bugs with different
 *   fixes.
 *
 * The draw itself is the packet freedreno emits for a3xx -- CP_DRAW_INDX with
 * three payload dwords (fd_draw, freedreno_draw.h:92) and the initiator word
 * built by DRAW() (freedreno_util.h:239), whose bit 14 (PRE_DRAW_INITIATOR_
 * ENABLE) is set unconditionally and is not in the XML bitset. That bit is why
 * this constant is 0x4089 and not the 0x0089 the register description implies.
 * ========================================================================= */

#define A306_D3_BASE            0xc3d30000U
#define A306_D3_G1              (A306_D3_BASE + 1U)  /* RB mode + target */
#define A306_D3_G2              (A306_D3_BASE + 2U)  /* FS out + point   */
#define A306_D3_G3              (A306_D3_BASE + 3U)  /* before the draw  */
#define A306_D3_G4              (A306_D3_BASE + 4U)  /* after  the draw  */
#define A306_D3_FENCES          4U
/* Fence words 40..43: clear of C3S's 16..23 and C3D's 32..35. */
static const uint32_t kPointFenceDw[A306_D3_FENCES] = { 40, 41, 42, 43 };

#define A306_TGT_W              64U
#define A306_TGT_H              64U
#define A306_TGT_PITCH          256U     /* 64 px * 4 B, and pitch is bytes */
#define A306_TGT_ALLOC          65536U   /* what we fill, and what we scan  */
#define A306_TGT_PATTERN        0xa5a5a5a5U
#define A306_TGT_RED            0xff0000ffU  /* R8G8B8A8, WZYX, (1,0,0,1) */
/*
 * Where a 64x64 target puts the centre of clip space: viewport scale/offset of
 * 32 maps NDC 0 to 32, so row 32, column 32, pitch 64 dwords. Only used to
 * explain a hit; the scan does not depend on it being right.
 */
#define A306_TGT_CENTRE_DW      (32U * (A306_TGT_PITCH / 4U) + 32U)

/*
 * =========================================================================
 * b424 -- TRACK A: THE PANEL AS THE RENDER TARGET.
 * =========================================================================
 *
 * Every draw this project has ever submitted rendered into a buffer of its
 * own. The panel has never been the target, so the one question a screen
 * cannot answer from the inside is still open: does the RB's write path reach
 * the memory the display pipe is scanning?
 *
 * These are the values that memory is described by, and they are not guesses:
 * they are the ones OP2Framebuffer::start() wrote into the MDP5 pipe when it
 * found LK's framebuffer --
 *
 *     OP2 FB: msm8916 scanout ON 480x854 stride=1920 at 0x83200000
 *     OP2 FB: fPixels=0xfffffff003629000 fPhys=0x83200000
 *
 * so 0x83200000 is LK's framebuffer, the pipe's SRC0 is that address, and
 * stride 1920 = 480 px * 4 B is the pitch the pipe reads with. Rendering to
 * the same address with the same pitch and the same dimensions is the only
 * configuration in which "the panel changed" and "the RB wrote" are the same
 * statement.
 *
 * The buffer is deliberately NOT pattern-filled. It holds the bootloader's
 * image, which is the baseline: the measurement is a count of dwords equal to
 * the colour the fragment shader produces, taken before the draw and after
 * it, over the whole 1.6 MB. A count that goes from ~0 to ~410,000 is a solid
 * fill and cannot be produced by anything except the draw.
 */
#define A306_PANEL_PHYS         0x83200000U
#define A306_PANEL_W            480U
#define A306_PANEL_H            854U
#define A306_PANEL_PITCH        1920U    /* 480 px * 4 B, and pitch is bytes */
#define A306_PANEL_BYTES        (A306_PANEL_PITCH * A306_PANEL_H)
#define A306_PANEL_DW           (A306_PANEL_BYTES / 4U)

/*
 * The colour the fragment shader stores, measured rather than predicted:
 * b421 read 0x80bfffff out of the 64x64 target, and b424 read it again at
 * every one of the panel's 409,920 dwords.
 *
 * b425 changes it to 0xffffffff by setting c0.z and c1.x to 1.0, so the FS
 * produces (1,1,1,1) -- pure white, fully opaque. The b424 value is kept
 * here in the comment because it is the one that proved the path: 0x80bfffff
 * as BGRA is R191 G255 B255, exactly the "lighter tint of green/blue" the
 * panel showed.
 */
#define A306_PANEL_FILL         0xffffffffU
/*
 * Fences 88..91. Clear of the steps' 48..59, the confirmation's 60..63, the
 * canary's 72, the page draw's 73..76, the calibration's 80..83 and the
 * sample counters at 384..399.
 */
#define A306_D4_PANEL_FENCE_DW  88U

/*
 * b434 -- the second submission's own four fences, at 104..107.
 *
 * A second submission needs its own words, not because the first one's are
 * still being read but because reusing them would make the two streams
 * indistinguishable: a fence value of 0xc3d40191 in dword 88 says "a stream
 * with fence base 400 retired here", and if both streams wrote it the boot
 * could not tell one landing from two. Distinct slots and distinct values
 * make "4/4" mean the second stream and nothing else.
 *
 * 104 is clear of everything the comment above lists, and of the 96..99 the
 * drain probe uses in the branch below the panel probe (which returns before
 * reaching it, so the two never coexist -- but a slot that is only free
 * because of a return is a slot that will be reused by accident later).
 */
#define A306_D4_PANEL_FENCE2_DW 104U
#define A306_D4_PANEL_FENCE2_V  (A306_D4_BASE + 500U)

/*
 * b424 -- the target's geometry, as data instead of four independent macros.
 *
 * The stream below has to describe a target in five places (FBDIM, BUF_INFO's
 * pitch, RENDER_CONTROL's BIN_WIDTH, and both scissors) and until this boot
 * every one of them was a compile-time constant for 64x64. Retargeting to the
 * panel would otherwise mean editing five macros that the ladder, the wide
 * scan, the row dump and A306_TGT_CENTRE_DW all also read -- i.e. changing the
 * control to measure the subject.
 *
 * So the geometry moves into a struct and the stream computes the five fields
 * from it. kGeom64 reproduces the old constants bit for bit:
 *
 *   FBDIM     0x40 | 0x40 << 14            = 0x00100040  (A306_D4_FBDIM)
 *   BUF_INFO  8 | (256 >> 5) << 17         = 0x00100008  (A306_MRT0_BUF_INFO)
 *   BIN_WIDTH ((64 >> 5) & 0xff) << 4      = 0x00000020  (A306_D4_BIN_WIDTH)
 *   SCISSOR   63 | 63 << 16                = 0x003f003f  (both scissors)
 *
 * which is not asserted by argument: b424 logs all four on entry, so the
 * 64x64 path is proved unchanged by a value in the log rather than by the
 * reasoning above. If those four numbers ever stop matching, the indirection
 * is what broke and the boot says so before it draws.
 */
struct op2_c3_geom {
	uint32_t w;
	uint32_t h;
	uint32_t pitch;         /* bytes per row */
};

static const op2_c3_geom kGeom64    = { A306_TGT_W,     A306_TGT_H,
					A306_TGT_PITCH };
static const op2_c3_geom kGeomPanel = { A306_PANEL_W,   A306_PANEL_H,
					A306_PANEL_PITCH };
/* Which target the next submission describes. Reset to 64x64 after any use. */
static const op2_c3_geom *gOP2C3Geom = &kGeom64;

/*
 * b511 -- the geometry of whatever is actually being drawn into, filled in
 * by drawSurface() from the surface's own width/height/bytesPerRow and
 * pointed at for the length of that submission. It is a separate object
 * rather than a mutated kGeom64 because kGeom64 is the control draw's
 * target and the two submissions must not be able to disagree about it.
 */
static op2_c3_geom gOP2DrawGeom;

/*
 * b448 -- a scissor override for one submission, 0 meaning "the whole target".
 *
 * Every draw this driver has ever issued carried a scissor covering the entire
 * target, so the field has only ever held ONE value -- which by this project's
 * own rule means it is unexercised. b447 measured a full-screen fill at 22 ms
 * and 18 M/s, and the driver at 281 us per submission, so the only way a UI
 * gets a usable frame rate is by touching less than the whole panel. That
 * needs the scissor to actually clip, and nobody has asked it to.
 *
 * The bottom-right corner is what moves; the top-left stays (0,0). That is
 * enough for a dirty rect anchored at the origin, and it keeps the experiment
 * to one variable: the SIZE of the region, not its position.
 */
static uint32_t gOP2C3ScissorW = 0U;
static uint32_t gOP2C3ScissorH = 0U;
/*
 * b570 -- the scissor's X ORIGIN, which until now was the literal 0 in the TL
 * register. A clip is a rectangle, and this driver has only ever written the
 * left-anchored ones, so "the left half" was expressible and "the right half"
 * was not. b570 needs the right half: if draw 1 keeps ONLY x >= 32, the left
 * half of the box is left holding the pre-fill, and draw 2's success is then
 * readable as a THIRD colour rather than as "the same colour as draw 1".
 */
static uint32_t gOP2C3ScissorX = 0U;

/*
 * RB_MODE_CONTROL (0x20c0): GMEM_BYPASS, RENDER_MODE = RB_RENDERING_PASS(0),
 * MRT = 0 (one render target), MARB_CACHE_SPLIT_MODE. fd3_gmem.c:918 sets the
 * same three fields for its rendering pass; bit 7 is ours.
 */
#define A306_RB_MODE_BYPASS     ((1U << 7) | (0U << 8) | (0U << 12) | \
				    (1U << 15))
/*
 * RB_MRT[0].BUF_INFO: COLOR_FORMAT 8 = RB_R8G8B8A8_UNORM, COLOR_TILE_MODE 0 =
 * LINEAR, COLOR_SWAP 0 = WZYX (what fd3_pipe2swap returns for R8G8B8A8), and
 * COLOR_BUF_PITCH = pitch >> 5 at bit 17 (shr=5 in the XML, so 256 becomes 8).
 */
/*
 * b346 -- RB_RENDER_CONTROL.BIN_WIDTH, the one field in this block that fd3
 * sets for a system-memory target and this driver left at zero.
 *
 * fd3's sysmem path ends with (fd3_gmem.c:771)
 *
 *     patch_rbrc(batch, A3XX_RB_RENDER_CONTROL_BIN_WIDTH(pitch));
 *
 * where `pitch` is fd_resource_pitch(...) / layout.cpp (fd3_gmem.c:739) --
 * bytes divided by bytes-per-pixel, i.e. a width in PIXELS, not bytes. Note
 * the contrast with RB_MRT_BUF_INFO.COLOR_BUF_PITCH, which takes the byte
 * pitch: the two fields are in different units and both are packed >>5.
 *
 * The point path wrote 0 here. The page draw already wrote 0x20, which is
 * the right value for a 64-pixel-wide target -- so this alone cannot be the
 * whole fault (the page draw sent it and still wrote nothing), but 0 is
 * wrong on its face and the two paths disagreeing is a defect either way.
 */
#define A306_RBRC_BIN_WIDTH     ((((A306_TGT_PITCH) / 4U) >> 5) << 4)
/*
 * b346 -- how many points the one draw asks for.
 *
 * The instrument below samples RBBM_STATUS from the CPU while the fence is
 * outstanding. A single point retires in microseconds and would be missed
 * every time -- a probe whose failure mode matches its success mode, which
 * this project has already paid for twice. The count keeps the pipe busy long
 * enough to be seen, and since every vertex is the same point it cannot
 * change where the pixel lands.
 *
 * b372 -- 65,536 -> 1,024. Not a retreat: the count is now the experiment.
 *
 * b368 established both ends of the range with the same code on the same
 * boot. One point retires 4/4. 65,536 points does not: F2 lands (the CP
 * accepted CP_DRAW_INDX), F3 behind CP_EVENT_WRITE(CACHE_FLUSH) never does
 * over 300 ms, rptr reaches the end of the stream, me=0 and fault=0 -- the
 * CP parked at a barrier waiting for a pipe that never drains. So "the pipe
 * runs" and "the pipe never finishes" are both true, and the only thing
 * separating them is how much work was queued.
 *
 * That makes the vertex count the cheapest measurement left: if 1,024 also
 * hangs, the pipe cannot complete *any* multi-primitive batch and the fault
 * is a drain/ordering one. If 1,024 retires and 65,536 does not, the pipe
 * does drain and the fault is a limit -- depth, a counter, or the point-size
 * expansion overflowing something. Either answer is new and both are one
 * boot.
 *
 * 65,536 was also what turned this image into a visible loop: the wedge is
 * reached *before* the boot finishes, so every cycle died early instead of
 * reaching the root-media wait. See the guard below -- the count is why the
 * pipe wedges, the guard is why a wedge can no longer cascade.
 */
#define A306_D4_MANY_POINTS     1024U
/*
 * b391 -- the point count, as a variable, because it is the only thing that
 * separates "per pixel" from "per point" at this target's size.
 *
 * b386 wrote 4,096 dwords with 1,024 points and b390 wrote none with 1. So the
 * obvious reading was "1,024 x 4 dwords = 16 bytes per point". That reading
 * has a rival that produces the identical number: a 4092-px point covers the
 * whole 64x64 target, so ONE point should write 4,096 pixels, and 1,024 points
 * overdraw the same 4,096. 64*64 = 4,096 and 1,024 * 16 B = 16,384 B = the
 * target, so both models predict 4,096 and b386 could never have told them
 * apart. b390 tried to break the tie with a single index and got a degenerate
 * draw instead (counter 0, changed 1 -- no fragments at all), which is a fact
 * about 1-index draws, not about the write.
 *
 * Halving the count does break the tie, because the two models diverge:
 *
 *   2,048 dwords (rows 0..31 only, 32..63 still fill)
 *       the write is 16 bytes PER POINT, at a stride of 16 bytes from
 *       BUF_BASE. The RB is not storing fragments, and the "colour" is a
 *       per-vertex quantity. Rows 32..63 must be untouched fill.
 *   4,096 dwords (whole target, same 32-byte period)
 *       the write is PER PIXEL and the count is irrelevant past one point.
 *       Then the whole of b386/b387/b388 is a fragment store with a wrong
 *       value, and the remaining fault is the value alone.
 *
 * A half-covered target is also the first time this project would see a
 * spatial boundary in the write, so the row dump reads row 0 AND row 40.
 */
#define A306_D4_POINTS_HALF     512U
/*
 * The point size the page draw actually writes, as one constant, because the
 * log line and the packet must never be able to disagree.
 *
 * GRAS_SU_POINT_SIZE is `fixed radix=4` (a3xx.xml:815), so 0xffc0 is 4092.0 px
 * and 0x10 would be 1.0 px. The value has been 0xffc0 since b374, which
 * reverted b373's 1.0 px deliberately: b373 measured that the draw's cost
 * scales with pixel area (`iter` 52 -> 2 for a 4092x reduction), so 1.0 px
 * throws away the write pressure every scan in this file depends on. The
 * 4092-px point is also what makes the page draw self-covering -- one point
 * paints the whole 64x64 target from anywhere inside it.
 */
/*
 * b422 -- 1.0 px, and the reason is not the fragment count.
 *
 * A 4092-px point at the vertex paints the WHOLE 64x64 target, so every
 * readback this driver has ever taken is one uniform dword and the vertex
 * position has never been observable at all. b410's counter shift hinted it
 * was not a fixed value; nothing could see it. At 1.0 px the changed dwords
 * ARE the position, which is the instrument the geometry work needs and the
 * cheapest way to get it: one define, and w does not move.
 *
 * b373 used 1.0 px and measured that the draw still produces fragments
 * (`iter` 52 -> 2) while VBIF_BUSY went 1 -> 0, so a 1-px point rasterises;
 * b374 went back to 4092 only because the wide scan wanted write pressure.
 */
#define A306_D4_POINT_SIZE_VAL  0x00000010U   /* fixed radix 4 => 1.0 px */
/*
 * b424/b427 -- the panel's point size, and why it moved twice.
 *
 * b424: 4092 px (0xffc0). The vertex was at the target's corner (b422) and
 * 4092 px from the corner is the smallest single point that covers 480x854.
 * That was the right choice for "can the RB write the panel at all" -- the
 * answer was a solid fill of all 409,920 dwords.
 *
 * b427: 256 px (0x1000). 4092 px covers the target from ANYWHERE inside it,
 * so the fill is identical whether the vertex is at the centre or the corner.
 * It cannot answer "where is the vertex", which is now the question. 256 px
 * is a 256x256 square that is either in the middle of the screen or in its
 * top-left corner, and large enough to see across a room.
 *
 * b428: 128 px (0x800). The size is not the variable any more; the COUNT is,
 * because there are now two vertices to tell apart. 128 px keeps two sprites
 * of 16,384 px each from touching at the positions in kVbVertices, so the
 * bounding box of the union is only one box if BOTH vertices were fetched.
 * The radix is 4: 128 * 16 = 2048 = 0x800, the same arithmetic that makes
 * 0xffc0 4092 px and 0x1000 256 px.
 */
#define A306_D4_POINT_SIZE_PANEL 0x00000800U
/*
 * b426 -- HOW MANY OVERSIZED POINTS IS ONE TOO MANY.
 *
 * b425 waited 8 s for `CP_WAIT_FOR_IDLE` with 512 points of 4092 px on the
 * panel and it never retired -- but the panel was already fully white when
 * the wait gave up. That is not a contradiction, and reading it as "the
 * draw finished, the wait is broken" is the trap:
 *
 *   all 512 points land on the SAME corner (b422) and each covers the whole
 *   panel, so the FIRST point fills it. "The panel is full" proves one point
 *   completed. It says nothing about the other 511.
 *
 * So the draw was still working at 8 s, and the arithmetic says why:
 *
 *   512 x 410K px = 210 M fragments
 *   210 M / 8 s    < 26 M/s, against the 81 M/s b373 measured on a private
 *                  buffer -- writing memory the display pipe is reading
 *                  concurrently is roughly 3x slower.
 *
 * 512 oversized points on a 480x854 target is 512x redundant work. The count
 * is the fragment budget and it should be the smallest value known to produce
 * fragments at all. b390 measured that ONE index produces NO fragments, so 1
 * is out; b422 measured exactly one fragment per point at 512, so the
 * mechanism is per point and 8 is comfortably above the degenerate case.
 *
 *   8 x 410K = 3.3 M fragments = ~41 ms at 81 M/s, ~125 ms at 26 M/s
 *
 * Both fit inside the 300 ms the shared helper allows, so this boot should
 * not need the extended wait at all -- and the extended wait is left in place
 * precisely so that "it did not need it" is a printed fact rather than an
 * assumption.
 *
 * b428: TWO, because two vertices is the whole question. The count is no
 * longer a budget -- 2 x 16,384 px is 65,536 fragments, a fifth of what b427
 * drew -- it is the number of vertices whose positions must come from the
 * buffer. Eight identical points could not distinguish one fetched vertex
 * from eight.
 *
 * b429: THREE, which is one triangle in a list. Not six: six would be a
 * rectangle, and a rectangle is what the point path already draws. The count
 * is now load-bearing in a different way -- an odd count is the only way to
 * say "this draw is a shape, not a sprite".
 *
 * b431: GONE as a compile-time number. The vertex count is produced by the
 * layout function (b431's bar, b432's diamond) and read back as gOP2C3Verts,
 * because a layout that changes has a count that changes with it. The index
 * bound is derived from it, so a stale constant here would clip the last
 * vertex without saying so.
 */
/*
 * b392 -- which register SP_FS_MRT[0] tells the RB to read for render target 0.
 *
 * `regid(n, c) = (n << 2) | c` (instr-a3xx.h). The fragment shader writes r0,
 * so the correct value is 0.
 *
 * b392 ran it at 4 (regid(1,0) = r1, a register nothing writes) and the store
 * changed: `changed 4097`, `outside 0`, and the target went from two fixed
 * patterns to a per-pixel spread (0000ff00, 000000ff, 0000ffff, 00000094,
 * 0000ffa2, 00000007, 00000000), period 32 dwords, rows 0 and 40 different.
 *
 * So the RB DOES read the field named here, and the register it reads is the
 * fragment colour. b392's second branch, taken by measurement. Back to 0.
 */
#define A306_D4_MRT0_REGID      0U      /* regid(0,0) = r0 */
/* Pipe-side busy bits: VBIF, TSE, RAS, RB (RBBM_STATUS 15..18). */
#define A306_RBBM_PIPE_BUSY     ((1U << 15) | (1U << 16) | \
				 (1U << 17) | (1U << 18))
/*
 * b367 -- the half of the pipe that builds the primitive.
 *
 * b346's witness OR'd bits 15..18 only. Those are VBIF/TSE/RAS/RB: the *back*
 * of the pipe. A primitive that is never assembled never reaches them, so
 * "pipe_busy_or == 0" cannot distinguish "the RB is misconfigured" from "the
 * primitive was discarded at PC or VFD" -- and the second is upstream of
 * everything b361..b366 tested.
 *
 * RBBM_STATUS carries a busy bit per block (a3xx.xml offset 0x0030):
 *
 *   19 PC_DCALL_BUSY   20 PC_VSD_BUSY   21 VFD_BUSY   22 VPC_BUSY
 *   23 UCHE_BUSY       24 SP_BUSY       25 TPL1_BUSY  26 MARB_BUSY
 *   27 VSC_BUSY        28 ARB_BUSY      29 HLSQ_BUSY  31 GPU_BUSY
 *
 * GPU_BUSY is the control for the whole instrument: a 65,536-point draw is
 * hundreds of microseconds of real work, so bit 31 must be set in at least
 * one of 400 samples taken inside it. If it is not, RBBM_STATUS is not a
 * usable witness on this part and every reading below it is withdrawn.
 */
#define A306_RBBM_FRONT_BUSY    ((1U << 19) | (1U << 20) | (1U << 21) | \
				 (1U << 22) | (1U << 24) | (1U << 29))
#define A306_RBBM_ALL_BUSY      (A306_RBBM_PIPE_BUSY | \
				 A306_RBBM_FRONT_BUSY | \
				 (1U << 23) | (1U << 25) | (1U << 26) | \
				 (1U << 27) | (1U << 28) | (1U << 31))
/* CP-side: HI, ME, PFP, NRT (RBBM_STATUS 0..2, 14). */
#define A306_RBBM_CP_BUSY       ((1U << 0) | (1U << 1) | (1U << 2) | \
				 (1U << 14))
#define A306_MRT0_BUF_INFO      (8U | (0U << 6) | (0U << 10) | \
				    (((A306_TGT_PITCH >> 5) & 0x7fffU) << 17))
/*
 * b382 -- RB_MRT[0].BUF_BASE, the field that was never packed.
 *
 * a3xx.xml: `COLOR_BUF_BASE low=4 high=31 shr=5`. The convention that file
 * uses everywhere -- and that this driver already follows for every other
 * field in this same 8-dword packet, COLOR_BUF_PITCH right above and
 * BIN_WIDTH below -- is
 *
 *     reg = (value >> shr) << low
 *
 * so the register must receive `(addr >> 5) << 4`, which is `addr >> 1` with
 * the low 4 bits dropped. This driver has written the RAW address since b340.
 *
 * The arithmetic, because "32x" was written down once (b374's note) and it is
 * wrong: the hardware reconstructs `address = field << 5`, and a raw write
 * leaves `field = addr >> 4`, so the RB writes at
 *
 *     ((addr & ~0xf) << 1)          i.e. twice the intended address,
 *
 * not 32x. For an allocation anywhere in RAM that lands outside the buffer
 * entirely -- typically outside RAM, where a bypassed SMMU silently drops the
 * transaction. No fault, no bus error, VBIF busy, and a scan of the correct
 * buffer sees `changed 0`. That is every observation from b319 to b381.
 *
 * Why the raw write looked right: fd3_gmem.c:120 reaches this register through
 * OUT_RELOCW(..., shift = -1) instead of the packing macro the binning branch
 * at :114 uses. `-1` is freedreno's "use this register's own shr/low" sentinel
 * -- which is why the only two registers in all of fd3 that get it are exactly
 * the two the XML declares shr=5 (this one and RB_COPY_DEST_BASE), while every
 * shr=0 register gets an explicit 0. SP_VS_PVT_MEM_ADDR gets an explicit 0 and
 * still works because its field is `low=5 shr=5`, where raw and packed are the
 * same number. This field is `low=4 shr=5`, where they are not.
 *
 * b359 tested the packed encoding and got silence, and that negative has been
 * load-bearing ever since. It should not be: b359 ran the two encodings as two
 * rungs in one boot, which is the exact confound this project has paid for
 * four times (b328, b337-b339, b367). b382 re-asks it as ONE submission.
 */
#define A306_BUF_BASE(a)        ((((uint32_t)(a)) >> 5) << 4)
/*
 * RB_MRT[0].CONTROL -- and the ROP code was wrong for every draw this driver
 * has ever submitted.
 *
 * b358: the field is ROP_CODE bits 8..11, and adreno_common.xml's rop enum is
 *
 *   <value name="ROP_CLEAR"         value="0"/>
 *   <value name="ROP_COPY_INVERTED" value="3"/>
 *   <value name="ROP_COPY"          value="12"/>
 *   <value name="ROP_SET"           value="15"/>
 *
 * 0 is ROP_CLEAR, not copy. fd3 uses ROP_COPY for a rendering pass
 * (fd3_gmem.c:579, fd3_emit.c:761) and ROP_CLEAR only for its clear pass
 * (fd3_gmem.c:864). So this driver has been telling the RB "ignore the
 * fragment's colour and write zero" since 2c, and the comment that stood here
 * -- "ROP_CODE 0 = copy" -- was simply wrong.
 *
 * Why it went unnoticed is the same reason everything else did: ROP_CLEAR still
 * writes, so a target that receives fragments would have shown zeros, and no
 * target has ever received a fragment. It is fixed now because b357 made the
 * vertex path measurable (65,536 vertices cost 131,229 ticks against 229 for
 * one) and the RB is the only place left for the fragment to be lost -- so
 * every field in this register has to be right before the next boot is read.
 *
 * COMPONENT_ENABLE 0xf = write RGBA.
 */
/*
 * b566 -- RB BLEND. The definitions are ABOVE op2_c3_fs_arm_tick(), because
 * the tick logs the words it writes and a macro must precede its user (b563).
 * docs/08 has carried RB_MRT[0].BLEND_CONTROL at 0x20c7 as 0 since the map was
 * written, and 0 is "no blend". The layout is a3xx.xml's RB_MRT array.
 */
/*
 * VGT_DRAW_INITIATOR: PRIM_TYPE 9 = DI_PT_POINTLIST, SOURCE_SELECT 2 =
 * DI_SRC_SEL_AUTO_INDEX, VIS_CULL 0 = ignore, INDEX_SIZE 0 = none,
 * NUM_INSTANCES 0, and PRE_DRAW_INITIATOR_ENABLE (bit 14), which DRAW() sets
 * for every draw it builds.
 */
#define A306_DI_ONE_POINT       (9U | (2U << 6) | (1U << 14))
/*
 * b429 -- the same initiator with PRIM_TYPE 4 = DI_PT_TRILIST
 * (adreno_pm4.xml's pc_di_primtype: 1 POINTLIST_PSIZE, 4 TRILIST, 8 RECTLIST,
 * 9 POINTLIST). SOURCE_SELECT 2 = AUTO_INDEX, VIS_CULL 0, bit 14
 * PRE_DRAW_INITIATOR_ENABLE -- unchanged, so PRIM_TYPE is the only field that
 * differs from every draw this driver has ever submitted. 4|2<<6|1<<14 = 0x4084.
 *
 * Worth noting what this does NOT change: PC_PRIM_VTX_CNTL is already 0x240,
 * whose bits 5..7 and 8..10 are PC_DRAW_TRIANGLES (b332), so the pipe's
 * polygon mode has said "triangles" for a hundred boots while the initiator
 * said "points". The initiator is what the rasteriser obeys -- which is why
 * points drew points and this boot is the first honest triangle.
 */
#define A306_DI_TRILIST         (4U | (2U << 6) | (1U << 14))
/*
 * b362 -- fd3's immediate-mode rectlist, the one draw in the reference that
 * needs no vertex shader, no constant file, no VFD fetch and no index buffer
 * (fd3_gmem.c:283-291, `fd3_emit_tile_mem2gmem`, the clear it uses to write
 * memory):
 *
 *     OUT_PKT3(ring, CP_DRAW_INDX_2, 5);
 *     OUT_RING(ring, 0x00000000);            viz query info
 *     OUT_RING(ring, DRAW(DI_PT_RECTLIST, DI_SRC_SEL_IMMEDIATE,
 *                         INDEX_SIZE_32_BIT, IGNORE_VISIBILITY, 0));
 *     OUT_RING(ring, 2);                     NumIndices
 *     OUT_RING(ring, 2);
 *     OUT_RING(ring, 1);
 *
 * with VFD_INDEX_MIN 0 / VFD_INDEX_MAX 2 and a 1:1 viewport under
 * GRAS_CL_CLIP_CNTL 0x003b0000 -- all of which this stream already has, apart
 * from the index bound.
 *
 * The fields, from adreno_pm4.xml:718 and :769: PRIM_TYPE 8 = DI_PT_RECTLIST,
 * SOURCE_SELECT 1 = DI_SRC_SEL_IMMEDIATE (bits 6..7), INDEX_SIZE 1 =
 * INDEX_SIZE_32_BIT (bit 11), VIS_CULL 0 = IGNORE_VISIBILITY, NUM_INSTANCES 0,
 * and bit 14 PRE_DRAW_INITIATOR_ENABLE, which DRAW() sets on every draw it
 * builds (b345 measured that on the point: 9|2<<6|1<<14 = 0x4089). So the
 * constant is 8|1<<6|1<<11|1<<14 = 0x4848.
 *
 * Why this instrument and not another register: b361 closed the last field
 * that could route a fragment away from the RB, and the timing arithmetic says
 * the rasteriser produces none -- 65,536 points of 4092 px is 268 million
 * fragments, which cannot cost the 131,229 ticks b357 measured (51x more than
 * the whole submission). The vertex shader runs; nothing downstream of it does.
 * This draw removes the vertex shader from the experiment completely, so it
 * splits "the VS/VPC position handoff is broken" from "GRAS or the RB cannot
 * produce a fragment at all" in one boot.
 */
#define A306_DI_RECTLIST_IMM    (8U | (1U << 6) | (1U << 11) | (1U << 14))
/*
 * The two rectlist runs, carried in the `numIdx` argument of
 * op2_c3_sysmem_stream, which already uses A306_D4_NO_DRAW (~0) as a "no draw"
 * sentinel. Overloading `step` instead would collide with the page draw, which
 * picks its own step from gOP2C3Y.firstPixel.
 *
 *   A306_D4_RECT_FD3   fd3's exact clear: NumIndices 2, indices 2 and 1,
 *                      VFD_INDEX_MAX 2, window scissor (0,1)-(0,1). Writes
 *                      one pixel -- dword 64 of a 64-dword-pitch target.
 *   A306_D4_RECT_FULL  the same mechanism scaled to the target: indices 64
 *                      and 64, VFD_INDEX_MAX 64, full window scissor.
 */
#define A306_D4_RECT_FD3        (~1U)
#define A306_D4_RECT_FULL       (~2U)
/*
 * b378 -- the resolve pass. Same draw as RECT_FULL (an immediate 64x64
 * rectlist, no vertex shader), but the RB is put in RB_RESOLVE_PASS and the
 * destination is RB_COPY_DEST_BASE instead of RB_MRT[0].BUF_BASE. See the
 * group before F1 for why this is the one remaining question.
 */
#define A306_D4_RESOLVE         (~3U)
/*
 * b384 -- RB_COPY_CLEAR, the only write in the RB that does not need the
 * fragment pipeline.
 *
 * b382 and b383 leave a clean split: the RB's sample counter lands (an RB
 * write to memory that works), fragments are counted, the draw retires 4/4,
 * and the colour store never fires in either sysmem bypass or resolve mode.
 * Every operation that needs the fragment pipeline to emit output fails; the
 * one that does not succeeds.
 *
 * RB_COPY_CLEAR (MODE 2, adreno_common.xml:94) clears DEST_BASE to
 * RB_CLEAR_COLOR_DW0..3 (0x20e8..0x20eb) -- the four registers immediately
 * before RB_COPY_CONTROL, which is what makes them this group's source. No
 * rasterisation, no shader, no GMEM content needed. So it separates the last
 * two possibilities in one boot:
 *
 *   the clear colour appears     the copy engine can write memory, and the
 *                                fault is exactly the fragment -> colour
 *                                stage. Next stop is GRAS/PC/SP output
 *                                routing, not the RB
 *   only the control dword       the copy engine cannot write memory either,
 *                                and "the RB can write memory" needs narrowing
 *                                -- the counter landing was something
 *                                narrower than the counter suggested
 *
 * The risk, stated before the boot: fd3 never uses RB_COPY_CLEAR, so this is
 * an fd3-untested path and a silent result is as uninformative as b378's was.
 * Mitigated by using the same RB_COPY_CONTROL group, the same immediate
 * rectlist that b362/b383 already retire 4/4, and the same CP control dword.
 */
#define A306_D4_CLEAR           (~4U)
/*
 * b379 parks the resolve. b378 ran it and the destination stayed empty, but
 * the resolve's *trigger* is unproven: fd3 reaches its copy through a full
 * program emit and a real vertex buffer, and this driver reaches it through
 * an immediate rectlist with SP_SP_CTRL_REG.RESOLVE unset. A negative from an
 * untriggered resolve says nothing about the RB, so the code stays and the
 * run is off until the trigger is worth building.
 *
 * b382 parks it again, for a better reason. fd3_emit_tile_gmem2mem
 * (fd3_gmem.c:350) writes GRAS_CL_VPORT, VFD_INDEX_MIN..OFFSET, PC_PRIM_VTX_CNTL,
 * RB_DEPTH_CONTROL(ZFUNC NEVER), RB_STENCIL_CONTROL, GRAS_SC_CONTROL
 * (RENDER_MODE = RESOLVE_PASS, RASTER_MODE 1) and a fd_wfi before the copy --
 * none of which this group writes -- and it reaches the draw with a real
 * program and a real vertex buffer, not an immediate rectlist. Setting
 * SP_SP_CTRL_REG alone was never going to be the trigger, so enabling it
 * would have bought a third untriggered negative.
 *
 * b383 ENABLES IT with all fifteen registers written in fd3's own order (see
 * the group itself). b382 also removed the last alternative: with BUF_BASE
 * packed correctly the target was still silent in a single submission where
 * the sample counter fired, so the store is not an addressing problem. If the
 * colour is going to GMEM, this is the pass that would take it back out.
 */
#define A306_D4_RESOLVE_PASS    1
/*
 * b380 -- the sample counter: the only documented instrument that counts
 * fragments at the RB.
 *
 * Every boot since b319 has had to infer "a fragment arrived" from timing, and
 * timing cannot tell a fragment that reached the RB from one that died in
 * GRAS. fd3 answers the same question for occlusion queries with hardware
 * counters (fd3_query.c:30-60):
 *
 *   RB_SAMPLE_COUNT_ADDR (0x2111, 64-bit) <- a buffer
 *   RB_SAMPLE_COUNT_CONTROL (0x2110) = COPY
 *   draw
 *   CP_EVENT_WRITE(ZPASS_DONE)      -- event 21, flushes the counters out
 *
 * and `count_samples()` sums four of the sixteen dwords left behind. A
 * nonzero sum means fragments reached the RB and passed its depth test; zero
 * means GRAS never handed it one, and every RB experiment in this project has
 * been aimed one stage too far downstream.
 *
 * The address is written as two dwords by a type-0 packet rather than the
 * CP_SET_CONSTANT 64-bit form fd3 uses, because type-0 writes to this window
 * are the mechanism this driver has proved.
 */
#define A306_D4_SAMPLE_CNT      1
#define A306_D4_SAMPLE_DW       384U    /* counters land at dword 384 of the
                                         * status page; fences live at 48..76
                                         * and the page scan at 768..1023 */
#define A306_D4_SAMPLE_N        16U
#define A306_CP_EVENT_ZPASS_DONE 21U

/*
 * b435 -- read a status-page dword the GPU wrote, with its cache line
 * invalidated first.
 *
 * op2_c3_sysmem_run ends with op2_flush_dcache(st32, 512). 512 bytes is lines
 * 0..7, i.e. dwords 0..127, which is exactly the fences at 48..111. The sample
 * counters live at dword 384 -- byte 1,536, line 24, twelve lines past the end
 * of that flush -- so every read of them since b380 has been served from the
 * CPU's cache and the flush has never reached them.
 *
 * It has not shown up as a wrong number yet, and b434 is the reason it could
 * not: both of its submissions produced 15,840 fragments, so a stale read and
 * a fresh read print the same value. That is the shape of an instrument that
 * cannot fail -- and the frame loop below would inherit it exactly, because
 * twelve frames that each draw 1,320 fragments read 1,320 twelve times whether
 * this is fixed or not.
 *
 * So it is fixed before anything is built on it. If b435's control reads
 * something other than 31,680 for the two bar draws, that is the old value
 * being stale and this being the first honest read of it.
 */
static uint32_t
op2_c3_status_rd(volatile uint32_t *st, uint32_t dw)
{
	op2_flush_dcache((vm_offset_t)(st + dw), 64);
	return st[dw];
}


struct op2_c3_point {
	bool     ran;
	uint32_t landed;
	uint32_t fences[A306_D3_FENCES];
	uint32_t rptr, wptr;
	uint32_t meCntl;
	uint32_t rbStatus;
	uint32_t hwFault, intStatus, ahbError;
	uint32_t targetPhys;
	uint32_t hits;          /* dwords in the window that changed */
	uint32_t hitOff[4];
	uint32_t hitVal[4];
	uint32_t redAt;         /* dword offset of a red pixel, ~0 if none */
} gOP2C3P;

bool
OP2GPU8916::drawPoint(void)
{
	gOP2C3P.ran = true;
	gOP2C3P.redAt = ~0U;

	/*
	 * 2d sits on 2c: the target's format and the RB's mode come from there,
	 * so a failure here would otherwise be blamed on the draw packet.
	 */
	if (gOP2C3D.landed != A306_D2_FENCES) {
		IOLog("OP2 GPU8916 C3P: 2c landed %u/%u groups - not issuing a "
		    "draw\n", gOP2C3D.landed, A306_D2_FENCES);
		return false;
	}

	if (fTgtVirt == NULL) {
		fTgtVirt = IOMallocContiguous(A306_TGT_ALLOC, PAGE_SIZE,
		    &fTgtPhys);
		if (fTgtVirt == NULL) {
			IOLog("OP2 GPU8916 C3P: target alloc failed (%u bytes)\n",
			    (unsigned)A306_TGT_ALLOC);
			return false;
		}
	}
	gOP2C3P.targetPhys = (uint32_t)fTgtPhys;

	/*
	 * Pattern first, then clean. Both directions matter: the GPU must see
	 * the pattern (clean) and the CPU must not read a stale line back over
	 * the GPU's pixel (invalidate) -- dc civac is both.
	 */
	uint32_t *tgt = (uint32_t *)fTgtVirt;
	for (uint32_t i = 0; i < A306_TGT_ALLOC / 4U; i++) {
		tgt[i] = A306_TGT_PATTERN;
	}
	op2_flush_dcache((vm_offset_t)fTgtVirt, A306_TGT_ALLOC);

	uint32_t *ring = (uint32_t *)fRingVirt;
	uint32_t *st32 = (uint32_t *)fStatusVirt;
	uint32_t statusPhys = (uint32_t)fStatusPhys;
	uint32_t w;

	for (uint32_t i = 0; i < 48; i++) {
		st32[i] = A306_FILL;
	}
	op2_flush_dcache((vm_offset_t)fStatusVirt, PAGE_SIZE);

	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	(void)op2_gpu_rewind(fGPU);

	/* b313's template, verbatim: the lost line, then a type-0 primer. */
	w = 0;
	{
		uint32_t i;
		const uint32_t zero = 0;

		for (i = 0; i < 3; i++) {
			w = op2_c3_fence(ring, w, statusPhys,
			    A306_S2_SCRATCH_DW, 0U);
		}
		{
			const uint32_t v[4] = {
				A306_HLSQ0_KICK, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
		}
		{
			const uint32_t v[2] = {
				(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
				(A306_CONSTLEN & 0x3ffU) |
				    (A306_FS_CONST_BASE_VEC4 << 12) |
				    ((A306_INSTRLEN & 0xffU) << 24),
			};
			w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, v, 2);
		}
		w = op2_c3_type0(ring, w, A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
	}

	/*
	 * G1 -- the render backend and the target.
	 *
	 * 0x20c0..0x20c7 are eight consecutive registers, so this is one
	 * type-0 packet: mode, render control, MSAA, alpha ref, then MRT0's
	 * control, buffer info, base and blend.
	 */
	{
		const uint32_t v[8] = {
			A306_RB_MODE_BYPASS,          /* 0x20c0 MODE_CONTROL */
			A306_RBRC_BIN_WIDTH,          /* 0x20c1 RENDER_CNTL   */
			0U,                           /* 0x20c2 MSAA_CONTROL  */
			0U,                           /* 0x20c3 ALPHA_REF     */
			A306_MRT0_CONTROL,            /* 0x20c4 MRT0.CONTROL  */
			A306_MRT0_BUF_INFO,           /* 0x20c5 MRT0.BUF_INFO */
			A306_BUF_BASE(fTgtPhys),      /* 0x20c6 MRT0.BUF_BASE */
			0U,                           /* 0x20c7 MRT0.BLEND    */
		};

		w = op2_c3_type0(ring, w, 0x20c0U, v, 8);
	}
	w = op2_c3_fence(ring, w, statusPhys, kPointFenceDw[0], A306_D3_G1);

	/*
	 * G2 -- the fragment stage's output mapping and the point's size.
	 *
	 * SP_FS_OUTPUT_REG's MRT field is "render targets - 1", so 0 for one
	 * target; DEPTH_REGID 63 is ir3's "no register", which is what 2b
	 * already wrote. SP_FS_MRT[0] names the register holding COLOR0 -- r0,
	 * regid 0 -- and 2b never set it, so a fragment shader that writes r0
	 * had nowhere to write it *to*.
	 *
	 * A point with no size is a point of zero pixels, which would look
	 * exactly like a broken draw, so both the size and the min/max clamp
	 * are set: 1.0 is 0x10 in this register's 4-bit fixed point.
	 */
	{
		const uint32_t out = (63U << 8);            /* no depth reg */
		const uint32_t mrt[4] = { 0U, 0U, 0U, 0U }; /* COLOR0 = r0  */
		const uint32_t pt[2] = { 0x00100010U, 0x00000010U };

		w = op2_c3_type0(ring, w, A3XX_SP_FS_OUTPUT_REG, &out, 1);
		w = op2_c3_type0(ring, w, 0x22f0U, mrt, 4);
		w = op2_c3_type0(ring, w, 0x2068U, pt, 2);
	}
	w = op2_c3_fence(ring, w, statusPhys, kPointFenceDw[1], A306_D3_G2);

	w = op2_c3_fence(ring, w, statusPhys, kPointFenceDw[2], A306_D3_G3);

	/*
	 * b411 -- THE CONSTANT BLOCK, RE-ISSUED HERE. AND IT MEASURED NOTHING:
	 * `op2_gpu=6143` has OP2_GPU_FLAG_POINT (bit 11) clear, so this
	 * function never runs in the wide-draw configuration and the packet
	 * below was never submitted. The live draw is 2e. b412 puts the same
	 * packet in drawState(), which does run. The comment stays as the
	 * record of the trap: a function that compiles, reads correctly, and
	 * is never called.
	 *
	 * After the last HLSQ_CONTROL_0 write (the one carrying
	 * SPSHADERRESTART, which b409 proved is required and b410 proved is the
	 * only remaining candidate for what empties constant RAM) and
	 * immediately before the draw. This is fd3's order: fd3_program_emit
	 * writes HLSQ_CONTROL_0..3 and then uploads in the same batch, and
	 * never uploads and then restarts.
	 *
	 * Written through the writer chain, not at a computed index: b403
	 * inserted a packet "18 dwords before CP_DRAW_INDX" and wedged the
	 * draw, which is what a packet placed between a header and its payload
	 * looks like. Everything here is appended by the same helper the state
	 * submission uses, so the packet lands on a boundary by construction.
	 *
	 * DST_OFF is 0 (stage-relative, see the define) and the base stays at
	 * 128 vec4, so this writes exactly the entry the FS reads.
	 */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
	    CP_STATE_TYPE_CONSTANTS, A306_FS_CONST_DSTOFF, 8, kFsConst, 16);

	/*
	 * The draw. Three payload dwords: viz-query info, the initiator, and
	 * the vertex count. One vertex, no index buffer, no vertex buffer --
	 * the vertex shader reads its position from the constant block 2b
	 * uploaded, so "vertex 0" and "vertex 1" are the same point and the
	 * count only decides how many times it is drawn.
	 */
	{
		ring[w++] = cp_type3_packet(CP_DRAW_INDX_OP, 3);
		ring[w++] = 0U;                    /* viz query info */
		ring[w++] = A306_DI_ONE_POINT;     /* VGT_DRAW_INITIATOR */
		ring[w++] = 1U;                    /* NumIndices */
	}
	w = op2_c3_fence(ring, w, statusPhys, kPointFenceDw[3], A306_D3_G4);

	op2_flush_dcache((vm_offset_t)fRingVirt, A306_RB_BYTES);
	op2_barrier();

	IOLog("OP2 GPU8916 C3P: submitting %u dwords (draw, target 0x%08x "
	    "%ux%u pitch %u)\n", w, (uint32_t)fTgtPhys, (unsigned)A306_TGT_W,
	    (unsigned)A306_TGT_H, (unsigned)A306_TGT_PITCH);

	op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_ring_publish(fGPU, w, "sub-c");
	IODelay(100);
	op2_barrier();
	op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();

	for (uint32_t i = 0; i < 300; i++) {
		op2_flush_dcache((vm_offset_t)fStatusVirt, 256);
		if (st32[kPointFenceDw[A306_D3_FENCES - 1]] == A306_D3_G4) {
			break;
		}
		IODelay(1000);
	}

	gOP2C3P.landed = 0;
	for (uint32_t i = 0; i < A306_D3_FENCES; i++) {
		gOP2C3P.fences[i] = st32[kPointFenceDw[i]];
		if (gOP2C3P.fences[i] == A306_D3_BASE + 1U + i) {
			gOP2C3P.landed++;
		}
	}
	gOP2C3P.rptr = op2_rd(fGPU, AXXX_CP_RB_RPTR);
	gOP2C3P.wptr = op2_rd(fGPU, AXXX_CP_RB_WPTR);
	gOP2C3P.meCntl = op2_rd(fGPU, AXXX_CP_ME_CNTL);
	gOP2C3P.rbStatus = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2C3P.hwFault = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2C3P.intStatus = op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS);
	gOP2C3P.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	IOLog("OP2 GPU8916 C3P: groups %u/%u g1=0x%08x g2=0x%08x pre=0x%08x "
	    "post=0x%08x\n", gOP2C3P.landed, A306_D3_FENCES,
	    gOP2C3P.fences[0], gOP2C3P.fences[1], gOP2C3P.fences[2],
	    gOP2C3P.fences[3]);
	IOLog("OP2 GPU8916 C3P: RPTR=%u WPTR=%u ME_CNTL=0x%08x RBBM=0x%08x "
	    "HW_FAULT=0x%08x INT0=0x%08x AHB_ERR=0x%08x\n",
	    gOP2C3P.rptr, gOP2C3P.wptr, gOP2C3P.meCntl, gOP2C3P.rbStatus,
	    gOP2C3P.hwFault, gOP2C3P.intStatus, gOP2C3P.ahbError);

	/*
	 * The measurement. Read the window back and count what moved. Four
	 * offsets and values, because a single changed dword is the answer and
	 * a hundred of them is a different answer (a clear, or a resolve).
	 */
	op2_flush_dcache((vm_offset_t)fTgtVirt, A306_TGT_ALLOC);
	gOP2C3P.hits = 0;
	for (uint32_t i = 0; i < A306_TGT_ALLOC / 4U; i++) {
		if (tgt[i] != A306_TGT_PATTERN) {
			if (gOP2C3P.hits < 4) {
				gOP2C3P.hitOff[gOP2C3P.hits] = i;
				gOP2C3P.hitVal[gOP2C3P.hits] = tgt[i];
			}
			if (tgt[i] == A306_TGT_RED && gOP2C3P.redAt == ~0U) {
				gOP2C3P.redAt = i;
			}
			gOP2C3P.hits++;
		}
	}

	IOLog("OP2 GPU8916 C3P: target changed %u of %u dwords\n",
	    gOP2C3P.hits, (unsigned)(A306_TGT_ALLOC / 4U));
	if (gOP2C3P.hits != 0) {
		IOLog("OP2 GPU8916 C3P: first at dw %u=0x%08x %u=0x%08x "
		    "%u=0x%08x %u=0x%08x\n",
		    gOP2C3P.hitOff[0], gOP2C3P.hitVal[0],
		    gOP2C3P.hits > 1 ? gOP2C3P.hitOff[1] : 0U,
		    gOP2C3P.hits > 1 ? gOP2C3P.hitVal[1] : 0U,
		    gOP2C3P.hits > 2 ? gOP2C3P.hitOff[2] : 0U,
		    gOP2C3P.hits > 2 ? gOP2C3P.hitVal[2] : 0U,
		    gOP2C3P.hits > 3 ? gOP2C3P.hitOff[3] : 0U,
		    gOP2C3P.hits > 3 ? gOP2C3P.hitVal[3] : 0U);
	}

	if (gOP2C3P.redAt != ~0U) {
		uint32_t dw = gOP2C3P.redAt;
		uint32_t rows = dw / (A306_TGT_PITCH / 4U);
		uint32_t cols = dw % (A306_TGT_PITCH / 4U);

		IOLog("OP2 GPU8916 C3P: RED at dw %u = row %u col %u "
		    "(centre of the target is dw %u)\n", dw, rows, cols,
		    (unsigned)A306_TGT_CENTRE_DW);
		IOLog("OP2 GPU8916 C3P: the 3D pipe rendered a pixel into "
		    "system memory\n");
	} else if (gOP2C3P.landed == A306_D3_FENCES) {
		IOLog("OP2 GPU8916 C3P: the draw packet retired and nothing "
		    "reached the target - state, target address or shader, not "
		    "the CP\n");
	} else if (gOP2C3P.landed >= A306_D3_FENCES - 1U) {
		IOLog("OP2 GPU8916 C3P: the state before the draw landed and "
		    "the fence after it did not - CP_DRAW_INDX stopped the "
		    "pipe\n");
	} else {
		IOLog("OP2 GPU8916 C3P: stopped before the draw (%u/%u) - the "
		    "target configuration is the suspect, not the draw\n",
		    gOP2C3P.landed, A306_D3_FENCES);
	}

	return gOP2C3P.redAt != ~0U;
}

/* =========================================================================
 * C3 step 2e -- the sysmem draw, as a ladder (b316)
 *
 * 2d asked the pipe to produce a pixel and looked for it. That is the right
 * question and the wrong experiment, because it can only answer "yes" or
 * "something is missing" -- and the missing thing could be any of six
 * registers. This step keeps the measurement and removes the ambiguity: seven
 * draws in one boot, each one register group apart, each read back before the
 * next one is built. The first draw that leaves a pixel names the group.
 *
 * Two things made the list of suspects concrete rather than speculative.
 *
 * **mesa has this exact path.** `fd3_emit_sysmem_prep()` (fd3_gmem.c:750) is
 * freedreno's "for rendering directly to system memory" setup -- the same
 * bypassed target 2d was reconstructing by hand -- and it writes four
 * registers 2d never did:
 *
 *   RB_FRAME_BUFFER_DIMENSION (0x0ce0)   the target's width and height
 *   GRAS_SC_SCREEN_SCISSOR_TL/BR (0x2074) the *screen* scissor, not the window
 *                                        one; a different register pair
 *   RB_RENDER_CONTROL.BIN_WIDTH          the pitch, packed at bit 4 (shr 5)
 *   SP_FS_IMAGE_OUTPUT (0x22f4)          the format the FS's output is in
 *
 * A stale zero in any of them is a silent no-op, and the RB deriving its tile
 * walk from a zero-sized framebuffer is exactly "the draw retired and nothing
 * reached the target". The screen scissor is the sharpest of the four: 2c wrote
 * the *window* scissor and left the screen scissor at reset, and reset is a
 * 1x1 box at the origin -- which scissor is applied where is not documented,
 * so a point at (32,32) can be discarded by a register nobody wrote.
 *
 * **2c wrote a primtype into the wrong field.** PC_PRIM_VTX_CNTL (0x21ec) has
 * no PRIMTYPE field at all (a3xx.xml): its low five bits are STRIDE_IN_VPC.
 * 2c's G3 wrote 9 there, meaning "POINTLIST", which the block reads as "the
 * varyings are 9 dwords apart". The primitive type belongs in
 * VGT_DRAW_INITIATOR, inside the draw packet, where 2d already puts it. With no
 * varyings at all the correct value is 0.
 *
 * **The half-pixel.** fd3 emits XOFFSET(translate - 0.5) (fd3_emit.c:707), and
 * that is not cosmetic: with translate 32 and a point at NDC 0 the vertex lands
 * at exactly 32.0, which is a pixel *corner*, so which of four pixels it covers
 * depends on a rounding rule nobody has read. At 31.5 it lands on the centre of
 * pixel 31 and the prediction becomes exact. 2d's "red at dw 2080" was a coin
 * flip between 2015, 2016, 2079 and 2080 -- and if the pixel had landed at 2079
 * the scan would have reported a hit at a surprising offset and BUF_BASE's
 * encoding would have taken the blame. The ladder's step 1 removes that trap
 * before any register is added.
 *
 * **BUF_BASE is settled, and not by argument.** fd3_gmem.c:128-132 writes the
 * register through `OUT_RELOC` -- the raw address -- whenever the target is a
 * real surface, and uses the (addr>>5)<<4 packing only for a GMEM offset or a
 * dummy target. The sysmem path is the raw branch. So 2d's 64 KiB scan is no
 * longer a search for the encoding; it is a check on a prediction, and the
 * prediction is "row 31, column 31, dw 2015".
 *
 * The ladder, cumulative, cheapest first. Every step is one hypothesis, and
 * the ordering is b319's, not the original one. b319 ran steps 0-3 without the
 * flush and retired every fence with `changed 0`; whether those draws had
 * actually finished was unknowable from that fence, which is why F2 now sits
 * behind a CACHE_FLUSH. So the most likely single cause goes first, and a
 * hypothesis that is never reached cannot be tested.
 *
 *   0  the whole 2d state, plus SP_FS_OUTPUT_REG = 0 -- the fragment output
 *      mapped to MRT0 instead of to 63, which is what fd3 writes and what
 *      every draw since 2c did not
 *   1  + SP_FS_IMAGE_OUTPUT (the FS colour format)  -- split out from VPC
 *      because b320/b321 wrote the pair together and the pair hung the draw
 *   2  + VPC_ATTR/VPC_PACK                          -- VPC's thread assignment
 *
 * b325 changed what a rung *is*. Its three rungs measured the register groups
 * the earlier ladders had been accumulating, and all three returned `changed 0`
 * with 3/3 fences, so those groups are now the base rather than rungs. The two
 * variables b326 varies are the ones the source says are wrong: the initiator's
 * PRIM_TYPE (9 vs 1) and PC_PRIM_VTX_CNTL (9, which the XML reads as
 * STRIDE_IN_VPC 9, vs fd3's value).
 *
 * Everything the earlier ladders added -- the viewport at the pixel centre,
 * RB_FRAME_BUFFER_DIMENSION, the screen scissor and BIN_WIDTH, and HLSQ_FLUSH
 * -- is now part of step 0, because b319/b320/b321 each measured those and none
 * of them changed the outcome. Keeping them out of the baseline would spend
 * rungs re-testing settled things.
 *
 * PC_PRIM_VTX_CNTL (0x21ec) is step 2. b319 recorded that writing 0 to it hung
 * the pipe (fences 2/3, ME_CNTL bit 29 BUSY), which is why it was left alone --
 * but 0 and fd3's value are not the same thing: 0 is STRIDE_IN_VPC 0 with
 * PROVOKING_VTX_LAST clear, and fd3 sets that bit. Step 2 is the first time this
 * register is written with a value the source actually produces.
 *
 * A step that lands a pixel stops the ladder, and then one more draw repeats
 * *that* step's state into a fresh target at a different address, predicting
 * dw 2015. A prediction that comes true is the difference between "we saw a
 * number" and "the register means what we think it means".
 *
 * Reading the log, in order:
 *
 *   C3Y: canary (primer + 1 fence at A): ... fence=LANDED|MISSING
 *   C3Y: step N/3 <what it adds>: idle=.. at=A rptr a->b wptr=W w=.. fences
 *        F/3 changed K red DW
 *   C3Y: step N: fault=.. int0=.. ahb=.. rbbm=.. me=..
 *   C3Y: FIRST PIXEL at step N -- <what it adds>
 *   C3Y: confirm (step N at 0x........): ... fences F/3 ... predicted 2015
 *   C3Y: CONFIRMED -- the pipe renders to system memory at the address we
 *        wrote, into the pixel the viewport says
 *
 * The barrier before F2 is what makes F2 mean "the draw retired" instead of
 * "the CP accepted the draw" -- see CP_EVENT_CACHE_FLUSH. Without it, `changed
 * K` is read off a target whose draw may still be in flight.
 *
 * `at=A` is where in the ring this step's stream was appended and `wptr=W` is
 * where the CP was told to stop, so A + w == W is checkable by eye. `rptr
 * a->b` is the one pair the fences cannot supply: b == W means the CP fetched
 * the entire stream, so a missing fence is the fence write's fault; b short of
 * W means it never got there, and the fault line says whether the CP noticed.
 *
 * `fences F/3` is the diagnostic that b316's first rung lacked. Three fences
 * per step -- after the primer, after the state, after the draw -- turn "it
 * stopped somewhere" into a named block: 0 the submission never started (read
 * the rptr pair and the fault line), 1 the state group killed the pipe, 2
 * CP_DRAW_INDX did, 3 the draw retired.
 * ========================================================================= */

/*
 * The registers this step adds, all resolved by name from a3xx.xml.
 *
 * RB_FRAME_BUFFER_DIMENSION is at 0x0ce0 -- *below* the pipe window. That is
 * not a licence to write it with the CPU: the pipe window is only where CPU
 * writes reset the SoC, and this file's rule is that the 3D state goes through
 * CP type-0 regardless. The CP addresses the whole register space, which is how
 * freedreno writes this one too (from its gmem ring).
 */
#define A3XX_RB_FRAME_BUFFER_DIMENSION  (0x0ce0U)
#define A3XX_GRAS_SC_SCREEN_SCISSOR_TL  (0x2074U)
#define A3XX_VPC_ATTR_DW                (0x2280U)
#define A3XX_SP_FS_IMAGE_OUTPUT_REG     (0x22f4U)

/* VGT event 7 = HLSQ_FLUSH (adreno_pm4.xml, A3XX-A4XX). */
#define CP_EVENT_HLSQ_FLUSH             7U
/*
 * VGT event 6 = CACHE_FLUSH, and it is the fix for a measurement bug that cost
 * b319 and b320 their conclusion.
 *
 * A fence here is CP_MEM_WRITE, which is a *CP-side* write: the CP is free to
 * execute it the moment it has accepted CP_DRAW_INDX, without the 3D pipe
 * having retired the draw. So "fences 3/3" in b319/b320 meant only that the CP
 * had queued the draw -- and `changed 0` was read off a target whose draw might
 * still be in flight. Both boots then tried to tell the two apart with
 * RBBM_STATUS and got it wrong: the probe waited on bit 18 (RB), which is
 * never set on this part -- the bits that do appear are 19 (PC_DCALL) and 20
 * (PC_VSD), and a healthy 2b state already carries 14/30/31. RBBM_STATUS
 * cannot answer the question.
 *
 * CACHE_FLUSH can. It is a pipeline barrier: the CP stalls until prior
 * rendering has drained and the caches are flushed, so a CP_MEM_WRITE placed
 * *after* it reports the pipe, not just the CP. If the draw hangs, the barrier
 * never completes and the fence never lands -- which is exactly the signal the
 * fence was supposed to give.
 *
 * It is event 6 with a one-dword payload, the same shape as the HLSQ_FLUSH
 * packet already proven above, so it carries no packet-format risk. The
 * timestamped variants (CACHE_FLUSH_TS = 4, RB_DONE_TS = 22) need an address
 * payload whose exact length the XML does not settle -- CP_EVENT_WRITE's
 * domain declares four dwords, the last of them undocumented.
 */
#define CP_EVENT_CACHE_FLUSH            6U

/*
 * b327: the pipe's own testimony, instead of a seventh register group.
 *
 * Every state group and both packet variants this project can source have now
 * retired with `fences 3/3 changed 0` (b319-b326). A fence cannot answer the
 * next question because it reports the CP; the draw's *effect* cannot answer it
 * either, because there is no effect. So ask the pipe to say when its stages
 * drain, and put a known-good control in the same stream so a dword that does
 * not change cannot be confused with a packet the hardware ignored.
 *
 * The shape is `CP_EVENT_WRITE, 3` payload dwords. Its layout is event /
 * address_lo / address_hi -- NOT event / address / value. That cost b327 a
 * boot: the third dword carried a sentinel, which made the target a garbage
 * 64-bit address, so all three events wrote nothing and raised no fault while
 * the barrier fence behind them landed. See the correction below the defines.
 *
 *   CACHE_FLUSH_TS (4)  control. Proven on this silicon. If this dword does not
 *                       change, the packet is malformed again and nothing
 *                       else in the line means anything.
 *   VS_DONE_TS (2)      the vertex stage drained.
 *   PS_DONE_TS (3)      the fragment stage drained.
 *
 * Placed after CP_DRAW_INDX and before the CACHE_FLUSH barrier, so the barrier
 * guarantees they have fired by the time F2 lands. Addresses are 64-bit-write
 * aligned and clear of the fences (48..75) and the page-draw target (256+).
 */
#define CP_EVENT_VS_DONE_TS             2U
#define CP_EVENT_PS_DONE_TS             3U
#define A306_D4_TS_CTRL_DW      80U
#define A306_D4_TS_VS_DW        82U
#define A306_D4_TS_PS_DW        84U
/*
 * b327: the control wrote nothing (dw 80 stayed A306_FILL) while F2 landed, so
 * the third payload dword is not a value -- it is the address high half, and a
 * nonzero one aims the event at a garbage 64-bit address. That also retracts an
 * assumption: C3's "CACHE_FLUSH_TS retired" only ever proved the CP continued
 * past the flush, never that a timestamp was written anywhere.
 *
 * b329: b328 set that high half to 0 and the control was *still* silent, so the
 * fault was never the address. adreno_pm4.xml declares the CP_EVENT_WRITE
 * domain as FOUR dwords:
 *
 *   0  EVENT 0:7 | TIMESTAMP bit 30 | IRQ bit 31
 *   1  ADDR_0_LO
 *   2  ADDR_0_HI
 *   3  undocumented
 *
 * and annotates bit 30 "when set, write back timestamp instead of value from
 * packet". b327 and b328 both sent three dwords with bit 30 clear, so neither
 * ever matched the description of the packet it was sending. freedreno offers
 * no counter-example: fd_event_write() (freedreno_batch.h) is *always* one
 * dword with no address, so the address-carrying form has no reference
 * implementation on a3xx at all and the XML is the only authority for it.
 *
 * Hence the helper below: four dwords, TIMESTAMP set. The measurement is the
 * sentinel -- the page is filled with A306_FILL, and a dword that is no longer
 * A306_FILL fired.
 *
 * b330: and it works, but it is SINGLE-SHOT. b329's pre-draw control wrote
 * 0x00000000 into dw 80 on all three samples -- the first pipe-side write this
 * project has ever obtained. b330 then put two identical controls back to back
 * to test repeatability, and in both boots the second one did not write and the
 * stream did not finish (fences 2/3, me=0x20000000 BUSY). So a duplicate
 * CACHE_FLUSH_TS does not merely go unwritten, it deadlocks the CP. b329's
 * silent post-draw control is explained by that alone, with no pipe theory.
 *
 * Hence: exactly ONE of these per submission, before the draw, and the fences
 * behind the barrier decide whether the post-draw dwords mean anything.
 *
 *   dw 80  CACHE_FLUSH_TS (4)  control, pre-draw, once
 *   dw 82  VS_DONE_TS      (2)  post-draw
 *   dw 84  PS_DONE_TS      (3)  post-draw
 */
static inline uint32_t
op2_c3_event_ts(uint32_t *ring, uint32_t w, uint32_t event, uint32_t addr)
{
	ring[w++] = cp_type3_packet(CP_EVENT_WRITE_OP, 4);
	ring[w++] = event | (1U << 30);   /* EVENT 0:7, TIMESTAMP 30 */
	ring[w++] = addr;                 /* ADDR_0_LO */
	ring[w++] = 0U;                   /* ADDR_0_HI */
	ring[w++] = 0U;                   /* domain dword 3, undocumented */
	return w;
}

#define A306_D4_BASE            0xc3d40000U
/*
 * b339: ONE rung, because the third submission in a boot always fails.
 *
 * b337 step 2 (NumIndices 0) and b338 step 2 (NumIndices 1, a different point
 * size) both came back 2/4 with me=0 and rptr == wptr -- the CP consumed the
 * whole stream and the fences behind it never landed. Two different contents,
 * the same failure, and the only thing they shared is being the third
 * submission. So this is a property of the ladder, not of the draw, and it is
 * the same constraint b328 found ("one trustworthy rung per boot").
 *
 * That also explains why the page draw has never been a real measurement: it
 * is always the fourth submission, and by then the CP takes nothing.
 *
 * So: one rung, then the page draw as submission two. Both are known-good
 * positions.
 */
#define A306_D4_STEPS           1U
/*
 * b340: skip the ladder entirely, so the page draw is the FIRST submission.
 *
 * b339 made the page draw submission two and it came back 2/4 with the CP
 * having consumed the whole stream (rptr 175->252) -- the same shape as the
 * third-submission failures in b337/b338. So "third submission" was never the
 * rule; the failures do not line up by position at all:
 *
 *   b337  sub1 (no draw) 4/4   sub2 (draw) 4/4   sub3 2/4
 *   b338  sub1 (no draw) 4/4   sub2 (draw) 4/4   sub3 2/4
 *   b339  sub1 (draw)    4/4   sub2 (page draw)  2/4
 *
 * Rather than model that, remove the ordering question. One boot, one
 * submission, and it is the one that matters: a draw into the status page,
 * which is the only region this driver has proved the GPU writes (every fence
 * is a write there, landing exactly where asked).
 *
 *   red at dw 0 of the target  the RB writes; the 64 KiB windows were an
 *                              addressing or scan problem, not a pipe problem
 *   nothing                    no fragment reaches the RB even in memory it
 *                              demonstrably can reach
 */
/*
 * b342: the ladder is back on, one rung, because the 64 KiB window is the
 * only target whose scan is not blind.
 *
 * The page draw's window is 1024 bytes -- four rows at a 256-byte pitch --
 * while the point sits on row 62 (byte 15872). b340/b341 read "changed 0"
 * there as "no fragment reaches the RB", and that reading is safe only
 * because the ladder's 64 KiB windows cover row 62 and also said changed 0.
 * With the viewport flipped (A306_D4_CENTRE_DW) both land on dw 0, but the
 * ladder still scans 16K dwords instead of 768, so it is the measurement and
 * the page draw is the confirmation.
 *
 * Submission 1 = the ladder's 64 KiB window, submission 2 = the page draw.
 */
/*
 * b347 is a calibration boot: the question is whether the pipe busy bits in
 * RBBM_STATUS can assert at all on this board, and a draw cannot answer it.
 * With the ladder off, the calibration is submission two and the page draw
 * third -- and the page draw's position does not matter here.
 *
 * b368: ON, one rung, and for one reason only -- the page draw draws ONE
 * point, so a witness taken across its fence has nothing to see even when the
 * draw retires. The step draws A306_D4_MANY_POINTS points, which is
 * microseconds of work, and that is the window the full-width witness needs.
 * The step's own scan still reports, so this boot answers both "which blocks
 * ran" and "did anything reach the 64 KiB target".
 *
 * b372: still ON, but the count is now 1,024 and the step is guarded. b368
 * answered "which blocks ran" -- all of them -- and in doing so found that
 * 65,536 points never drain. So the witness has nothing left to prove on this
 * rung; what the rung is for now is the *threshold*, and what the guard is
 * for is that a rung which fails can no longer take the boot down with it.
 *
 * b385: OFF. This is not a retreat from the ladder's result -- the ladder's
 * result is settled -- it is the removal of a confound that has been in every
 * page-draw boot since b374, and it is the reason the sample counter has never
 * been readable.
 *
 * Two things follow from the ladder running first, and both are defects in the
 * experiment rather than in the driver:
 *
 *   1. THE PAGE DRAW IS SUBMISSION TWO. The comment below the loop says so in
 *      as many words -- "the page draw below is a *second* submission" -- and
 *      this project has measured, repeatedly and at the cost of boots, that a
 *      second submission is not trustworthy: b328's three identical rungs went
 *      3/3 then 2/3, b339 sub2 read 2/4, b367's two scratch writes ahead of
 *      the draw turned 4/4 into 0/4. The one measurement this driver is built
 *      around -- does the RB write colour -- has therefore never once been
 *      taken under the condition the file itself insists on.
 *
 *   2. THE SAMPLE COUNTER MEASURES THE LADDER. RB_SAMPLE_COUNT_CONTROL is
 *      armed by op2_c3_sysmem_stream, which BOTH the ladder step and the page
 *      draw call, and the counter is not reset between them. So ZPASS_DONE in
 *      the page draw copies the *cumulative* count, and the readout at the end
 *      describes the ladder's 1,024 points, not the page draw's fragments.
 *      That is exactly why 0x0010c000 is byte-identical across b380 (a point
 *      draw), b382 (a packed-base point draw) and b383 (a 64x64 resolve):
 *      three different page draws, one number, because the number is the
 *      ladder's. "Fragments reach the RB" was never measured for the page
 *      draw at all -- and the page draw is the only draw whose colour is at
 *      issue.
 *
 * With the ladder off, the page draw is the first and only submission of the
 * boot, the counter measures it alone, and the readout's existing three-way
 * branch becomes live for the first time. The ladder buffer is still
 * pattern-filled and still scanned -- that code is outside the loop -- so the
 * target-side evidence is unchanged.
 */
#define A306_D4_RUN_LADDER      0
/*
 * b349: the b348 calibration is compiled but NOT run.
 *
 * b348 answered its question and the answer was that the instrument was
 * wrong: 3,084 dwords of nothing but CP_MEM_WRITE wedge the ME at fetch
 * (rptr 93 -> 128, wrote 0/1024, me=0x20000000 BUSY). That is a fact about
 * the CP, recorded in docs/08, and it is now a standing rule -- no probe is
 * made "louder" with a run of memory writes.
 *
 * It also has a consequence for this boot that is easy to miss: the
 * calibration runs *before* the canary, so on the b348 boots it wedged the
 * CP and the canary afterwards reported
 *
 *   canary: idle=0 rptr 128->128 wptr=3182 fence=MISSING me=0x20000000
 *
 * which reads like a broken ring and is not one. Anything that measures the
 * pipe has to run on a CP that still works, so the calibration leaves the
 * boot path here rather than being repeated.
 */
#define A306_D4_RUN_CALIB       0
/*
 * =========================================================================
 * b424 -- TRACK A. ONE BOOT, ONE DRAW, AND THE TARGET IS THE PANEL.
 * =========================================================================
 *
 * Everything this project has proved so far is about a buffer the GPU owns.
 * The chain is complete on that buffer: the constant block arrives (b420),
 * the fragment shader runs (b396), the RB stores per pixel at the right
 * address (b391), and the value is the shader's own (b421/b423). What has
 * never been tested is the one step after that -- whether the memory the RB
 * writes is memory the display pipe reads.
 *
 * That is a question no amount of register comparison can answer, and it is
 * the last one between here and a screen that changes. It is also cheap: the
 * address is already known (0x83200000, from OP2Framebuffer's own log line),
 * the pipe already scans it, and the draw already works.
 *
 * THE PRE-REGISTRATION, written before the boot:
 *
 *   ~410,000 of 409,920 dwords are 0x80bfffff, before ~0
 *       THE PANEL ACCEPTED THE DRAW. The RB's write path reaches scanout
 *       memory, Track A is closed, and the only remaining question is
 *       whether something repaints over it -- which the third scan, taken
 *       after a delay, answers in this same boot.
 *
 *   the count is partial, and the changed region has a 480-wide extent
 *       the RB wrote, and the pitch or the scissor is wrong. The row dump
 *       names which, and it is a one-line fix rather than a mystery.
 *
 *   the count does not move, fences 4/4, me=0
 *       The RB cannot write 0x83200000. Every fragment conclusion above
 *       stands and the fault is the address, not the pipeline: either the
 *       VBIF aperture does not reach the bootloader's framebuffer, or the
 *       memory is not where the pipe says it is. Either way the next boot
 *       is about the address, and no shader work is involved.
 *
 *   fences <4/4
 *       Nothing can be concluded. The stream itself is the fault and the
 *       fence count names where. Read it before reading anything else.
 *
 * The one thing this boot does NOT do is re-point the display. The pipe is
 * left exactly as OP2Framebuffer configured it, so "the panel changed" has
 * one possible author: the draw.
 */
/*
 * b428 -- THE VERTEX FROM MEMORY. PRE-REGISTRATION, WRITTEN BEFORE THE BOOT.
 *
 * b427 closed the constant path to the pixel: (240.5,427.5) produced a box at
 * r300-555 c113-368, centre dw 205,200, predicted 205,200. Every draw this
 * project has issued has a vertex whose position came from a CONSTANT, because
 * the VFD has only ever been configured as fd3's zero-attribute group --
 * CONSTFILL on, FETCHSIZE 0, one filled component into r0. So the VFD's other
 * job, fetching a vertex from a buffer, has never run, and no geometry beyond
 * a full-screen quad is possible without it.
 *
 * ONE VARIABLE: the VFD group and the vertex program. Two vertices in one
 * buffer at stride 8, float32x2, at (120.5,200.5) and (360.5,650.5); 128 px
 * point sprites; A306_VS_TOTAL_IN 2 so the SP is promised the two components
 * the decode writes. The fragment stage, the target, the viewport, the clip
 * control and the fence layout are b427's, unchanged.
 *
 *   box r137-714 c57-424, ~36,888 white dwords
 *       BOTH VERTICES FETCHED. v0's square (r137-264 c57-184) and v1's
 *       (r587-714 c297-424) are both there, which only the second vertex can
 *       prove. Geometry is data from here on.
 *
 *   box r137-479 c57-276, ~20,504 dwords
 *       ONE VERTEX, INDEX STUCK. The fetch works and the index does not
 *       advance: STEPRATE, INDEXCODE or VFD_INDEX_MAX. One register.
 *
 *   box r0-479 c0-276, ~20,504 dwords
 *       AT THE CORNER. r1 arrived as zero, so the decode delivered nothing:
 *       CONSTFILL still set, or FETCHSIZE 0, or the address wrong. Note this
 *       is NOT "the constant again" -- the VS no longer reads c0 for x/y.
 *
 *   any other box
 *       The position came from somewhere. FORMAT, SHIFTCNT or BUFSTRIDE is
 *       not what the hardware expects, and the box says by how much.
 *
 *   fences < 4/4
 *       Nothing follows. The stream stopped and the box describes the
 *       splash, not the draw.
 */
/*
 * b429 -- A SHAPE THAT IS NOT A SQUARE. PRE-REGISTRATION, WRITTEN BEFORE THE
 * BOOT.
 *
 * b428 closed the fetch: two vertices came out of a buffer and landed as two
 * squares in box r137-714 c57-424, exactly as predicted, and the user saw
 * them. What is still unproven is that the pipe can draw anything whose
 * outline is not a rectangle -- every fragment this project has ever produced
 * came from a POINT SPRITE, and a point sprite is a square of side
 * GRAS_SU_POINT_SIZE.
 *
 * ONE VARIABLE: VGT_DRAW_INITIATOR's PRIM_TYPE, 9 (DI_PT_POINTLIST) -> 4
 * (DI_PT_TRILIST). The vertex buffer, the fetch group, the vertex program, the
 * fragment program, the constants, the target, the viewport, the clip control
 * and the fence layout are b428's, unchanged. Three vertices instead of two,
 * because one triangle is three vertices and six would be a rectangle -- the
 * shape a sprite already draws.
 *
 *   box r500-799 c100-399, ~45,150 new dwords, filled probe 4096,
 *   empty probe 0
 *       A TRIANGLE. The box is half empty and the empty half is the corner
 *       the hypotenuse cuts off. No number of point sprites can produce a
 *       filled bounding box with an empty quadrant, so this is the first
 *       result in the project that a sprite cannot fake.
 *
 *   box r500-799 c100-399, ~90,000 new dwords, probes 4096/4096
 *       A FULL RECTANGLE. The vertices and the fetch are fine and PRIM_TYPE 4
 *       was ignored as a list -- the pipe filled the box. Next suspect is the
 *       initiator's encoding, not the geometry.
 *
 *   box r437-853 c37-464, ~49,152 new dwords, probes 4096/0
 *       THREE SPRITES. The initiator still said POINTLIST, so the three
 *       vertices drew as three 128 px squares. Same count order as the
 *       triangle, different box -- which is why the box is checked too.
 *
 *   any other box
 *       Neither shape. The vertex page or the index bound is wrong and the
 *       box says which way.
 *
 *   fences < 4/4
 *       Nothing follows; the box is the splash.
 */
#define A306_D4_PANEL_TGT       1
/*
 * b336: NumIndices is passed explicitly rather than derived from `step`,
 * because the page draw reuses step A306_D4_STEPS-1 and needs a real vertex.
 * A sentinel keeps "no draw" a property of the argument, not of the index.
 */
#define A306_D4_NO_DRAW         (~0U)
/*
 * Four fences per step (48..59), the confirmation's four at 60..63, and the
 * canary's single fence at 72 -- all inside the 96 dwords the status page
 * pre-fills with A306_FILL, so "the fence is missing" and "the fence wrote its
 * old value" cannot be confused.
 */
#define A306_D4_FENCE_DW0       48U
#define A306_D4_CANARY_DW       72U
#define A306_D4_TGT_STRIDE      65536U  /* one 64 KiB window per step        */
#define A306_D4_TGTS            (A306_D4_STEPS + 1U)
#define A306_D4_ALLOC           (A306_D4_TGTS * A306_D4_TGT_STRIDE)
/*
 * b374 -- the wide scan.
 *
 * b373 proved the pipe rasterises fragments (the draw's cost scales with pixel
 * area, 52 ms at 4,092 px against ~2 ms at 1 px) and that VBIF is busy for the
 * whole of the big draw and idle for the small one. VBIF is the memory
 * interface, so the RB is pushing fragment writes at memory -- 16.8 MB of them
 * -- and none of it lands in a target whose configuration matches
 * fd3_emit_sysmem_prep field for field.
 *
 * The one thing every previous experiment shares is a 64 KiB scan. Any address
 * transform larger than that puts the write outside the window, where silence
 * is indistinguishable from "nothing was written". BUF_BASE is
 * `low=4 high=31 shr=5`, and b382 corrects the arithmetic here: the hardware
 * reconstructs `address = field << 5`, so a raw write (field = addr>>4) lands
 * at `(addr & ~0xf) << 1` -- 2x, not 32x as this comment claimed until b382.
 * Either way it is outside a 64 KiB scan, and at 2x it is outside the
 * allocation entirely, which is why no window size ever found it.
 *
 * So: 4 MiB, pattern-filled, with the target base at offset 64 KiB, and the
 * whole 4 MiB scanned. Every plausible encoding lands inside:
 *
 *   packed (addr>>5)<<4   +64 KiB    raw  2x addr   outside the buffer
 *
 * The offset of the first changed dword therefore names the encoding, and
 * `changed 0` over 4 MiB means the RB writes nowhere in 4 MiB at all.
 */
#define A306_D4_WIDE_BYTES      A306_D4_ALLOC
#define A306_D4_WIDE_BASE_OFF   65536U
#define A306_D4_WIDE_DW         (A306_D4_WIDE_BYTES / 4U)
#define A306_D4_WINDOW_DW       (A306_D4_TGT_STRIDE / 4U)
/*
 * b377 -- the control dword, and it is the whole point of this boot.
 *
 * Every wide scan so far has ended in `changed 0`, and `changed 0` has two
 * readings that a scan cannot tell apart on its own: the RB wrote nothing,
 * or the scan is walking memory the GPU never had anything to do with --
 * wrong base, stale address, a buffer that moved. b374b's `changed 0` over
 * 4 MiB was reported as the first of those, and nothing in that boot
 * distinguished it from the second.
 *
 * So the same submission that draws also writes one dword, by CP_MEM_WRITE,
 * to a known offset in the same target: `gOP2C3TargetProbeDw` at 5090. It
 * lands at byte 32768 of the 64 KiB window, clear of the 16 KiB the 4092 px
 * point can cover at the base, and it proves -- inside this boot, for this
 * buffer, through this exact `tgtPhys` -- that the window is live.
 *
 *   control present, nothing else   the RB wrote nothing in 128 KiB
 *   control missing                 the scan proves NOTHING this boot, and
 *                                   the verdict says so instead of reporting
 *                                   a false negative
 */
/*
 * b378 -- the control moves from +32 KiB to +48 KiB, because the resolve
 * overwrites its destination and the control has to survive it. A 64x64 bin
 * at 4 bytes per pixel is 16 KiB, so anything past +16 KiB is out of the
 * resolve's reach; +48 KiB leaves a 32 KiB margin and is still inside the
 * 64 KiB window the scan covers. With the point draw (b377) the position did
 * not matter -- it wrote nothing -- but an experiment whose control can be
 * clobbered by its own subject is a control that reports a false negative.
 */
#define A306_D4_WIDE_CTRL_DW    12288U
#define A306_D4_WIDE_CTRL_VAL   0xdeadbe01U
/* 31.5f: fd3's translate - 0.5, i.e. the centre of pixel 31. */
#define A306_D4_HALF            0x41fc0000U
/*
 * b360 -- fd3's clear-pass geometry (fd3_gmem.c:264-281).
 *
 * The clear pass is the one draw in fd3 that cannot depend on a vertex
 * shader: it is a RECTLIST with immediate vertices, so the coordinates come
 * from the packet. To make that work it sets the viewport to 1:1 and turns
 * the whole transform off:
 *
 *   GRAS_CL_VPORT_XOFFSET 0.0f, XSCALE 1.0f, likewise Y and Z
 *   GRAS_CL_CLIP_CNTL = CLIP_DISABLE | ZFAR_CLIP_DISABLE |
 *                       VP_CLIP_CODE_IGNORE | VP_XFORM_DISABLE |
 *                       PERSP_DIVISION_DISABLE
 *
 * Those are bits 16, 17, 19, 20 and 21 of 0x2040 (a3xx.xml), so the value is
 * 0x003b0000. GRAS_CL_CLIP_CNTL had never been written by this driver at
 * all -- not by the C3 stream, not at init -- so every draw this project has
 * ever submitted ran with the hardware's reset value of it.
 *
 * Why this is the question after b359: a 4092 px point at pixel 0 covers the
 * whole 64x64 target, and the target still did not change. A point that
 * covers the target and writes nothing is still consistent with a clip
 * position that is degenerate rather than out of range -- HPOS = (0,0,0,0)
 * is not a position, it is a discard, and it is exactly what a vertex shader
 * produces when c0 never reached the constant file. With VP_XFORM_DISABLE
 * and PERSP_DIVISION_DISABLE the position is used as window coordinates, so
 * w stops being able to kill the primitive.
 */
#define A306_D4_CLIP_CLEARPASS  0x003b0000U
#define A306_D4_ONE_F           0x3f800000U   /* 1.0f */
#define A306_D4_ZERO_F          0x00000000U   /* 0.0f */
#define A306_D4_FBDIM           (A306_TGT_W | (A306_TGT_H << 14))
#define A306_D4_VPC_ATTR        ((1U << 12) | (1U << 28))  /* THRDASSIGN, LMSIZE */

/*
 * b623 -- THE VARYING'S COMPONENT COUNT, AND WHY IT IS 2 RATHER THAN 1.
 *
 * This one number is written into three registers that the reference sets from
 * a single variable, and getting its UNIT wrong is what six boots have been
 * paying for. fd3_program.c:462-467 writes
 *
 *     VPC_ATTR  TOTALATTR       fp->total_in
 *     VPC_PACK  NUMFPNONPOSVAR  fp->total_in
 *               NUMNONPOSVSVAR  fp->total_in
 *
 * and fd3_emit.c:616 fixes the unit of `total_in` without ambiguity, because
 * it divides it by four to get a stride measured in vec4s:
 *
 *     uint32_t stride_in_vpc = align(fp->total_in, 4) / 4;
 *
 * So total_in is in COMPONENTS, not in varyings and not in vec4 slots. The
 * varying this driver exports is r0.xy -- SP_VS_OUT[0] A_COMPMASK 3 -- which
 * is TWO components, so every one of those fields is 2.
 *
 * b616 wrote 1 and b617 wrote 1, on the reading that "one varying" is one.
 * That is the third instance of the b614 mistake in this file: a packed
 * register is not one field, and a count is not in the units it looks like.
 * The count being 1 while the export delivers 2 is an interpolator asked for
 * one component and handed two, which is the same shape of disagreement as
 * b350's INITIALOUTSTANDING 0 against VFD_CONTROL_0 saying 1.
 *
 * A306_D4_VAR_NCOMP is stated once here and used three times for the same
 * reason the two VS/PARAM counts were derived from one define at b428: two
 * numbers that must agree should not be typed twice.
 */
#define A306_D4_VAR_NCOMP       2U  /* r0.xy: A_COMPMASK 3 */
#define A306_D4_BIN_WIDTH       (((A306_TGT_W >> 5) & 0xffU) << 4)
/*
 * Where the pixel lands. kVsConst puts the vertex at NDC (-31/32, -31/32),
 * and the viewport is translate 31.5, scale +/-32, so
 *
 *   x_win = -0.96875 * 32 + 31.5 =  0.5  -> column 0
 *   y_win = -0.96875 * -32 + 31.5 = 62.5 -> row 62   (YSCALE -32)
 *   y_win = -0.96875 *  32 + 31.5 =  0.5 -> row 0    (YSCALE +32)
 *
 * b342 flips YSCALE to +32 for that reason: row 62 of a 256-byte pitch is
 * byte 15872, and the page draw's window is 1024 bytes, so the old
 * prediction ("dw 0") was arithmetically impossible and the page draw could
 * not have seen a pixel at all. With the flip the prediction is true and the
 * point lands on the first dword of the target.
 */
#define A306_D4_CENTRE_DW       (0U)
/*
 * The page draw: target base 1 KiB into the 4 KiB status page, so the pixel at
 * dw 0 of the target is dw 256 of the page, and the fences it uses (73..76)
 * stay clear of both the target and the ladder's words.
 */
#define A306_D4_PAGE_BYTES      1024U
#define A306_D4_PAGE_DW         (A306_D4_PAGE_BYTES / 4U)
#define A306_D4_PAGE_SCAN_DW    ((PAGE_SIZE - A306_D4_PAGE_BYTES) / 4U)
#define A306_D4_PAGE_FENCE_DW   73U

/*
 * The VFD group, which 2c left at zero and which fd3 never leaves at zero.
 *
 * 2c writes dword 0x2240 as 0 and then 0x2242..0x2245 as four zeros. Read
 * against a3xx.xml, that is:
 *
 *   0x2240 VFD_CONTROL_0        = 0   TOTALATTRTOVS 0, PACKETSIZE 0,
 *                                     STRMDECINSTRCNT 0, STRMFETCHINSTRCNT 0
 *   0x2241 VFD_CONTROL_1        never written (reset 0)
 *   0x2242 VFD_INDEX_MIN        = 0
 *   0x2243 VFD_INDEX_MAX        = 0
 *   0x2244 VFD_INSTANCEID_OFFSET= 0
 *   0x2245 VFD_INDEX_OFFSET     = 0
 *   0x2246 VFD_FETCH(0)         never written
 *   0x2266 VFD_DECODE(0)        never written
 *   0x227e VFD_VS_THREADING_THRESHOLD  never written
 *
 * fd3_emit_vertex_bufs() (fd3_emit.c:376) emits every one of those on the way
 * to a draw, and when the shader takes no attributes at all it emits a
 * const-fill fetch anyway, under this comment:
 *
 *     hw doesn't like to be configured for zero vbo's, it seems:
 *     if (last < 0) {
 *        just recycle the shader bo, we just need to point to *something* valid
 *        struct fd_bo *dummy_vbo = vp->bo;
 *
 * with FETCHSIZE 0, TOTALATTRTOVS 1, PACKETSIZE 2 and one decode instruction
 * (CONSTFILL | WRITEMASK 1 | VFMT_8_UNORM | SHIFTCNT 1 | LASTCOMPVALID).
 * So "zero vbo's" is the one configuration the hardware is documented not to
 * like, and it is exactly the configuration this driver has been drawing with
 * since 2c. A VFD with zero fetch and zero decode instructions has nothing to
 * hand the vertex shader; the draw still retires, because a draw that produces
 * no primitive is not an error.
 *
 * Values composed from a3xx.xml bitfields (python, not by hand):
 *
 *   CONTROL_0  TOTALATTRTOVS 0:17=1  PACKETSIZE 18:21=2
 *              STRMDECINSTRCNT 22:26=1  STRMFETCHINSTRCNT 27:31=1
 *   CONTROL_1  MAXSTORAGE 0:3=1  REGID4VTX/REGID4INST 0 (r0)
 *   FETCH(0)   FETCHSIZE 0:6=0  BUFSTRIDE 7:15=0  STEPRATE 24:31=1
 *   DECODE(0)  WRITEMASK 0:3=1  CONSTFILL 4  FORMAT 6:11=0x2c (VFMT_8_UNORM)
 *              REGID 12:19=0  SHIFTCNT 24:28=1  LASTCOMPVALID 29
 *   THRESHOLD  REGID_THRESHOLD 0:3=15  REGID_VTXCNT 8:15=0
 *
 * SWAP (22:23) is 0 rather than fd3's XYZW: with FETCHSIZE 0 and CONSTFILL the
 * decode reads no bytes, and kIr3CopyConst's first instruction overwrites
 * r0.xyzw from c0 before anything reads it, so the field cannot affect this
 * draw. It is left at 0 rather than copied because the a3xx_color_swap enum
 * is not in a3xx.xml and its value would otherwise be a guess.
 *
 * The fetch address must be *something valid* even at FETCHSIZE 0, so it is
 * the status page -- the one address this driver has proved the GPU can reach.
 */
#define A3XX_VFD_CONTROL_0          (0x2240U)
#define A3XX_VFD_INDEX_MIN          (0x2242U)
#define A3XX_VFD_FETCH_0            (0x2246U)
#define A3XX_VFD_DECODE_0           (0x2266U)
#define A3XX_VFD_VS_THREADING       (0x227eU)

/*
 * b333: every one of these is fd3's zero-attribute group (fd3_emit.c:458-500),
 * field by field, and exactly two of them were wrong. Both are `regid` fields
 * that fd3 fills with the "no register" sentinel and we filled with 0:
 *
 *   regid(num, comp) = (num << 2) | (comp & 3)   (instr-a3xx.h:489)
 *   regid(63, 0)     = 0xFC                      = INVALID_REG
 *
 *   VFD_CONTROL_1.REGID4VTX     16:23   fd3 0xFC   ours 0x00
 *   VFD_CONTROL_1.REGID4INST    24:31   fd3 0xFC   ours 0x00
 *   VFD_VS_THREADING.REGID_VTXCNT 8:15  fd3 0xFC   ours 0x00
 *
 * and regid(0,0) is r0.x -- the register this vertex shader writes as its clip
 * position. So we were telling the VFD to deliver the vertex id, the instance
 * id and the vertex count into r0, three writers on the shader's own output,
 * while the shader declares no inputs at all. That is a plausible way to leave
 * a vertex packet waiting, and it is the only field-level difference left
 * between our group and the reference.
 *
 * Note the contrast that makes this the interesting one: VFD_DECODE(0).REGID
 * *is* 0 in fd3, and correctly so -- the const-fill attribute is deliberately
 * delivered to r0. The sentinel belongs to the sysvals only.
 *
 * Everything else already matched:
 *   VFD_CONTROL_0  TOTALATTRTOVS 1, PACKETSIZE 2, DECCNT 1, FETCHCNT 1
 *   VFD_FETCH(0)   FETCHSIZE 0, BUFSTRIDE 0, INDEXCODE 0, STEPRATE 1
 *   VFD_DECODE(0)  CONSTFILL, WRITEMASK 1, FORMAT 0x2C (VFMT_8_UNORM),
 *                  SWAP 0, REGID 0, SHIFTCNT 1, LASTCOMPVALID
 *   THRESHOLD      REGID_THRESHOLD 15
 */
#define A306_D4_VFD_CTL0            0x08480001U
#define A306_D4_VFD_CTL1            0xfc000001U
#define A306_D4_VFD_FETCH           0x01000000U
#define A306_D4_VFD_DECODE          0x21000b11U
#define A306_D4_VFD_THRESH          0x0000fc0fU

/*
 * b428 -- the same three registers configured for a REAL fetch, derived from
 * fd3_emit_vertex_bufs() (fd3_emit.c:411-431) rather than adjusted by hand.
 *
 * The zero-attribute group above is fd3's fallback for "the shader declares no
 * inputs": CONSTFILL on, FETCHSIZE 0, FORMAT 8_UNORM, REGID 0, SHIFTCNT 1,
 * TOTALATTRTOVS 1. Every draw in this project has used it, which is why every
 * vertex came from a constant.
 *
 * fd3's real path, for one float32x2 attribute in r1:
 *
 *   FETCH    FETCHSIZE(fs - 1) = 7     fs is the BLOCK SIZE IN BYTES (8)
 *            BUFSTRIDE(elem->src_stride) = 8
 *            INDEXCODE(j) = 0          STEPRATE(1) = 1
 *   DECODE   CONSTFILL OFF            <- the one bit that selects fetch
 *            WRITEMASK(compmask) = 3   x and y
 *            FORMAT(VFMT_32_32_FLOAT) = 1
 *            REGID(regid(1,0)) = 4
 *            SHIFTCNT(fs) = 8          the doc says it is the byte size:
 *                                      FLOAT_32_32_32 is 12, BYTE_8 is 1
 *            LASTCOMPVALID
 *   CTL0     TOTALATTRTOVS(total_in) = 2, PACKETSIZE 2, DECCNT 1, FETCHCNT 1
 *
 * The two things worth stating because they are easy to get wrong and were:
 *
 *   - FETCHSIZE is bytes-1 and SHIFTCNT is bytes. The first is "how much to
 *     read minus one", the second is "how big it is" -- same quantity, two
 *     conventions, adjacent fields.
 *   - DECODE.CONSTFILL must be CLEAR. It is bit 4, and with it set the fetch
 *     never happens no matter what FETCHSIZE says.
 *
 * SWAP stays 0 and INT stays 0: the attribute is f32 and there is no channel
 * permutation to express, so a guessed enum value would be a second variable.
 */
#define A306_D4_VFD_CTL0_FETCH      0x08480002U
#define A306_D4_VFD_FETCH_ATTR      0x01000407U
#define A306_D4_VFD_DECODE_ATTR     0x28004043U


/*
 * PC_PRIM_VTX_CNTL (0x21ec) is not a primtype register, and 2c's 9 is not a
 * primtype. a3xx.xml gives it:
 *
 *   STRIDE_IN_VPC       0:4    POLYMODE_FRONT_PTYPE 5:7
 *   POLYMODE_BACK_PTYPE 8:10   POLYMODE_ENABLE      12
 *   PRIMITIVE_RESTART   20     PROVOKING_VTX_LAST   25     PSIZE 26
 *
 * so 9 is STRIDE_IN_VPC = 9, and nothing else: the VPC is told every vertex
 * carries nine vec4 slots to the fragment stage. fd3's value for a shader with
 * no varyings is `align(fp->total_in, 4) / 4` = **0**, plus the rasterizer's
 * polygon modes.
 *
 * 2c's comment says "PRIMTYPE uses the same enum as the PM4 VGT_DRAW_INITIATOR,
 * so 9 is POINTLIST" -- there is no PRIMTYPE field here at all.
 *
 * b332: the full fd3 value, not just the stride. fd3_emit.c:646 builds
 *   rasterizer.pc_prim_vtx_cntl  (fd3_rasterizer.c:78)
 *     = POLYMODE_FRONT_PTYPE(fd_polygon_mode(fill)) | POLYMODE_BACK_PTYPE(same)
 *     = PC_DRAW_TRIANGLES 2 at 5:7 and at 8:10  = 0x240
 *   | STRIDE_IN_VPC(align(fp->total_in,4)/4)     = 0 for no varyings
 *   | PROVOKING_VTX_LAST only if !flatshade_first (gallium's default is true)
 * and PC_DRAW_TRIANGLES is 2 in adreno_common.xml. So the reference value for
 * this shader pair is 0x240, and 2c has been sending 9 -- stride nine with
 * polymode "points" -- which is not a value fd3 ever writes.
 */
#define A306_D4_PRIMVTX_FD3         (0x240U)

/*
 * b610 -- STRIDE_IN_VPC 2, and the reference is the reason it is not 1.
 *
 * a3xx.xml:1072-1078 documents the field and then warns about exactly the
 * value this driver has been writing:
 *
 *     STRIDE_IN_VPC: ALIGN(next_outloc - 8, 4) / 4
 *     (but, in cases where you'd expect 1, the blob driver uses 2,
 *      so possibly 0 (no varying) or minimum of 2)
 *
 * The formula gives 1: one varying at OUTLOC 8 is a vec4, so next_outloc is
 * 12 and ALIGN(12 - 8, 4) / 4 = 1. The driver wrote the formula's answer.
 * The note says the blob never does -- 0 for no varying, and a MINIMUM OF 2
 * otherwise. A field whose legal values are {0} U [2, 31] and which was
 * handed 1 is a request the VPC cannot honour, and a VPC that cannot
 * assemble its varying block is a wait, not a fault.
 *
 * THAT IS THE SHAPE THE CAPTURE SHOWS. b605, b608 and b609 all wedge on the
 * first draw that carries this wiring, with `fault 0x00000000 int0
 * 0x00000000` and `VPC,SP,HLSQ` busy -- no fault, rptr frozen at 8400.
 *
 * b603 wrote 0x241 and b609 wrote 0x241 with a corrected A_REGID, and the
 * wedge was identical both times. So the wedge does not depend on WHICH
 * register is exported -- which is what a wrong stride predicts, because the
 * stride is wrong for every register.
 *
 * STRIDE_IN_VPC is bits 0:4, so 2 is 0x242 and does not disturb
 * POLYMODE_FRONT/BACK_PTYPE at 5:7 and 8:10.
 *
 * This is a separate define rather than an edit to A306_D4_PRIMVTX_FD3 because
 * every draw in this driver except the band must keep 0x240: the value is
 * part of b332's evidence and changing it in place would silently re-open a
 * question that took three boots to close.
 */
#define A306_D4_PRIMVTX_FD3_VARYING (0x242U)

/*
 * The initiator's PRIM_TYPE, as 2d has always sent it: 9.
 *
 * fd3's own draw path sends DI_PT_POINTLIST from its primtypes[] table, and
 * sends 9 only in one place (fd3_draw.c:85): `primtype = DI_PT_POINTLIST_PSIZE`
 * when the vertex shader writes gl_PointSize. If 9 *is* POINTLIST_PSIZE, then
 * this draw has been asking the pipe to take its point size from a vertex
 * register: SP_VS_PARAM_REG is 0, so PSIZEREGID is r0, and kIr3CopyConst fills
 * r0 from c0 -- x = -0.96875. A negative point size clamps to the minimum, which
 * is sub-pixel, and a sub-pixel point covers nothing. That is the same failure
 * signature as GRAS_SU_POINT_MINMAX's 0x0010, from a different register.
 *
 * 1 is POINTLIST in every freedreno primtype table this file has been able to
 * read (fd3_screen.c maps PIPE_PRIM_POINTS to it); the numeric enum itself has
 * not been read, so step 1 tests it rather than assuming it.
 */
#define A306_DI_ONE_POINT_ALT       (1U | (2U << 6) | (1U << 14))

static const char *const kOP2D4What[A306_D4_STEPS] = {
	"b348: calibration into the ladder buffer",
};

struct op2_c3_sysmem {
	bool     ran;
	uint32_t firstPixel;    /* first step whose draw changed the target, ~0 */
	uint32_t attempted;
	uint32_t hits[A306_D4_STEPS];
	uint32_t redAt[A306_D4_STEPS];
	uint32_t landed[A306_D4_STEPS];
	uint32_t confirmLanded;
	uint32_t confirmHits;
	uint32_t confirmRedAt;
	/*
	 * The status-page draw is not a ladder step: it asks a different
	 * question (where does the RB write) and its result must not be
	 * published as a step index, because the confirmation draw keys off
	 * one and would repeat a state that was never measured.
	 */
	bool     pagePixel;
} gOP2C3Y;

/*
 * b364 -- where to put one CP_MEM_WRITE inside the drawing submission, in
 * dwords from the target base. ~0 means "no probe".
 *
 * b363 tried to prove the target reachable by emitting three target writes and
 * four status-page fences as a stream of seven consecutive CP_MEM_WRITEs. The
 * CP consumed all 21 dwords (`rptr 98->119`, exactly `w`) and then wedged:
 * `me=0x20000000`, `fences 0/4`, and the page draw behind it could not even be
 * submitted (`rptr 144->144`, `idle=0`). That is b347/b348's documented failure
 * -- a long run of nothing but mem writes wedges the ME -- reproduced by
 * ignoring this file's own rule ("keep probes short and mixed").
 *
 * So the probe becomes ONE write, placed inside the full 144-dword mixed
 * stream that b362 ran 4/4 twice. It costs three dwords and cannot become a
 * burst, and the submission it rides in is the one shape this driver has
 * repeatedly proved it can run.
 */
static uint32_t gOP2C3TargetProbeDw = ~0U;

/*
 * Wait for the CP to be idle, not merely halted.
 *
 * b316's first rung landed zero fences -- not even the one before the draw --
 * and left RPTR at 128 while the stream ended at 48. In-order execution makes
 * that unambiguous: the submission never ran, so the question is about the
 * re-arm, not about the 3D pipe. The halt bit stops the ME but not the PFP,
 * and the rewind is a write to the CP's own pointer: writing it while the
 * fetcher is still in flight loses it. Every earlier submission had a fence
 * poll loop and an IOLog between the previous stream and the rewind, which is
 * tens of milliseconds of accidental settling time; the ladder's first rung
 * follows 2c immediately and has none.
 *
 * So wait on the bit that means it, bounded, and report it.
 */
static uint32_t
op2_gpu_idle(volatile uint32_t *gpu, uint32_t ms)
{
	for (uint32_t i = 0; i < ms; i++) {
		if ((op2_rd(gpu, AXXX_CP_ME_CNTL) & CP_ME_CNTL_BUSY) == 0) {
			return 1U;
		}
		IODelay(1000);
	}
	return 0U;
}


/*
 * Appending to the ring, which is the only thing this ring has ever actually
 * wanted -- and the reason b316/b317/b318 all failed.
 *
 * THE MISTAKE, in one line: on a ring that has already been used, writing
 * CP_RB_WPTR = 0 does not rewind anything. The CP compares WPTR against RPTR,
 * and 0 is *below* 112, so it reads the difference as a wrap of nearly the
 * whole ring. It then walks ring[112..8191] and ring[0..112] before it stops
 * -- executing 2c's own stream a second time on the way through. b316's
 * "RPTR=128, zero fences", b317's "wptr=51, zero fences" and b318's
 * "start=112, fences 0/3" are all that same walk: the stream under test was
 * never at the head of the queue, so nothing it asked for happened.
 *
 * Why 2b/2c survived the identical write: they run on a fresh ring whose tail
 * beyond the stream is zero-filled, and a zero dword is a harmless one-dword
 * no-op (type 0, count 0). The wrap was always happening; it only became
 * visible once something had to read the result.
 *
 * Two hard rules follow, and neither is negotiable:
 *
 *   1. WPTR never goes backwards. Append at WPTR, add the stream length,
 *      write WPTR back. WPTR is our own last write and it reads back (b318
 *      logged wptr=163 after writing 163), so it is the high-water mark --
 *      no driver state needed, and correct across functions.
 *
 *   2. Never clear CP_RB_CNTL.NO_UPDATE on this ring. b318's rewind B did
 *      exactly that, and NO_UPDATE is the bit that says "the read pointer
 *      lives in this register, not in memory". Clearing it moves the
 *      hardware's read-pointer writeback to CP_RB_RPTR_ADDR -- which the
 *      driver has never programmed, so it is 0. That experiment asked the CP
 *      to write its read pointer into physical address 0.
 *
 * Append at WPTR exactly, with no alignment rounding: the previous stream
 * ended on a packet boundary, so WPTR *is* a packet boundary, and padding to
 * a 16-dword line would leave stale dwords in the gap for the fetcher to
 * execute -- which is b307's "started mid-packet" again.
 */
static uint32_t
op2_gpu_ring_append(volatile uint32_t *gpu, uint32_t need, uint32_t *rptr)
{
	uint32_t wptr = op2_rd(gpu, AXXX_CP_RB_WPTR);
	uint32_t rp = op2_rd(gpu, AXXX_CP_RB_RPTR);

	/*
	 * b530 -- THE RANGE CHECK HAS TO COME BEFORE THE ADDITION.
	 *
	 * `wptr + need > A306_RB_CP_DWORDS` is an unsigned sum of a value that
	 * is supposed to be inside the ring. When WPTR has left the ring the
	 * sum wraps: 0xFFFFFF00 + 780 is 0x2C, which is not greater than 16384,
	 * so this function returned 0xFFFFFF00 as a valid append position and
	 * the caller wrote the stream at `ring + 0xFFFFFF00`. That is a wild
	 * kernel write, and it is the same shape as the b515 sentinel: a bound
	 * that is checked in a form the fault can step around.
	 *
	 * Both pointers are therefore range-checked as they are, before any
	 * arithmetic, and a pointer outside the ring is refused with its value
	 * on the record. The recovery belongs one level up, in
	 * op2_c3_ring_resync(), because it needs to know the ring is being
	 * re-established rather than merely that this append did not fit.
	 */
	if (wptr >= A306_RB_CP_DWORDS || rp >= A306_RB_CP_DWORDS) {
		IOLog("OP2 GPU8916 C3Y: b530 ring pointer out of range: "
		    "WPTR=%u RPTR=%u ring %u - refusing the append\n",
		    wptr, rp, A306_RB_CP_DWORDS);
		*rptr = rp;
		return ~0U;
	}

	/*
	 * WPTR should be at or ahead of RPTR. If it is not, the ring is in a
	 * state this driver did not intend -- report it rather than pick one
	 * and hope, because appending behind RPTR is the wrap that caused all
	 * three of the failed boots.
	 */
	if (wptr < rp) {
		IOLog("OP2 GPU8916 C3Y: ring inconsistent: WPTR=%u < RPTR=%u "
		    "- appending at RPTR\n", wptr, rp);
		wptr = rp;
	}
	if (need > A306_RB_CP_DWORDS - wptr) {
		IOLog("OP2 GPU8916 C3Y: ring full: WPTR=%u + %u > %u\n",
		    wptr, need, A306_RB_CP_DWORDS);
		*rptr = rp;
		return ~0U;
	}
	*rptr = rp;
	return wptr;
}

/*
 * b528 -- EVERY PUBLISH OF WPTR GOES THROUGH HERE, AND SAYS SO.
 *
 * b527 took zero wraps, so nothing inside op2_c3_ring_wrap ran and the boot
 * could not say how the ring reached WPTR=74244 on a 16384-dword ring. The
 * answer has to be upstream: op2_gpu_ring_append REFUSES an append that does
 * not fit and does not touch the pointer, so the value that killed the ring
 * was written by one of the callers below -- and until now not one of them was
 * on the record.
 *
 * Each site keeps its own label, so a log line names the publisher rather than
 * merely reporting that some publisher existed:
 *
 *   sub-a, sub-b, sub-c   the three staged submission paths
 *   sysmem-a, sysmem-b    op2_c3_sysmem_run's two publishes
 *   timed                 op2_c3_timed_run
 *   rect                  the panel rectangle counter
 *   ib                    the C3 indirect-buffer submit
 *
 * The first 24 publishes print unconditionally -- the start of the ring's life
 * is where the progression is readable -- and an out-of-range publish prints
 * always, however many there have been. That is the one line this boot exists
 * to catch: a WPTR past A306_RB_CP_DWORDS, which the CP can never consume and
 * which op2_c3_ring_wrap will then decline to wrap for the rest of the boot.
 *
 * Instrumentation only: the write still happens, unchanged, after the log.
 */
static void
op2_ring_publish(volatile uint32_t *gpu, uint32_t w, const char *who)
{
	static uint32_t n;
	uint32_t rp = op2_rd(gpu, AXXX_CP_RB_RPTR);
	int bad = (w > A306_RB_CP_DWORDS);

	if (bad || n < 24U) {
		IOLog("OP2 GPU8916 C3Y: b528 PUBLISH %s w %u rptr %u ring %u%s\n",
		    who, w, rp, A306_RB_CP_DWORDS, bad ? " OUT-OF-RANGE" : "");
		n++;
	}
	op2_wr(gpu, AXXX_CP_RB_WPTR, w);

	/*
	 * b530 -- DOES THE REGISTER KEEP WHAT WE WROTE?
	 *
	 * b528 put every publish on the record and proved none of them was out
	 * of range, yet the register later reads 74244 on a 16384-dword ring --
	 * and 74244 is the SAME NUMBER in b526, b527 and b529, three boots with
	 * different histories. A value that does not depend on history is not a
	 * value our appends produced.
	 *
	 * The only way to settle that is to read the register back after
	 * writing it. If it returns what we wrote, the register is ours and the
	 * later 74244 was written by something else (the CP writing back
	 * despite CP_RB_CNTL.NO_UPDATE, which is the remaining candidate). If it
	 * returns something else, then every `start` this driver has ever
	 * computed came from a register that does not hold what we put in it,
	 * and the ring accounting has been wrong at the source the whole time.
	 *
	 * Eight reports, because the first divergence is the finding and the
	 * rest are the same fault repeating.
	 */
	{
		static uint32_t drift;
		uint32_t back = op2_rd(gpu, AXXX_CP_RB_WPTR);

		if (back != w && drift < 8U) {
			IOLog("OP2 GPU8916 C3Y: b530 DRIFT %s wrote %u read %u "
			    "rptr %u (%u)\n", who, w, back,
			    op2_rd(gpu, AXXX_CP_RB_RPTR), drift + 1U);
			drift++;
		}
	}
}

/*
 * One step's stream: the b313 head, then the step's register groups, then the
 * draw. Shared by the ladder and by the confirmation draw so that "the same
 * state at a different address" is literally the same code.
 *
 * `step` is cumulative: everything a lower-numbered step added is still written
 * by this one. The register file persists between submissions, so a step that
 * omits its predecessor's writes would still inherit them -- but writing them
 * again keeps each step readable on its own, which is what makes the log
 * quotable.
 *
 * THREE fences per step, not two. b316 could only say "nothing landed", which
 * left the submission mechanism and the state groups indistinguishable. One
 * fence right after the primer, one after the state, one after the draw turns
 * that into: 0/3 the submission never started, 1/3 the state group killed the
 * pipe, 2/3 CP_DRAW_INDX did, 3/3 the draw retired.
 *
 * THE HEAD IS PRIMER-FIRST, AND THAT IS NOW THE WHOLE STORY. b313 learned
 * "the first packet the CP executes after a rewind must be a type-0 register
 * write" and bought it with a 16-dword dead line, because a rewind made the
 * fetcher prefetch a line that was then consumed without executing. The ring
 * is now appended, not rewound (see op2_gpu_ring_append), so there is no
 * prefetch to pay for and no dead line: execution begins at this stream's
 * first dword. A dead line here would be worse than useless -- it would put a
 * type-3 fence first, which is exactly the shape b309/b310/b311 wedged on.
 */
static uint32_t
op2_c3_shader_bind(uint32_t *ring, uint32_t w, uint32_t shaderPhys)
{
	/*
	 * b394 -- the first four dwords of fd3's program emit, which this
	 * function has never written.
	 *
	 * fd3_program_emit (fd3_program.c:228) opens with HLSQ_CONTROL_0..3 and
	 * puts two bits in CONTROL_0 that are neither decoration nor
	 * diagnostics:
	 *
	 *   SPSHADERRESTART     bit 9   -- "we have updated the shader"
	 *   SPCONSTFULLUPDATE   bit 29  -- "we have updated the constants"
	 *
	 * The XML's own comment on them (fd3_program.c:230-234) is that they
	 * flush the SP's caches and are only needed when a program or a
	 * constant block has just been written. This driver has updated both
	 * on every boot since b343 and has never set either bit at the point
	 * where it matters, and the draw submission -- which is where fd3 sets
	 * them -- has never written HLSQ_CONTROL_0 at all.
	 *
	 * A306_HLSQ0 already carries bit 4 (FSTHREADSIZE = FOUR_QUADS), bit 6
	 * (FSSUPERTHREADENABLE), bit 9 and bit 29, i.e. exactly fd3's value for
	 * this register, so this is the same constant stage 2b uses and not a
	 * new one.
	 */
	{
		const uint32_t v[4] = {
			A306_HLSQ0_KICK, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
		};

		w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
	}

	const uint32_t vs[3] = {
		(0U << 0) | op2_vs_ctrl0_mode() | (1U << 4) | (1U << 10) |
		    (0U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* VS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) |
		    (A306_VS_TOTAL_IN << 24),                 /* VS_CTRL1 */
		(0U << 0) | (0xFCU << 8),                         /* VS_PARAM */
	};
	const uint32_t vso[2] = { 0U, shaderPhys };   /* OBJ_OFFSET, OBJ_START */
	/*
	 * b516 -- arm 3 points the FS at its own page with OBJ_OFFSET 0, which
	 * is the only arm where the hand-decoded SHADEROBJOFFSET field is not
	 * part of the question.
	 */
	/*
	 * b536 -- arm 14 is arm 3's BYTES, delivered in a different
	 * SUBMISSION. Same OBJ_OFFSET 0, same OBJ_START = the FS's own page,
	 * same kIr3CopyConst in the block-6 upload, same page contents. The
	 * only thing that moves is where the stream ends: arm 3's bind is
	 * inside the drawing submission, arm 14's is a submission of its own
	 * with no draw in it.
	 *
	 * That is why 14 is added HERE rather than given its own addressing:
	 * a second change would leave the boot unable to say which one
	 * mattered, and arm 3 already measured the address.
	 */
	/*
	 * b550 -- THE REGISTER FINALLY AGREES WITH THE BYTES.
	 *
	 * This is the defect 7.53 named and nobody had fixed: drawPrepare writes
	 * SP_FS_OBJ_START = fShaderFsPhys, and then THIS function -- which runs
	 * after it -- overwrites that register with the SHARED page. So every
	 * boot from b343 on declared the shared page to the fragment stage, and
	 * the FS's own page was filled but never named. b543 and b548 both
	 * changed that page and measured a null about a register that had
	 * already been overwritten.
	 *
	 * The address is also the last one left: b549 wrote the padded program
	 * at shared + 1000, which is where the bind's own declaration
	 * (SHADEROBJOFFSET 123, entry +2) says the fetch lands, and the output
	 * did not move by one value. Page, block-6 upload, bind upload, shared
	 * +984, shared +1000 -- all excluded. What was never tried is declaring
	 * the page the FS's bytes are actually in.
	 *
	 * fsObjOff goes to 0 to match: the program is at offset 0 of that page,
	 * not at 123.
	 *
	 * PREDICTION. The FS page holds kIr3FsPad2XY (nop, nop, mov r0.x<-c0.x,
	 * mov r0.y<-c0.y, end). Entered at instruction 2 -- the entry this
	 * project measured in b547 -- it writes B = c0.x and G = c0.y, and
	 * leaves R and A unwritten.
	 *
	 * c0 is (0.25, 0.5, 0.75, 1.0), so the two channels become 0.25 and
	 * 0.5. WHICH BYTES those land on is not decidable from anything this
	 * project has measured, and the prediction must not pretend it is:
	 *
	 *   0.25 -> 0x40 rounded, 0x3f truncated
	 *   0.50 -> 0x80 rounded, 0x7f truncated
	 *   0.75 -> 0xbf BOTH ways  <-- the only value we have ever seen
	 *
	 * R = 0xbf in every table since b542 is consistent with either rule,
	 * so a boot that produces (0x3f, 0x7f) and a boot that produces
	 * (0x40, 0x80) are both "the register was honoured". What they are
	 * NOT is a mixture: B and G must obey the SAME rule, so 0x3f with
	 * 0x80 is not this program and has to be reported as such.
	 *
	 * Either way the signature is unmistakable: B and G stop being the
	 * 00/ff patchwork and become two uniform values near a quarter and a
	 * half, while R and A stay the patchwork. No table this project has
	 * taken contains such a dword.
	 *
	 * If nothing moves, the FS's address register is inert and the
	 * fragment stage is not addressable at all, which is a far stronger
	 * statement than any null so far.
	 *
	 * GUARD: the page is allocated by drawPrepare, and this bind runs before
	 * the first draw. A zero physical address is not a page, so fall back to
	 * the shared page rather than point the SP at 0.
	 */
	const uint32_t fsObjOff = 0U;
	/*
	 * b555 -- gOP2FsDeclStart is how the flip's own bind names page B
	 * without a second copy of this function. It is set immediately
	 * before that one call and cleared immediately after, so the init
	 * bind and every arm's bind keep the value b550 measured.
	 */
	const uint32_t fsObjStart =
	    (gOP2FsDeclStart != 0U) ? gOP2FsDeclStart :
	    ((gOP2ShaderFsPhys != 0U) ? gOP2ShaderFsPhys : shaderPhys);
	const uint32_t fsc[3] = {
		(0U << 0) | op2_fs_ctrl0_mode() | (1U << 4) | (1U << 10) |
		    (1U << 18) | (1U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* FS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) | (63U << 24),   /* FS_CTRL1 */
		(128U << 16) | (fsObjOff << 25),                 /* OBJ_OFFSET */
	};
	const uint32_t len = A306_INSTRLEN;
	const uint32_t hlsq[2] = {
		(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* VS: const 0     */
		(A306_CONSTLEN & 0x3ffU) | (128U << 12) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* FS: const 128   */
	};

	w = op2_c3_type0(ring, w, A3XX_SP_VS_CTRL_REG0, vs, 3);
	w = op2_c3_type0(ring, w, A3XX_SP_VS_OBJ_OFFSET_REG, vso, 2);
	w = op2_c3_type0(ring, w, A3XX_SP_VS_LENGTH_REG, &len, 1);
	w = op2_c3_type0(ring, w, A3XX_SP_FS_CTRL_REG0, fsc, 3);
	w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG + 1U, &fsObjStart, 1);
	{
		/* b544 -- same value as drawPrepare: the FS count is one register. */
		const uint32_t fslen = A306_FS_LEN_NOW;
		w = op2_c3_type0(ring, w, A3XX_SP_FS_LENGTH_REG, &fslen, 1);
	}
	w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, hlsq, 2);

	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS, CP_STATE_TYPE_SHADER,
	    0, A306_INSTRLEN, kIr3CopyConst, 10);
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS, CP_STATE_TYPE_CONSTANTS,
	    0, 8, kVsConst, 16);
	/*
	 * b515 -- the SECOND copy of the fragment program. Until now this
	 * always uploaded kIr3CopyConst and nobody could tell whether it
	 * mattered, because the page carried the same bytes. It is the arm-1
	 * carrier: with gOP2FsWhere == 1 or 2 the selected program goes here
	 * and the page keeps kIr3MovOne, so the boot can say which copy the SP
	 * executed. b516 narrows the condition: arms 3 and 4 must leave this
	 * copy at kIr3CopyConst, or their result could be explained by it.
	 */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS, CP_STATE_TYPE_SHADER,
	    0, A306_INSTRLEN,
	    (gOP2FsWhere == 1U || gOP2FsWhere == 2U)
	        ? kOp2FsProgs[gOP2FsProg].prog : kIr3FsPad2XY,
	    10);
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS, CP_STATE_TYPE_CONSTANTS,
	    A306_FS_CONST_DSTOFF, 8, kFsConst, 16);

	return w;
}

/*
 * b521 -- the same bind, in fd3's order. ONE variable: the sequence.
 *
 * b520 measured two things (docs/11 §7.27):
 *
 *   - none of the bind's DECLARATIONS makes the SP reload: arms 10, 11 and
 *     12 (HLSQ stage control, SP_FS_CTRL_REG0/1, both) sit exactly on the
 *     arm-9 baseline with the pipe retiring every fence;
 *   - the bind AS THIS DRIVER ISSUES IT wedges the CP permanently -- arm 13
 *     read fences 0/4 and all 39 later draws read 0/0.
 *
 * What b520 deliberately held constant is the order, and it is inverted
 * against the reference. From fd3_program.c (25.0.7), the non-binning
 * branch, read rather than remembered:
 *
 *   HLSQ_CONTROL_0..3            four dwords; SPSHADERRESTART + CONSTFULLUPDATE
 *   HLSQ_VS_CONTROL, FS_CONTROL  one 2-dword packet
 *   SP_VS_LENGTH_REG
 *   SP_VS_CTRL_REG0, 1, PARAM    three dwords
 *   SP_VS_OBJ_OFFSET_REG, 2      OFFSET then OBJ_START -- the VS latch, last
 *   SP_FS_LENGTH_REG
 *   SP_FS_CTRL_REG0, 1           two dwords, NOT three
 *   SP_FS_OBJ_OFFSET_REG, 2      OFFSET then OBJ_START -- the FS latch, last
 *
 * This driver issues: CTRL_REG0 (+OBJ_OFFSET bundled as dword 3) -> OBJ_START
 * -> LENGTH -> HLSQ. The latch is therefore written BEFORE the length it is
 * supposed to commit, and the stage control arrives after everything else.
 * A latch written before its data is not a latch, and on this part it looks
 * like it deadlocks the CP rather than being ignored.
 *
 * This is the same values in fd3's sequence and nothing else. The three
 * inversions move together because this is the reference implementation, not
 * a bisection of it: a partial reorder can still deadlock and would then say
 * nothing about whether a correct bind can work in a draw at all. If it
 * works, the three moves get separated afterwards.
 *
 * op2_c3_shader_bind() is untouched, so the init stream and every baseline
 * arm stay reproducible across the two boots. Only arm 13 calls this.
 */
static uint32_t
op2_c3_shader_bind_fd3(uint32_t *ring, uint32_t w, uint32_t shaderPhys,
    uint32_t fsObjOff, uint32_t fsObjStart)
{
	const uint32_t hc[4] = {
		A306_HLSQ0_KICK, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
	};
	const uint32_t hlsq[2] = {
		(A306_CONSTLEN & 0x3ffU) | (0U << 12) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* VS: const 0   */
		(A306_CONSTLEN & 0x3ffU) | (128U << 12) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* FS: const 128 */
	};
	const uint32_t vs[3] = {
		(0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
		    (0U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* VS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) |
		    (A306_VS_TOTAL_IN << 24),                 /* VS_CTRL1 */
		(0U << 0) | (0xFCU << 8),                         /* VS_PARAM */
	};
	const uint32_t fsc[2] = {
		(0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
		    (1U << 18) | (1U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* FS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) | (63U << 24),   /* FS_CTRL1 */
	};
	/* fd3 writes OFFSET and START as ONE 2-dword packet, offset first. */
	const uint32_t vso[2] = { 0U, shaderPhys };
	const uint32_t fso[2] = {
		(128U << 16) | (fsObjOff << 25), fsObjStart
	};
	const uint32_t len = A306_INSTRLEN;

	w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, hc, 4);
	w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, hlsq, 2);
	w = op2_c3_type0(ring, w, A3XX_SP_VS_LENGTH_REG, &len, 1);
	w = op2_c3_type0(ring, w, A3XX_SP_VS_CTRL_REG0, vs, 3);
	{
		/* b544 -- same value as drawPrepare: the FS count is one register. */
		const uint32_t fslen = A306_FS_LEN_NOW;
		w = op2_c3_type0(ring, w, A3XX_SP_FS_LENGTH_REG, &fslen, 1);
	}
	w = op2_c3_type0(ring, w, A3XX_SP_FS_CTRL_REG0, fsc, 2);
	w = op2_c3_type0(ring, w, A3XX_SP_VS_OBJ_OFFSET_REG, vso, 2);
	w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG, fso, 2);

	/* The uploads are unchanged: b519 says they are not the program. */
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS, CP_STATE_TYPE_SHADER,
	    0, A306_INSTRLEN, kIr3CopyConst, 10);
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS, CP_STATE_TYPE_CONSTANTS,
	    0, 8, kVsConst, 16);
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS, CP_STATE_TYPE_SHADER,
	    0, A306_INSTRLEN, kIr3CopyConst, 10);
	w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS, CP_STATE_TYPE_CONSTANTS,
	    A306_FS_CONST_DSTOFF, 8, kFsConst, 16);

	return w;
}

/*
 * b344 -- the program, in the SAME submission as the draw.
 *
 * Every draw this project has ever issued ran in a submission that did not
 * contain the shader: stage 2b uploaded the program and the constants in one
 * submission, 2c and 2e/D4 then drew in others. That was never a decision,
 * it is how the stages were built -- 2b exists to answer "does HLSQ accept
 * CP_LOAD_STATE", and the draw path inherited its leftovers.
 *
 * fd3 never works that way. Program, constants, state and draw are emitted
 * into one ring in one batch (fd3_program_emit then fd3_draw), so the SP is
 * never asked to run a program from a previous submission.
 *
 * b344 does not assume the difference matters; it removes it. The bind above
 * is emitted immediately before the HLSQ flush and the draw, so the SP has
 * its program, its object address and its constants in the submission that
 * asks it to run.
 *
 *   a pixel appears   state does not survive a submission boundary here, and
 *                     the whole 2b/2c/2e split was the bug
 *   still nothing     the program is in the right place at the right time
 *                     and the fault is inside the pipe (PC dispatch or the
 *                     VPC route of the position)
 */
static uint32_t
op2_c3_sysmem_stream_d(uint32_t *ring, uint32_t statusPhys, uint32_t step,
    uint32_t numIdx, uint32_t tgtPhys, uint32_t fenceDw0, uint32_t fenceVal0,
    uint32_t drain, uint32_t probe)
{
	uint32_t w = 0;
	const uint32_t f1Dw = fenceDw0 + 1U, f1Val = fenceVal0 + 1U;
	/*
	 * b505 -- TWO EXTRA FENCES, and they are why this stream can say which
	 * packet the CP is parked at.
	 *
	 * The tail after the draw is three waiting packets in order:
	 *
	 *   CP_WAIT_FOR_IDLE            the pipe must go idle
	 *   CP_EVENT_WRITE(ZPASS_DONE)  the Z pass counter must reach its target
	 *   CP_EVENT_WRITE(CACHE_FLUSH) the cache must be flushed
	 *
	 * and then F3. b500-b503 read `F2 landed, F3 not` and could not tell
	 * which of the three held it, because all three sit between the two
	 * fences. b504 tried to remove CP_WAIT_FOR_IDLE and got a null result:
	 * `drain=0` returns at F2 (see the guard further down), so it deleted
	 * the wait, the event, the flush AND F3 -- 11 dwords, 138 -> 127 -- and
	 * the fourth fence dword was still 0xdeadbeef, i.e. never written.
	 * `fences 3/4` there was not a verdict about anything; it counted a
	 * fence that was never emitted.
	 *
	 * The fix is to MOVE the measurement rather than delete the work: put a
	 * fence immediately after each waiting packet, so one boot reports the
	 * whole ladder and no packet is removed from the stream.
	 *
	 *   fences 5/6  (Fa,Fb land)  the CP is past the flush; only F3 missing
	 *   Fa land, Fb not           parked at ZPASS_DONE
	 *   Fa not                    parked at CP_WAIT_FOR_IDLE: the pipe
	 *                             never went idle
	 *
	 * Fa and Fb use fenceDw0+4/+5 so the four-dword group that
	 * op2_c3_sysmem_run counts keeps its exact old meaning -- F0,F1,F2 and
	 * F3-after-the-flush -- and every caller that passes probe=0 gets a
	 * byte-identical stream to b503.
	 */
	const uint32_t faDw = fenceDw0 + 4U, faVal = fenceVal0 + 4U;
	const uint32_t fbDw = fenceDw0 + 5U, fbVal = fenceVal0 + 5U;

	/*
	 * b336 -- two fences after the draw, not one.
	 *
	 * F2 sits between CP_DRAW_INDX and the barrier, F3 behind the barrier.
	 * That pair is what separates the two readings that b334/b335 could
	 * not tell apart, and it does it without trusting an event:
	 *
	 *   F2 missing   the CP never got past CP_DRAW_INDX. The draw itself
	 *                blocks the command processor.
	 *   F2 landed,
	 *   F3 missing   the CP walked past the draw and died at the barrier,
	 *                so the pipe is holding work that never completes.
	 *
	 * CP_MEM_WRITE is the one mechanism in this stream whose behaviour is
	 * already proved -- F0 and F1 land on every boot -- so this asks the
	 * question in the only vocabulary we have that is known to work. It
	 * also retires b334's dependency on PS_DONE_TS: nothing in the a3xx
	 * driver emits that event (fd3_gmem.c uses only CACHE_FLUSH,
	 * HLSQ_FLUSH and ZPASS_DONE), so "PS fired" was never a fact we could
	 * stand on, and "the CP walked past the draw" was resting on it.
	 */
	const uint32_t f2Dw = fenceDw0 + 2U, f2Val = fenceVal0 + 2U;
	const uint32_t f3Dw = fenceDw0 + 3U, f3Val = fenceVal0 + 3U;

	/*
	 * The primer. A type-0 write to a scratch register: one dword of header,
	 * one of payload, and it can do nothing to the pipe. Its job is to be
	 * the first packet the ME executes so that whatever the fetcher does
	 * with the very first line, the first *command* is known-good.
	 */
	{
		const uint32_t zero = 0;

		w = op2_c3_type0(ring, w, A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
	}

	/*
	 * F0 -- the control fence. It sits after the primer and before any state
	 * this step adds, so it answers one question and only one: did the
	 * submission execute at all? Everything below it is a different bug.
	 */
	w = op2_c3_fence(ring, w, statusPhys, fenceDw0, fenceVal0);

	/*
	 * The viewport, at the pixel centre. 64x64, y flipped the way GL wants
	 * it, z mapped 0..1. Base state since b325: b320/b321 measured it and it
	 * changed nothing, so it is no longer a rung.
	 */
	{
		/*
		 * b342: YSCALE is +32, not -32. This is a measurement fix, not
		 * a hypothesis -- see A306_D4_CENTRE_DW. The vertex sits at
		 * NDC y = -31/32, so with the GL-style negative scale the
		 * point lands on row 62 (byte 15872), which is 15 KiB past the
		 * page draw's 1024-byte window: that draw could not have seen
		 * a pixel even if the RB were working perfectly. With +32 it
		 * lands on row 0, the first dword of the target.
		 *
		 * The ladder's 64 KiB windows contain row 62 either way, so
		 * this changes nothing about their reading.
		 */
		/*
		 * b361 -- the geometry is fixed at fd3's clear pass for both
		 * runs; `step` selects a register group instead (see the b361
		 * group below). b360 showed the clear-pass geometry alone is
		 * not enough, so it becomes the most permissive base this
		 * driver has and every later run builds on it.
		 *
		 * The vertex shader's (0.5, 0.5) is used as a window
		 * coordinate directly: a degenerate w cannot kill the
		 * primitive, and a 4092 px point covers the whole 64x64
		 * target from anywhere inside it.
		 */
		const uint32_t vpOne[6] = {
			A306_D4_ZERO_F, A306_D4_ONE_F,
			A306_D4_ZERO_F, A306_D4_ONE_F,
			A306_D4_ZERO_F, A306_D4_ONE_F,
		};
		const uint32_t clip = A306_D4_CLIP_CLEARPASS;

		w = op2_c3_type0(ring, w, 0x2048U, vpOne, 6);
		/*
		 * b360: GRAS_CL_CLIP_CNTL, which this file had never written
		 * -- not in the C3 stream, not at init. fd3 writes it per draw
		 * from the rasterizer state (fd3_emit_state) and resets it to 0
		 * in fd3_emit_restore, so 0 is the value for an ordinary draw
		 * and 0x003b0000 is the value for a clear.
		 */
		w = op2_c3_type0(ring, w, 0x2040U, &clip, 1);
	}

	/* How big the target is, which the RB cannot guess. Base since b325. */
	{
		/*
		 * b424 -- computed from gOP2C3Geom instead of A306_D4_FBDIM.
		 * For kGeom64 this is 64 | 64 << 14 = 0x00100040, the same
		 * value the macro produced, which the boot logs.
		 */
		const uint32_t v = gOP2C3Geom->w |
		    (gOP2C3Geom->h << 14);

		w = op2_c3_type0(ring, w, A3XX_RB_FRAME_BUFFER_DIMENSION, &v, 1);
	}

	/*
	 * The screen scissor and the pitch. This is the one group the 3-step
	 * ladder never actually ran -- its gate was `step >= 3` and there are
	 * only three steps -- so b326 is its first execution.
	 *
	 * b424 -- the bottom-right corner is the target's own last pixel, not
	 * a literal 63,63. A 64x64 target is 0x003f003f either way; the panel
	 * is 479 | 853 << 16 = 0x035501df, and a 63,63 scissor in front of a
	 * 480x854 target would clip a full-panel fill down to its top-left
	 * 64x64 corner -- a silent, partial result that reads exactly like a
	 * working draw.
	 */
	{
		/*
		 * b448 -- the override wins when it is set. b424's reasoning is
		 * unchanged for the default case: the corner is the target's
		 * own last pixel, never a literal 63,63.
		 */
		const uint32_t sw = (gOP2C3ScissorW != 0U) ?
		    gOP2C3ScissorW : gOP2C3Geom->w;
		const uint32_t sh = (gOP2C3ScissorH != 0U) ?
		    gOP2C3ScissorH : gOP2C3Geom->h;
		const uint32_t tl = gOP2C3ScissorX;
		const uint32_t br = (gOP2C3ScissorX + sw - 1U) |
		    ((sh - 1U) << 16);
		const uint32_t v[2] = { tl, br };

		w = op2_c3_type0(ring, w, A3XX_GRAS_SC_SCREEN_SCISSOR_TL, v, 2);
	}
	/*
	 * b359 -- GRAS_SC_WINDOW_SCISSOR_TL/BR (0x2079/0x207a) and
	 * RB_WINDOW_OFFSET (0x210e).
	 *
	 * fd3 writes the window scissor on every draw (fd3_emit.c:671-675) and
	 * this driver has never written it at all -- the screen scissor above
	 * is a different register pair (0x2074/0x2075). The window scissor is
	 * the one that clips fragments to the current bin, and bit 31 of the
	 * TL register (adreno_reg_xy WINDOW_OFFSET_DISABLE) decides whether
	 * RB_WINDOW_OFFSET is added to it.
	 *
	 * Its reset value is unknown to this file, and that is the point: if
	 * it resets to 0,0,0,0 the window is one pixel or none, and every
	 * fragment since b319 has been clipped away *after* rasterisation --
	 * a silent discard that costs the pipe nothing, leaves the target
	 * untouched, and is invisible to every instrument used so far.
	 *
	 * b359 result: the bundle was silent too. A 4092 px point covering the
	 * whole target, with the window scissor and RB_WINDOW_OFFSET written and
	 * both regid sentinels at 0xFC, changed nothing. So the scissor is not
	 * what clips the fragment, the sentinels are not what discards it, and
	 * coverage is not what it lacked. Both writes below are unconditional
	 * from b360 on: they are fd3's per-draw state and they cost 4 dwords.
	 */
	{
		/*
		 * b362 -- fd3's clear pass clears one pixel per draw, so its
		 * window scissor is the single pixel TL(0,1) BR(0,1)
		 * (fd3_gmem.c:255-261). The rectlist run that copies that
		 * clear verbatim keeps its scissor; every other run keeps the
		 * full target, as since b360.
		 */
		const uint32_t vFull[2] = { 0U,
		    (gOP2C3Geom->w - 1U) | ((gOP2C3Geom->h - 1U) << 16) };
		const uint32_t vOne[2] = { 0x00010000U, 0x00010000U };
		const uint32_t *v = (numIdx == A306_D4_RECT_FD3) ? vOne : vFull;
		const uint32_t woff = 0U;

		w = op2_c3_type0(ring, w, 0x2079U, v, 2);
		w = op2_c3_type0(ring, w, 0x210eU, &woff, 1);
	}

	/*
	 * The base -- 2d's eight consecutive RB registers, with BIN_WIDTH folded
	 * in because RB_RENDER_CONTROL is one of them and a separate write
	 * before this packet would be overwritten by it.
	 *
	 * b359 -- MRT0.BUF_BASE's encoding, measured instead of argued.
	 *
	 * The field is `low=4 high=31 shr=5` (a3xx.xml), which reads as
	 * `reg = (addr >> 5) << 4`, i.e. `addr / 2` for a 32-byte-aligned
	 * target. Since b340 this file has written the raw address, on the
	 * strength of fd3's sysmem path using OUT_RELOC (fd3_gmem.c:118)
	 * instead of the packing macro the binning path uses (`:114`). That
	 * reasoning was never measured -- docs/08 says so in as many words
	 * ("settled, and not by argument") -- and if the field really is
	 * packed, a raw write is decoded as `(reg >> 4) << 5` = `addr * 2`.
	 *
	 * The RB would then write four bytes per pixel into memory nobody
	 * scans, at a 32-bit-truncated address that is still inside RAM, with
	 * no fault and no bus error. That is exactly what four landed fences
	 * plus `changed 0` looks like, and it is the only failure mode left
	 * that survives every other experiment in this file: the draw
	 * retires, 65,536 vertices cost 570x one vertex (b357), and the state
	 * matches fd3 field for field.
	 *
	 *   step 0  packed, (addr >> 5) << 4   the encoding test
	 *   step 1  raw, addr                  the b340-b358 control, same
	 *                                      boot, same state, one field
	 *
	 * b359 result: both silent. Packed cannot be the right encoding and
	 * also produce nothing -- if the field were packed, step 0 would have
	 * been the only run in the project's history to write the target --
	 * so the raw write stays (b340 was right) and the address is not the
	 * fault. The encoding is no longer a rung.
	 *
	 * b382 RE-OPENS IT. Two things b359 did not have:
	 *
	 *   - one submission. b359 ran packed and raw as two rungs in one
	 *     boot, which is b328's confound (three byte-identical rungs went
	 *     3/3 then 2/3) and b367's (two scratch writes ahead of a draw
	 *     turned 4/4 into 0/4). A second submission competing with the
	 *     draw is the one thing this project has measured going wrong
	 *     more often than anything else.
	 *   - the multiplier. b374 sized the wide scan for `addr << 5` (32x)
	 *     and for packed (+32 KiB). Under the XML's own reconstruction
	 *     (`address = field << 5`) a raw write lands at 2x the address,
	 *     which is outside the allocation altogether -- so the 4 MiB
	 *     scan could not have seen it whatever it did. b359's scan was
	 *     smaller still.
	 *
	 * And the defect is visible without any of that: BUF_INFO in this
	 * very packet packs its pitch as `(v>>5)<<17`, BIN_WIDTH packs as
	 * `(v>>5)<<4`, and BUF_BASE -- `low=4 shr=5`, the same shape as
	 * BIN_WIDTH -- is written raw. One field in eight disagrees with the
	 * other seven. That is the same "wrong on its face" standard that
	 * retired BIN_WIDTH=0 at b346.
	 *
	 * So b382 is b380's draw, unchanged, with one field packed. The
	 * sample counter stays armed: it re-proves in the same boot that
	 * fragments reached the RB, so a hit is not attributable to a
	 * different draw.
	 */
	{
		/*
		 * b424 -- BIN_WIDTH and BUF_INFO's pitch are computed from the
		 * geometry, for the reason given at op2_c3_geom. Both are
		 * packed >>5 and both reduce to the old constants for a 64x64
		 * target: 0x20 and 0x00100008.
		 *
		 * They are NOT the same field in the same unit and the
		 * distinction matters here: BIN_WIDTH takes the target's width
		 * in PIXELS (fd3_gmem.c:771 passes pitch/bytes-per-pixel) while
		 * COLOR_BUF_PITCH takes the byte pitch. For a 64-px target both
		 * happen to pack to 2 before the shift, which is exactly why
		 * confusing them has never cost anything before now. At 480 px
		 * and 1920 B they pack to 15 and 60.
		 */
		const uint32_t rbrc = ((gOP2C3Geom->w >> 5) & 0xffU) << 4;
		const uint32_t bufInfo = 8U |
		    (((gOP2C3Geom->pitch >> 5) & 0x7fffU) << 17);
		const uint32_t mrtBase = A306_BUF_BASE(tgtPhys);
		const uint32_t v[8] = {
			A306_RB_MODE_BYPASS,          /* 0x20c0 MODE_CONTROL */
			rbrc,                         /* 0x20c1 RENDER_CNTL   */
			A306_RB_MSAA_ONCE,            /* 0x20c2 MSAA_CONTROL  */
			0U,                           /* 0x20c3 ALPHA_REF     */
			/*
			 * b566 -- the two blend fields. Everything else in this
			 * packet is unchanged, so a boot that differs from b565
			 * differs only here.
			 */
			gOP2BlendOn ? A306_MRT0_CONTROL_BLEND
			            : A306_MRT0_CONTROL,   /* 0x20c4 MRT0.CONTROL */
			bufInfo,                      /* 0x20c5 MRT0.BUF_INFO */
			mrtBase,                      /* 0x20c6 MRT0.BUF_BASE */
			gOP2BlendOn ? A306_MRT0_BLEND_MIX
			            : 0U,              /* 0x20c7 MRT0.BLEND    */
		};

		w = op2_c3_type0(ring, w, 0x20c0U, v, 8);
	}

	/*
	 * b360 -- RB_DEPTH_CONTROL, RB_STENCIL_CONTROL, RB_STENCILREFMASK and
	 * RB_Z_CLAMP, four registers fd3 writes on every batch and this stream
	 * has never written.
	 *
	 * All of them are 0 for a draw with no depth test and no stencil test
	 * (fd3_emit_state writes zsa->rb_depth_control, which is 0 for
	 * ZSA_OFF), and 0 is also what this file has *assumed* they reset to
	 * since b313. That assumption has never been tested, and it is the one
	 * class of defect that fits every measurement so far: a reset value
	 * with Z_TEST_ENABLE set and ZFUNC NEVER, or a stencil FUNC of NEVER,
	 * kills every fragment at the RB while the draw still retires and the
	 * pipe still executes the vertices. From outside that is
	 * indistinguishable from "no fragment ever arrived", which is exactly
	 * the ambiguity b359 could not resolve.
	 *
	 * RB_Z_CLAMP is {0, 1.0f}: fd3's ZSA_OFF value, and the range the
	 * viewport maps z into.
	 */
	{
		const uint32_t zsa[2] = { 0U, 0U };
		const uint32_t zclamp[2] = { 0U, 0x3f800000U };

		w = op2_c3_type0(ring, w, 0x2100U, zsa, 1);   /* DEPTH_CONTROL   */
		w = op2_c3_type0(ring, w, 0x2104U, zsa, 1);   /* STENCIL_CONTROL */
		w = op2_c3_type0(ring, w, 0x2108U, zsa, 2);   /* STENCILREFMASK  */
		w = op2_c3_type0(ring, w, 0x2114U, zclamp, 2);/* Z_CLAMP_MIN/MAX */
	}

	/*
	 * b361 run 0 -- GRAS_SC_CONTROL (0x2072), one register.
	 *
	 * This is the prime suspect left, and it is a single field that no
	 * experiment in this file has ever touched. GRAS_SC_CONTROL carries
	 *
	 *   RENDER_MODE   bits 4..7   RB_RENDERING_PASS(0) | RB_TILING_PASS(1)
	 *                             | RB_RESOLVE_PASS(2)   (adreno_common.xml)
	 *   MSAA_SAMPLES  bits 8..11
	 *   RASTER_MODE   bits 12..15
	 *
	 * fd3 writes it on every batch -- RENDER_MODE(RB_RENDERING_PASS) |
	 * MSAA_SAMPLES(MSAA_ONE) | RASTER_MODE(0) in fd3_emit_restore
	 * (fd3_emit.c:850), and again on each side of its binning pass
	 * (fd3_gmem.c:645, :893). The C3 stream has never written it, so every
	 * draw this project has submitted ran with the hardware's reset value
	 * of RENDER_MODE.
	 *
	 * If that reset value is RB_TILING_PASS, GRAS hands fragments to the
	 * binning path instead of to the RB: no binning pass was ever run, no
	 * bin data exists, and the render target is never written -- while the
	 * draw still retires, the pipe still executes every vertex, and every
	 * fence still lands. That is a complete explanation of b319-b360 and
	 * it costs three dwords to test.
	 */
	{
		const uint32_t sc = 0U;   /* RENDERING_PASS | MSAA_ONE | RASTER_MODE 0 */

		w = op2_c3_type0(ring, w, 0x2072U, &sc, 1);
	}

	/*
	 * b361 run 1 -- the rest of fd3_emit_restore's set that this stream has
	 * never written.
	 *
	 * Not a hypothesis, an assumption being closed: every one of these is a
	 * register fd3 writes on every batch and this file has never written,
	 * so each has been running on its reset value since b313 and the file
	 * has quietly assumed that value was benign. They are grouped because
	 * none of them is individually likely -- GRAS_SU_MODE_CONTROL's cull
	 * bits do not apply to a point, RB_BLEND_RED is only read when blending
	 * is on, and the rest are 0 -- and because run 0 has already isolated
	 * the one that is likely.
	 *
	 *   GRAS_CL_GB_CLIP_ADJ     0x2044  0     (fd3_emit.c:861)
	 *   GRAS_SU_MODE_CONTROL    0x2070  0     cull off, poly offset off
	 *   GRAS_SU_POLY_OFFSET_*   0x206c  0, 0
	 *   PC_VERTEX_REUSE_BLOCK   0x21ea  0x0b  (fd3_emit.c:848)
	 *   PC_RESTART_INDEX        0x21ed  0xffffffff
	 *   PC_VSTREAM_CONTROL      0x21e4  0
	 *   RB_BLEND_RED..ALPHA     0x20e4  0, 0, 0, 0x3f8000ff
	 *   HLSQ_CONST_*PRESV_RANGE 0x2206  0, 0
	 *   VPC_VARY_CYLWRAP_0/1    0x228a  0, 0
	 */
	if (step >= 1U) {
		const uint32_t zero = 0U;
		const uint32_t one[2] = { 0U, 0U };
		const uint32_t reuse = 0x0000000bU;
		const uint32_t restart = 0xffffffffU;
		const uint32_t blend[4] = { 0U, 0U, 0U, 0x3f8000ffU };

		w = op2_c3_type0(ring, w, 0x2044U, &zero, 1);
		w = op2_c3_type0(ring, w, 0x2070U, &zero, 1);
		w = op2_c3_type0(ring, w, 0x206cU, one, 2);
		w = op2_c3_type0(ring, w, 0x21eaU, &reuse, 1);
		w = op2_c3_type0(ring, w, 0x21edU, &restart, 1);
		w = op2_c3_type0(ring, w, 0x21e4U, &zero, 1);
		w = op2_c3_type0(ring, w, 0x20e4U, blend, 4);
		w = op2_c3_type0(ring, w, 0x2206U, one, 2);
		w = op2_c3_type0(ring, w, 0x228aU, one, 2);
	}

	/*
	 * The format the FS's colour is in. Separate from VPC below because
	 * b320/b321 wrote them as one group and the group hung the draw; two
	 * writes that can each stop the pipe must be two rungs.
	 *
	 * 8 is RB_R8G8B8A8_UNORM, and SP_FS_IMAGE_OUTPUT_REG.MRTFORMAT takes
	 * the same a3xx_color_fmt enum as RB_MRT_BUF_INFO.COLOR_FORMAT --
	 * fd3_fs_output_format() (fd3_format.c) returns fd3_pipe2color() for
	 * everything except the float and L8 special cases.
	 */
	{
		const uint32_t img = 8U;

		w = op2_c3_type0(ring, w, A3XX_SP_FS_IMAGE_OUTPUT_REG, &img, 1);
	}

	/*
	 * VPC's thread assignment. fd3 emits this immediately before the draw
	 * (fd3_program.c:413), so it is state the draw reads, not state that
	 * can be set once at init. PC_PRIM_VTX_CNTL is written separately, as
	 * step 2 -- see A306_D4_PRIMVTX_FD3.
	 */
	{
		/*
		 * b616 -- THE VPC IS TOLD THE VARYING EXISTS.
		 *
		 * b614 (TOTALVSOUTVAR 0) drew 14 of 14; b615 (TOTALVSOUTVAR
		 * 1, everything else identical) wedged. So the SP declaring
		 * one varying is exactly what stalls the pipe -- and until
		 * now the VPC was told the opposite:
		 *
		 *   VPC_ATTR 0x2280  TOTALATTR bits 0:8 = 0
		 *   VPC_PACK 0x2281  NUMFPNONPOSVAR bits 8:15  = 0
		 *                    NUMNONPOSVSVAR bits 16:23 = 0
		 *
		 * This write is `{ A306_D4_VPC_ATTR, 0U }`, i.e. the second
		 * dword -- VPC_PACK -- is ZERO, and a3xx.xml:1224-1230 says
		 * its two fields are "always seem to be set to same as
		 * TOTALATTR". The SP was being told "one varying out" while
		 * the interpolator was told "no non-position varyings". A
		 * VPC with no slot to interpolate into, asked to interpolate
		 * one, is a wait -- which is the signature: no fault,
		 * `fault 0 int0 0`, rptr frozen.
		 *
		 * The count is applied ONLY to the band draw, through a
		 * ternary of the same shape as the `pv` select that every
		 * build from b605 to b612 booted with. A global change would
		 * tell the whole 120-arm sweep it has a varying it never
		 * declares -- the mirror of the fault being fixed.
		 *
		 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
		 *   b616 BOOTS and the band's draws retire -> the VPC must be
		 *     told the varying count, and the varying now exists end
		 *     to end: declared in the SP, exported from r0,
		 *     interpolated by the VPC. The export is r0, so the UV is
		 *     the clip position -- check whether the band's colour
		 *     VARIES ACROSS x.
		 *   b616 WEDGES -> the count is not the whole story and the
		 *     next place to look is VPC_VARYING_INTERP / PS_REPL,
		 *     which this driver never writes and whose repl enum has
		 *     no zero value.
		 */
		/*
		 * b617 -- THE INTERPOLATOR'S MODE TABLES, WHICH THIS DRIVER
		 * NEVER WROTE.
		 *
		 * fd3_program.c (the reference, now on disk) emits, in its
		 * RENDER pass and not in its binning pass:
		 *
		 *   VPC_ATTR    TOTALATTR fp->total_in
		 *   VPC_PACK    NUMFPNONPOSVAR/NUMNONPOSVSVAR fp->total_in
		 *   VPC_VARYING_INTERP[0..3]   0x2282..0x2285
		 *   VPC_VARYING_PS_REPL[0..3]  0x2286..0x2289
		 *   SP_FS_FLAT_SHAD_MODE[0..1] 0x22e8/0x22e9
		 *
		 * The last three lines are the interpolator's per-component
		 * mode table, and this driver writes NONE of them. b616
		 * wrote TOTALATTR 1 and the pipe stalled, so the count alone
		 * is not the contract; the table is the other half, and it
		 * had never been written at all.
		 *
		 * THEY ARE CONTIGUOUS. 0x2280..0x2289 is one run --
		 * ATTR, PACK, INTERP[0..3], PS_REPL[0..3] -- so this is a
		 * LENGTH change on the packet that already exists, not a new
		 * call. That distinction is load-bearing: b603/b606/b607
		 * (code added) and b613 (calls removed) all panicked with
		 * x0 0xfffffff007005490, and b608-b612 (immediates only)
		 * all booted. The call count stays at one.
		 *
		 * The non-band path keeps count 2, so every other draw --
		 * the whole 120-arm sweep -- emits byte-for-byte what it
		 * emitted in b616. Only the band draw grows.
		 *
		 * THE VALUES, and they are all zero for this draw:
		 *   INTERP  C0/C1 = SMOOTH (0) for the two components in
		 *           compmask 3; C2..CF stay 0, which is SMOOTH.
		 *           The a3xx_intp_mode enum's zero IS SMOOTH, so
		 *           the reference produces zeros here too.
		 *   PS_REPL all zero -- fd3 only sets it for a varying that
		 *           feeds a point coordinate. (Its enum has no zero
		 *           value, which is why "the enum is invalid" was a
		 *           candidate; the reference says fd3 leaves it 0
		 *           for an ordinary varying, so that candidate dies
		 *           here rather than in a boot.)
		 *
		 * SO THIS IS NOT "WRITE THE RIGHT VALUES" -- IT IS "WRITE
		 * THEM AT ALL". If the pipe runs, the mode table's reset
		 * value was not zero and the VPC was interpolating through
		 * garbage. If it stalls identically, the render-pass
		 * configuration is now complete and the only difference
		 * left from the reference is the BINNING PASS, which is
		 * where the varying DATA is produced and which this driver
		 * has never run.
		 *
		 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
		 *   b617 BOOTS and the band's draws retire -> the mode table
		 *     had never been latched, the varying now exists end to
		 *     end, and the control page's distinct-dword count says
		 *     whether it INTERPOLATES (r0.xy is the clip position,
		 *     so a working varying varies across x).
		 *   b617 STALLS at the same draw -> the render-pass side is
		 *     complete. The varying is then blocked by the missing
		 *     binning pass, not by a register, and that is the next
		 *     rung -- a structural one.
		 */
		const uint32_t vpc[10] = {
			A306_D4_VPC_ATTR |
			    ((gOP2BandVar != 0U) ? A306_D4_VAR_NCOMP : 0U),
			(gOP2BandVar != 0U)
			    ? ((A306_D4_VAR_NCOMP << 8) |
			       (A306_D4_VAR_NCOMP << 16)) : 0U,
			0U, 0U, 0U, 0U,   /* VPC_VARYING_INTERP[0..3]  */
			0U, 0U, 0U, 0U,   /* VPC_VARYING_PS_REPL[0..3] */
		};

		w = op2_c3_type0(ring, w, A3XX_VPC_ATTR_DW, vpc,
		    (gOP2BandVar != 0U) ? 10U : 2U);
	}

	/*
	 * 2d's fragment-stage and point-size writes. Part of the control, not a
	 * step: without SP_FS_MRT[0] the shader's r0 had nowhere to go, and a
	 * point of size 0 is no pixels at all.
	 */
	{
		/*
		 * SP_FS_OUTPUT_REG was 63 << 8, which is where this file's
		 * longest-running silent bug lived. fd3 writes
		 * `MRT(MAX2(1, nr) - 1)` -- **0** for one render target -- plus
		 * DEPTH_ENABLE only when the shader writes depth
		 * (fd3_program.c:328). 63 is not a render target count: it puts
		 * 63 into whatever field lives at bit 8, and every draw since 2c
		 * has retired with no colour in the target, which is exactly
		 * what a fragment output mapped to nowhere looks like.
		 *
		 * It survived this long because a fence cannot see it. 2c
		 * "closed" on fences, and fences report the CP.
		 */
		/*
		 * b359 -- the two regid sentinels.
		 *
		 * 0xFC is regid(63,0), INVALID_REG (instr-a3xx.h:489), and it is
		 * what fd3 writes wherever a regid field has no output:
		 * ir3_find_output_regid() returns regid(63,0) for a slot the
		 * shader does not write -- fd3_program.c:157 tests the result of
		 * exactly that call against `regid(63, 0)`, which is only a
		 * sensible test if that is what it returns. Our FS is
		 * `mov r0.xyzw, c0.xyzw; end`: it writes r0 and nothing else, so
		 * DEPTH_REGID is 0xFC and SP_FS_MRT[1..3] are 0xFC. This file had
		 * 0 in all of them, and 0 is r0 -- the third and fourth instance
		 * of the b333/b341 mistake, in the two fields nobody re-read
		 * because the first one (MRT[0]) was right.
		 */
		const uint32_t out = 0x0000fc00U;
		const uint32_t sentinel = 0x000000fcU;
		/*
		 * b392 -- MRT0 reads r1, not r0.
		 *
		 * b391 settled the coverage question: 512 points and 1,024
		 * points both write 4,097 dwords, so the store is per pixel
		 * and the surface is being filled correctly. What is left is
		 * the VALUE, and it is invariant under two very different
		 * fragment constants -- (1,0,0,1) and (0.25,0.5,0.75,1.0)
		 * both store 0x00ff0000. So the constant path is dead and
		 * the untested half is whether the store is connected to the
		 * shader's output register AT ALL.
		 *
		 * SP_FS_MRT[0] (0x22f0) is `REGID low=0 high=7, type=
		 * a3xx_regid` (a3xx.xml:1451-1457). This driver writes 0,
		 * i.e. regid(0,0) = r0, and the fragment shader is
		 * `mov r0.{x,y,z,w} <- c0.{x,y,z,w}`. b392 writes 4 =
		 * regid(1,0) = r1, a register the shader never touches.
		 *
		 *   the value is still 00ff0000 x4, 00000000 x4
		 *       the RB is NOT reading SP_FS_MRT[0]. The stored value
		 *       is produced inside the RB and no amount of shader
		 *       work will reach it.
		 *   the value changes, or goes uniform
		 *       the RB IS reading the output register, so r0 is
		 *       what it stores -- and r0 does not hold c0. The fault
		 *       moves to the FS constant file, which is a much
		 *       smaller place than the RB.
		 *
		 * A uniform zero is the expected shape of the second branch:
		 * r1 is never written, so whatever the SP leaves there is
		 * the same for every pixel. A change of ANY kind is the
		 * answer; the specific value is secondary.
		 */
		const uint32_t mrt[4] = { A306_D4_MRT0_REGID, sentinel, sentinel,
		    sentinel };
		/*
		 * GRAS_SU_POINT_MINMAX and GRAS_SU_POINT_SIZE.
		 *
		 * MINMAX: MIN in the low half, MAX in the high half, both
		 * ufixed radix 4 (a3xx.xml). fd3's per-vertex value is
		 * MIN(1.0)=0x10 | MAX(4092)=0xffc0 (fd3_rasterizer.c:31-50),
		 * so 0xffc00010 is right and stays.
		 *
		 * SIZE is the one that was wrong, and it was wrong because it
		 * was copied from the wrong place. 0x00000008 is what
		 * fd3_emit_restore() writes (fd3_emit.c:928) -- the *init*
		 * value, before any rasterizer state exists. The per-draw
		 * value is A3XX_GRAS_SU_POINT_SIZE(cso->point_size)
		 * (fd3_rasterizer.c:51) with point_size defaulting to 1.0.
		 * GRAS_SU_POINT_SIZE is `fixed radix=4`, so 1.0 px is 0x10 and
		 * 0x08 is half a pixel.
		 *
		 * b338 makes it a rung rather than a silent fix, because both
		 * draws now retire: step 1 gets fd3's 1.0 px and step 2 keeps
		 * the old 0.5 px, so one boot separates "the point was too
		 * small to cover a pixel" from everything else.
		 */
		/*
		 * b361 -- the MAX point, 4092 px, unconditionally.
		 *
		 * b359 ran it and got nothing, which ruled out coverage: a point
		 * that covers all 4,096 pixels of a 64x64 target cannot fail to
		 * cover pixel 0. Keeping it means no run in this file can be
		 * silent for the reason "the point was too small", which is a
		 * reading this project has already paid for twice (b338, b341).
		 *
		 * b373 -- 4092 px -> 1.0 px, and the question is now TIMING.
		 *
		 * b361's reasoning was sound but it had no clock: the only
		 * instrument was `changed`, and `changed 0` reads identically
		 * whether the pipe rasterised 4.19 M fragments and dropped them
		 * or never expanded a point into a pixel at all. b372 supplied
		 * the missing instrument -- the witness now reports the sample
		 * index at which the draw's fence landed, one sample per
		 * millisecond, so the draw's duration is measurable.
		 *
		 * At 4092 px that duration is ~52 ms for 1,024 points. A 1.0 px
		 * point makes the same 1,024 points cover 1,024 pixels instead of
		 * 4,194,304, and nothing else changes:
		 *
		 *   ~52 ms again     the cost is per POINT, not per pixel. The
		 *                    pipe is spending 51 us on each point without
		 *                    producing a fragment, so the point is never
		 *                    expanded -- the fault is in GRAS, upstream of
		 *                    the RB, and every RB experiment was asking
		 *                    the wrong block.
		 *   ~1 ms            the cost was the fragments, so fragments ARE
		 *                    produced. The RB receives them, is configured
		 *                    exactly as fd3_emit_sysmem_prep configures it,
		 *                    and writes none of them -- which moves the
		 *                    question to the FS output path.
		 *   a pixel          first pixel in the project's history, and the
		 *                    4092 px point was itself the fault.
		 *
		 * One variable, and all three branches are actionable. The
		 * prediction to check first is the witness sample count, because
		 * it is printed before `changed` is even scanned.
		 *
		 * b373 result: `iter` went 52 -> 2, i.e. to the measurement
		 * floor, for a 4,092x reduction in pixels. So the cost is per
		 * PIXEL and fragments ARE produced -- row two. VBIF_BUSY also
		 * went 1 -> 0, which says the RB was pushing memory traffic at
		 * 4,092 px and none at 1 px. Back to 0xffc0 for b374, because
		 * maximum fragment count is what produced that traffic and the
		 * wide scan wants the same write pressure.
		 */
		/*
		 * b424 -- the point size follows the geometry, and for the
		 * panel it goes back to 4092 px.
		 *
		 * b422 set 1.0 px to make the vertex POSITION observable, and
		 * it worked: one pixel, one dword, and it was at dw 0. That is
		 * the measurement this boot does not want. The vertex lands at
		 * the target's top-left corner, so a 1.0 px point paints one
		 * pixel of a 480x854 panel -- a signal, but one dword of 1.6 MB,
		 * indistinguishable from a stray write by any other engine.
		 *
		 * 4092 px from that corner covers x 0..4091 and y 0..4091,
		 * clipped to 480x854, i.e. the whole panel. Coverage is the
		 * reason, and it is the same reason b361 used it; the corner
		 * position is what b422 measured, so the two together make the
		 * fill total without a viewport change.
		 */
		const uint32_t ptSize = (gOP2C3Geom == &kGeomPanel) ?
		    A306_D4_POINT_SIZE_PANEL : A306_D4_POINT_SIZE_VAL;
		const uint32_t pt[2] = { 0xffc00010U, ptSize };

		w = op2_c3_type0(ring, w, A3XX_SP_FS_OUTPUT_REG, &out, 1);
		w = op2_c3_type0(ring, w, 0x22f0U, mrt, 4);
		w = op2_c3_type0(ring, w, 0x2068U, pt, 2);
	}

	/*
	 * The VFD group (see A306_D4_VFD_* for the evidence). fd3 emits it in
	 * fd3_emit_vertex_bufs(), after the whole of emit_state and before the
	 * draw, and it is the one group 2c explicitly zeroed: CONTROL_0 = 0
	 * means zero fetch instructions and zero decode instructions, i.e. a
	 * vertex-fetch block with nothing to hand the vertex shader.
	 *
	 * It sits before F1 on purpose. If this group wedges the CP, F1 does
	 * not land and the log says the *state* stopped the pipe; a group that
	 * silently produced nothing would instead show as 3/3 with an
	 * untouched target, which is the signature this ladder has already
	 * spent four boots misreading.
	 */
	{
		/*
		 * b331/b332 -- VFD_INDEX_MAX stays at the true bounds of a
		 * one-vertex auto-indexed draw: (0, 0).
		 *
		 * b331 measured what this register does, and it is the first
		 * register in ten boots whose value changes the pipe's terminal
		 * state. With fd3's unknown-bounds fallback ~0 the draw retires
		 * and produces nothing (b329, fences 3/3, me=0). With the true
		 * bounds 0 the pipe takes the work and never finishes: fences
		 * 2/3, me=0x20000000 BUSY, and the following page draw could not
		 * even be submitted (idle=0, 0/3). Same boot, same stream, one
		 * value. So the PC does consume VFD_INDEX_MAX and does act on the
		 * draw -- it is not being ignored, it is getting stuck.
		 *
		 * That makes the vertex path, not the draw packet, the place to
		 * look, and 0 is the value to keep while looking.
		 */
		/*
		 * b362 -- the rectlist's indices are 2 and 1, so the bound
		 * has to admit them. fd3 writes VFD_INDEX_MIN 0 / VFD_INDEX_MAX
		 * 2 for exactly that draw (fd3_gmem.c:238-241), which is the
		 * only place in the reference where the bound is not the
		 * draw's own vertex count -- it is the largest index the
		 * immediate payload names. A one-vertex auto-indexed point
		 * uses index 0, so 0 stays right for every other run.
		 *
		 * b428 -- and a TWO-vertex auto-indexed draw names index 1, so
		 * the bound is numIdx - 1. This is not cosmetic: the whole
		 * question is whether the second vertex is fetched at all, and
		 * a bound that stops at 0 answers "no" before the fetch is
		 * asked. The rule from b331/b362 read off the reference is
		 * simply "the largest index this draw names", so it is derived
		 * here rather than written as a number.
		 */
		const uint32_t idxMax =
		    (numIdx == A306_D4_RECT_FD3) ? 2U :
		    (numIdx == A306_D4_RECT_FULL ||
		     numIdx == A306_D4_RESOLVE ||
		     numIdx == A306_D4_CLEAR) ? A306_TGT_W :
		    A306_D4_VS_FETCH ? (numIdx - 1U) : 0U;
		const uint32_t idx[4] = { 0U, idxMax, 0U, 0U };
		/*
		 * b428 -- the fetch group. With A306_D4_VS_FETCH the address is
		 * the vertex page and the decode is a real float32x2 read; with
		 * it clear this is b427's zero-attribute group, byte for byte.
		 * The fallback to statusPhys when the page is missing keeps the
		 * stream legal rather than pointing the VFD at address 0.
		 */
		const uint32_t ctl0 = A306_D4_VS_FETCH ?
		    A306_D4_VFD_CTL0_FETCH : A306_D4_VFD_CTL0;
		const uint32_t ctl[2] = { ctl0, A306_D4_VFD_CTL1 };
		/*
		 * b560 -- page B, but only for the sweep's own draws. gOP2FsArm
		 * is in the condition so a draw that is not an arm keeps the
		 * address it has always had: the experiment is scoped to the
		 * 120 submissions that carry the arm number, and a later draw
		 * in the same boot is not evidence about it.
		 */
		const uint32_t fet[2] = {
			A306_D4_VS_FETCH ?
			    A306_D4_VFD_FETCH_ATTR : A306_D4_VFD_FETCH,
			(gOP2FsArm && gOP2VsAlt && gOP2VsAltPhys != 0U) ?
			    gOP2VsAltPhys :
			    ((A306_D4_VS_FETCH && gOP2C3VbPhys != 0U) ?
			        gOP2C3VbPhys : statusPhys),
		};
		const uint32_t dec = A306_D4_VS_FETCH ?
		    A306_D4_VFD_DECODE_ATTR : A306_D4_VFD_DECODE;
		const uint32_t thr = A306_D4_VFD_THRESH;

		IOLog("OP2 GPU8916 C3Y: step %u VFD_INDEX_MAX=0x%08x "
		    "PC_PRIM_VTX_CNTL=0x%08x\n", step, idxMax,
		    (unsigned)((gOP2BandVar != 0U)
		        ? A306_D4_PRIMVTX_FD3_VARYING
		        : A306_D4_PRIMVTX_FD3));

		w = op2_c3_type0(ring, w, A3XX_VFD_CONTROL_0, ctl, 2);
		w = op2_c3_type0(ring, w, A3XX_VFD_INDEX_MIN, idx, 4);
		w = op2_c3_type0(ring, w, A3XX_VFD_FETCH_0, fet, 2);
		w = op2_c3_type0(ring, w, A3XX_VFD_DECODE_0, &dec, 1);
		w = op2_c3_type0(ring, w, A3XX_VFD_VS_THREADING, &thr, 1);

		/*
		 * b332: PC_PRIM_VTX_CNTL at fd3's value. 2c sent 9, which is
		 * STRIDE_IN_VPC 9 -- "this vertex shader hands the VPC nine
		 * vec4s of varyings" -- for a shader whose only output is r0.
		 * See A306_D4_PRIMVTX_FD3.
		 *
		 * b612 -- THE SELECT IS GONE; THIS IS ALWAYS fd3's VALUE.
		 *
		 * b611 exported r0, the only register an instruction writes,
		 * and wedged byte-for-byte as b605/b608/b609/b610. So the
		 * exported REGISTER is not the wedge -- r0, r1 and r2 all
		 * stall it identically -- and neither is the stride's value,
		 * since 1 and 2 behave the same.
		 *
		 * That leaves exactly two differences between a draw that
		 * retires (b604, 14 of 14) and one that wedges: the four
		 * state words, and this register. This build removes THIS
		 * ONE and keeps the four, so:
		 *
		 *   b612 BOOTS -> STRIDE_IN_VPC being NONZERO is the wedge.
		 *     The VPC is told to collect varying slots from a vertex
		 *     stage that does not deliver them, and it waits. Note
		 *     that 1 and 2 both failing is consistent with this: both
		 *     are nonzero. The four words are then innocent, and what
		 *     a nonzero stride needs is a vertex shader that actually
		 *     hands over that many slots.
		 *   b612 WEDGES -> the four writes themselves stall the pipe
		 *     and this register is innocent. Then bisect the four,
		 *     starting with SP_VS_PARAM_REG, because that is the only
		 *     one the base state also writes (:7427, inside a 3-dword
		 *     block from 0x22c4) and the only one that clobbers a
		 *     field b341 identified as load-bearing.
		 *
		 * Keeping the four and reverting this is deliberately the
		 * more interpretable direction: 0x240 is the value every one
		 * of the 14 retiring band draws uses, so it is a known-good
		 * state rather than a second new one.
		 */
		{
			/*
			 * b623 -- THE STRIDE COMES BACK, AND IT COMES BACK WITH THE
			 * COUNTS IT BELONGS TO.
			 *
			 * b612's answer was "STRIDE_IN_VPC being NONZERO is the
			 * wedge", because b611 (export r0, four state words, stride
			 * 2) wedged while b612 (export r0, four state words, stride
			 * 0) booted. That reading was CORRECT about what it
			 * measured and WRONG about what it concluded, because b612
			 * also had TOTALATTR 0 and VPC_PACK 0: the interpolator was
			 * told "no varying components" and the stride was the only
			 * thing asking for any. The two were never varied together.
			 *
			 * THE SET HAS NEVER BEEN ASSEMBLED. Every wedge boot has
			 * supplied one half of one configuration:
			 *
			 *   b610  stride 2, TOTALATTR 0, PACK 0        -> wedge
			 *   b611  stride 2, TOTALATTR 0, PACK 0        -> wedge
			 *   b615  stride 0, TOTALATTR 0, PACK 0        -> wedge
			 *   b616  stride 0, TOTALATTR 1, PACK 0x10100  -> wedge
			 *   b617  stride 0, TOTALATTR 1, PACK 0x10100  -> wedge
			 *   b623  stride 2, TOTALATTR 2, PACK 0x20200  <- this boot
			 *
			 * fd3 emits all three from one function and one variable
			 * (fd3_emit.c:616-619 and fd3_program.c:461-467), and the
			 * two numbers are derived from each other: the stride is
			 * `align(total_in,4)/4` floored at 2, and total_in is the
			 * component count. A stride with no attributes, or
			 * attributes with no stride, is not a smaller version of
			 * the configuration -- it is a DIFFERENT, contradictory
			 * one, which is why six boots wedged identically and none
			 * of them localized the fault. This is the b614 lesson
			 * running the other way: b614 changed two fields at once
			 * and could not attribute; these boots changed one field
			 * at a time out of a set that has no valid subset.
			 *
			 * THE VALUE IS THE REFERENCE'S ARITHMETIC, NOT A GUESS:
			 * total_in = 2 components, align(2,4)/4 = 1, floored to 2
			 * -- and a3xx.xml:1074 states the same rule in its own
			 * words ("ALIGN(next_outloc - 8, 4) / 4 ... in cases where
			 * you'd expect 1, the blob driver uses 2"). Two sources,
			 * one number.
			 *
			 * It is applied to the band draw only, through the same
			 * ternary shape b605-b612 booted with. A global change
			 * would tell the 120-arm sweep it hands over varyings it
			 * never declares -- the mirror of the fault being fixed.
			 */
			const uint32_t pv = (gOP2BandVar != 0U)
			    ? A306_D4_PRIMVTX_FD3_VARYING
			    : A306_D4_PRIMVTX_FD3;

			w = op2_c3_type0(ring, w, 0x21ecU, &pv, 1);
		}
		/*
		 * b603 -- THE LINKAGE THAT MAKES THE VARYING EXIST. M6.1.
		 *
		 * Gated on `gOP2BandVar`, so every other draw -- the whole
		 * 120-arm sweep, the canned box, layer A of this same frame --
		 * emits exactly the bytes it emitted in b602. That is what
		 * makes layer A a control in the same boot rather than a
		 * separate run.
		 *
		 * Four registers, and each is the one the reference names:
		 *
		 *   SP_VS_OUT[0]     0x604 = A_REGID 4 | A_COMPMASK 3<<9
		 *                    The vertex stage exports r1 as varying 0,
		 *                    with x and y present.
		 *
		 *                    b609 -- THIS VALUE WAS 0x608 AND THAT IS A
		 *                    DIFFERENT REGISTER. a3xx.xml:1346-1354 puts
		 *                    A_REGID at bits 0:7, A_HALF at 8 and
		 *                    A_COMPMASK at 9:12, so 0x608 is A_REGID 8
		 *                    with A_COMPMASK 3 -- and 8 is regid(2,0),
		 *                    r2, which no instruction in this driver
		 *                    writes. The encoding is not a guess: b392
		 *                    measured it, SP_FS_MRT[0].REGID 0 read r0
		 *                    and 4 read r1 (:11030, :18097). So regid
		 *                    is (num<<2)|comp and r1 is 4, not 8.
		 *
		 *                    `kIr3FetchVertex` READS r1 and writes r0 --
		 *                    the old note here said it "loaded the
		 *                    position into r1", which is backwards and
		 *                    is what produced the wrong field. r1 holds
		 *                    the fetched attribute, per vertex, which is
		 *                    exactly what a varying wants; it is never
		 *                    overwritten, so no instruction is spent on
		 *                    this (§7.141, corrected by §7.143).
		 *
		 *   SP_VS_PARAM_REG  0x00100000 = TOTALVSOUTVAR 1 at 20:24.
		 *                    One varying out. TOTAL_IN is untouched
		 *                    because no attribute was added.
		 *
		 *   SP_VS_VPC_DST[0] 8. r0 is 0..3, the clip position is 4..7,
		 *                    so the first varying slot is 8. The
		 *                    fragment stage's `ldlv ... l[8]` reads
		 *                    exactly this location -- the two numbers
		 *                    are one number stated twice, which is why
		 *                    they are adjacent in the file.
		 *
		 *   FLAT_SHAD_MODE_0 0 = smooth. Bit i set would make varying i
		 *                    flat, which is the opposite of what a
		 *                    texture coordinate needs: a flat varying
		 *                    would sample ONE texel per triangle and
		 *                    reproduce the constant it replaces.
		 *
		 * SP_FS_IN_REG does not exist on this ISA -- the fragment stage
		 * gets its varyings from the VPC via OUTLOC and the `ldlv`
		 * above, with no per-varying FS register to set (§7.139). The
		 * four below are the whole of the state.
		 */
		/*
		 * b605 BISECT -- THE FOUR STATE WORDS ARE BACK, THE SCALE IS NOT.
		 *
		 * b604 booted with these removed and with the two new symbols
		 * kept, so the symbols and the layout are exonerated and the
		 * added CODE (or its codegen) is causal. This build restores
		 * half of it: the `pv` select above and the four words below.
		 * Still absent: the c0.x/c0.y scale and the gate's second term.
		 *
		 *   b605 boots  -> the scale block is causal (it writes c[0]/c[1]
		 *                  and owns a function-local static).
		 *   b605 panics -> the state words are causal (they take the
		 *                  addresses of four constants).
		 */
		/*
		 * b609 -- ONE FIELD. A_REGID 8 -> 4, and nothing else moves.
		 *
		 * b608 kept this wiring and put the named FS back, and it wedged
		 * exactly as b605 did: rptr frozen at 8400, wptr climbing,
		 * `fault 0x00000000 int0 0x00000000`, busy `VPC,SP,HLSQ`. No
		 * fault, so the GPU is WAITING for something, not rejecting a
		 * register. A varying exported from a register no instruction
		 * writes is the shape of that wait: the VPC has nothing to
		 * interpolate and never signals completion.
		 *
		 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
		 *
		 *   b609 BOOTS and the band's draws retire (rptr advances,
		 *        fences 4/4, a non-sentinel colour) -> A_REGID 8 named
		 *        r2, nothing wrote r2, and the encoding is (num<<2)|comp
		 *        as b392 measured. The wiring is then correct and the
		 *        only thing left untested is `ldlv`, which is b610.
		 *
		 *   b609 WEDGES identically (rptr 8400, fences 3/4) -> 8 was
		 *        already r1 and this reading of a3xx_regid is wrong.
		 *        The wedge is then not the exported register, and the
		 *        next place to look is TOTALVSOUTVAR or the VPC's own
		 *        base state -- not the field layout.
		 *
		 *   b609 PANICS -> a new fault, and it is not this build's
		 *        business to explain it.
		 *
		 * This build deliberately keeps b608's constant FS. Restoring
		 * the varying FS as well would make a wedge ambiguous between
		 * "the regid was not the cause" and "the FS is a second cause";
		 * one field at a time is the only way the answer is readable.
		 */
		if (gOP2BandVar != 0U) {
			/*
			 * b611 -- A_REGID 0: export r0, THE REGISTER THE VERTEX
			 * PROGRAM ACTUALLY WRITES.
			 *
			 * b609 (A_REGID 4, r1) and b610 (STRIDE_IN_VPC 2) both
			 * wedged byte-for-byte as b605 did. Neither field is
			 * the wedge, and the invariance across both is the
			 * evidence: whatever wedges is wrong for every register
			 * and every stride.
			 *
			 * The one property r1 and r2 share is that NO
			 * INSTRUCTION WRITES THEM. `kIr3FetchVertex` is
			 *     mov r0.x, r1.x ; mov r0.y, r1.y ;
			 *     mov r0.z, c0.z ; mov r0.w, c0.w
			 * -- r1 is the fetched attribute, and r0 is the only
			 * register an instruction produces. So if the VPC will
			 * only assemble a varying from a register the shader
			 * WROTE, r1 and r2 both stall it and r0 does not.
			 *
			 * THIS IS THE POSITIVE TEST, AND IT IS WHY IT IS r0 AND
			 * NOT "REMOVE THE DECLARATION". Deleting SP_VS_OUT[0]
			 * would test the same idea negatively and leave
			 * TOTALVSOUTVAR 1 describing a varying that is not
			 * declared -- two faults at once. Exporting r0 keeps the
			 * declaration internally consistent and changes exactly
			 * one field: 0x604 -> 0x600, A_REGID 4 -> 0, same
			 * A_COMPMASK 3, same A_HALF 0.
			 *
			 * The varying this produces is the CLIP POSITION, not a
			 * UV. That is deliberate: it is a wrong value in a
			 * correct shape, and the question here is whether the
			 * pipe moves at all. A boot that retires proves the
			 * mechanism and says nothing about the value.
			 *
			 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
			 *   b611 BOOTS and the band's draws retire -> the VPC
			 *     requires a register an INSTRUCTION wrote, r1/r2
			 *     were never candidates, and the fix is a sixth
			 *     vertex instruction exporting a register it writes.
			 *     The length invariant must then be re-derived, not
			 *     assumed broken: every program is 5 instructions and
			 *     A306_INSTRLEN feeds SP_VS_LENGTH_REG.
			 *   b611 WEDGES identically -> even an instruction-written
			 *     register stalls the VPC, so the export is not the
			 *     wedge at all and the four words are innocent too.
			 *     What is left is that these four registers cannot be
			 *     written per-draw at all -- they are base state, and
			 *     the write itself is what the VPC chokes on.
			 */
			const uint32_t vsOut = 0x00000600U;  /* r0.xy, regid 0 */
			/*
			 * b614 -- PARAM AT THE BASE STATE'S OWN VALUE.
			 *
			 * b613 removed two of the four writes and PANICKED, and
			 * the panic is b603/b606/b607's exact pair -- x0
			 * 0xfffffff007005490, x2 0xfffffff00760cc1c -- right
			 * after an arm's verdict. So the panic is NOT about the
			 * scale: it is a latent fault that any CODE-SHAPE change
			 * to this path triggers. Immediate-only changes
			 * (b608-b612) boot; structural ones do not.
			 *
			 * THAT RULES OUT BISECTING THE FOUR BY REMOVAL. Every
			 * "write three instead of four" build is a shape change
			 * and will panic before it can answer anything. The only
			 * available axis is VALUES.
			 *
			 * So: one value, and it is the one that is known good.
			 * The base state writes this register at :7427 inside a
			 * 3-dword block from 0x22c4, as 0x0000FC00 -- POSREGID
			 * 0, PSIZEREGID 0xFC, TOTALVSOUTVAR 0. All 14 band draws
			 * that retire in b604 use exactly that value. The
			 * per-draw block has been overwriting it with
			 * 0x00100000, which sets TOTALVSOUTVAR 1 AND drops
			 * PSIZEREGID to 0 -- and b341 established that
			 * PSIZEREGID 0 means "the point size is in r0.x", the
			 * clip position's x, which is negative.
			 *
			 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
			 *   b614 BOOTS and the band's draws retire -> the
			 *     DECLARATION OF A VARYING COUNT is the wedge, not
			 *     the export and not the destination. The four
			 *     writes are then harmless in themselves, and the
			 *     next question is what a varying needs besides a
			 *     count -- with the strong possibility that the
			 *     answer is a vertex shader that hands one over.
			 *   b614 WEDGES identically -> PARAM's value is not it
			 *     either, and the remaining value to doubt is
			 *     VPC_DST's 8, then A_COMPMASK's 3.
			 *
			 * The call count, the register set and the frame are
			 * untouched, which is the whole reason it can be booted
			 * at all.
			 *
			 * CORRECTION, after b614 DREW: this note claimed "ONE
			 * immediate". That was wrong. 0x00100000 -> 0x0000FC00
			 * moves TWO fields -- PSIZEREGID 0x00 -> 0xFC and
			 * TOTALVSOUTVAR 1 -> 0 -- so b614 cannot say which one
			 * removed the wedge. b615, below, separates them.
			 */
			/*
			 * b615 -- SEPARATE THE TWO FIELDS b614 CHANGED AT ONCE.
			 *
			 * b614 DREW: PANIC 0, 14 of 14 band draws landed, no
			 * `fences 0/4`, no `fences 3/4`, ring advancing to
			 * 12140. The wedge is gone and a bootable baseline
			 * exists for the first time since b605.
			 *
			 * BUT b614 CHANGED TWO FIELDS, NOT ONE, and its runner
			 * said "one immediate" -- which was wrong. PARAM went
			 * 0x00100000 -> 0x0000FC00:
			 *
			 *   PSIZEREGID    bits  8:15   0x00 -> 0xFC
			 *   TOTALVSOUTVAR bits 20:24   1    -> 0
			 *
			 * Either could have removed the wedge. This build sets
			 * TOTALVSOUTVAR back to 1 and LEAVES PSIZEREGID at
			 * 0xFC: PARAM 0x0010FC00. One field moves from b614.
			 *
			 * THE PREDICTION, WRITTEN BEFORE THE FLASH:
			 *
			 *   b615 WEDGES identically -> TOTALVSOUTVAR 1 is the
			 *     wedge. That is consistent with b341, which
			 *     measured that PSIZEREGID 0 makes a draw COVER
			 *     NOTHING BUT STILL RETIRE -- it does not stall the
			 *     pipe. If b615 wedges, PSIZEREGID is exonerated by
			 *     this boot as well, and the conclusion is that
			 *     declaring a varying count of one stalls the pipe
			 *     when the vertex stage hands none over.
			 *
			 *   b615 BOOTS -> PSIZEREGID 0 was the wedge, which
			 *     would CONTRADICT b341's measurement and need
			 *     explaining before anything else is built on it. It
			 *     would also mean the varying is now declared AND the
			 *     pipe runs -- the export is from r0, so the UV
			 *     would come from the clip position and the band
			 *     should show a gradient rather than one colour.
			 *
			 * Either answer is worth the boot, and only this build
			 * can give it. Values remain the only axis: the call
			 * count, the register set and the frame are b614's.
			 */
			const uint32_t vsParam = 0x0010FC00U; /* 1 varying, PSIZE 0xFC */

			/*
			 * b614 -- THE FOUR WRITES ARE BACK, AT b612's SHAPE.
			 *
			 * b613 removed VPC_DST and FLAT_SHAD and PANICKED with
			 * b603/b606/b607's exact registers. That is the panic,
			 * not an answer: removing a call changes the compiled
			 * shape of this function, and this function does not
			 * survive that. b614 therefore restores the two writes
			 * so the call count, the register set and the frame are
			 * exactly b612's, which boots.
			 *
			 * The only thing that differs from b612 is vsParam's
			 * value, above. Values are the only axis available.
			 */
			const uint32_t vpcDst = 8U;  /* after r0 0..3 and clip 4..7 */
			const uint32_t flat = 0U;    /* smooth, per varying */

			w = op2_c3_type0(ring, w, A3XX_SP_VS_OUT_REG(0),
			    &vsOut, 1);
			w = op2_c3_type0(ring, w, A3XX_SP_VS_PARAM_REG,
			    &vsParam, 1);
			w = op2_c3_type0(ring, w, A3XX_SP_VS_VPC_DST_REG(0),
			    &vpcDst, 1);
			w = op2_c3_type0(ring, w,
			    A3XX_SP_FS_FLAT_SHAD_MODE_0, &flat, 1);
			/*
			 * b623 -- THE LOG MUST PRINT THE VALUE THE EMITTER
			 * WRITES, not the compile-time constant it used to be.
			 * b612's line named A306_D4_PRIMVTX_FD3 unconditionally,
			 * and with `pv` conditional that would be a rendered
			 * number that is no longer a variable -- the `prog 0`
			 * defect (§7.159) in the opposite direction: a line that
			 * keeps printing the old value while the submission
			 * carries a new one.
			 *
			 * VPC_ATTR and VPC_PACK are recomputed here from the same
			 * two defines the emitter uses, so the line and the
			 * submission cannot disagree even if the define changes.
			 */
			IOLog("OP2 GPU8916 F4b-2b: b623 SET COMPLETE VS_OUT0 0x%08x "
			    "PARAM 0x%08x PRIMVTX 0x%x VPC_ATTR 0x%08x "
			    "VPC_PACK 0x%08x ncomp %u -- stride, totalattr and pack "
			    "are the reference's one set for the first time\n",
			    (unsigned)vsOut, (unsigned)vsParam,
			    (unsigned)((gOP2BandVar != 0U)
			        ? A306_D4_PRIMVTX_FD3_VARYING
			        : A306_D4_PRIMVTX_FD3),
			    (unsigned)(A306_D4_VPC_ATTR | A306_D4_VAR_NCOMP),
			    (unsigned)((A306_D4_VAR_NCOMP << 8) |
			        (A306_D4_VAR_NCOMP << 16)),
			    (unsigned)A306_D4_VAR_NCOMP);
		}
	}


	/*
	 * b345 -- fd3's restore set, in front of every state group.
	 *
	 * Five non-zero values this driver has never written, plus the state
	 * invalidate and the private-memory control word. See the defines
	 * above for the list and for the four fd3 restore items that are zero
	 * and were excluded on inspection.
	 *
	 * Read it as:
	 *
	 *   a pixel appears   the rasterizer was never enabled. GRAS_TSE_-
	 *                     DEBUG_ECO or one of the 0x0e/0x0f unknowns is
	 *                     an enable, not a workaround, and every "the draw
	 *                     retires and nothing happens" since 2c was taken
	 *                     with the pipe half-initialised.
	 *   changed 0         the restore set is excluded as a class, and the
	 *                     fault is inside the groups already compared --
	 *                     which is a much smaller place than it was.
	 */
	if (A306_D4_RESTORE_SET) {
		const uint32_t one = 1U, three = 3U;
		const uint32_t pvt[3] = { A306_PVT_MEM_CTRL, 0U, 0U };

		/*
		 * b395 -- THIS PACKET IS THE SUSPECT, AND IT IS THE ONLY ONE IN
		 * THE RESTORE SET THAT CAN COST THE SHADER.
		 *
		 * fd3 emits CP_INVALIDATE_STATE 0x7fff at the top of every
		 * batch (fd3_emit.c:821) and then emits the PROGRAM in that
		 * same batch (:704), so it invalidates state it is about to
		 * rewrite. This driver uploads the program in stage 2b, a
		 * different submission, and then invalidates in front of the
		 * draw -- so the SP is invalidated *after* the only program it
		 * was ever given.
		 *
		 * b345 added this packet as part of fd3's restore set and
		 * measured it neutral, but "neutral" then meant no pixel
		 * appeared, which is exactly what a discarded program looks
		 * like. Every boot from b386 to b393 drew with this packet in
		 * front of it, and every one of them stored a value that does
		 * not come from the shader (b393).
		 *
		 * b394 tried the other side of the same hypothesis -- put the
		 * program in the draw submission instead -- and wedged the
		 * pipe at HLSQ (`fences 2/4`, `pipe_busy_or=0`, HLSQ the only
		 * block set). So the program cannot be moved forward; this
		 * boot moves the invalidate back.
		 */
		if (A306_D4_INVALIDATE_STATE) {
			ring[w++] = cp_type3_packet(CP_INVALIDATE_STATE_OP, 1);
			ring[w++] = 0x00007fffU;
		}
		w = op2_c3_type0(ring, w, A3XX_GRAS_TSE_DEBUG_ECO, &one, 1);
		w = op2_c3_type0(ring, w, A3XX_UNKNOWN_0EE0, &three, 1);
		w = op2_c3_type0(ring, w, A3XX_UNKNOWN_0E43, &one, 1);
		w = op2_c3_type0(ring, w, A3XX_UNKNOWN_0F03, &one, 1);
		w = op2_c3_type0(ring, w, A3XX_UNKNOWN_0C3D, &one, 1);
		w = op2_c3_type0(ring, w, 0x22d6U, pvt, 3);   /* SP_VS_PVT_MEM */
		w = op2_c3_type0(ring, w, 0x22e4U, pvt, 3);   /* SP_FS_PVT_MEM */
	}

	/*
	 * b536 -- ARM 14 EMITS NOTHING HERE, AND THAT IS THE EXPERIMENT.
	 *
	 * Its bind is a submission of its own, issued in drawInto() before this
	 * stream is built. If arm 14 fell into the branch below it would get
	 * b517's two-register re-bind INSIDE the draw, which is the thing arm 5
	 * already measured -- and the boot would then have two binds and no way
	 * to say which one the draw saw.
	 */
	if (A306_D4_BIND_IN_DRAW) {
		w = op2_c3_shader_bind(ring, w, gOP2ShaderPhys);
	} else if (gOP2FsWhere == 5U || gOP2FsWhere == 7U ||
	    gOP2FsWhere == 8U || gOP2FsWhere == 9U ||
	    (gOP2FsWhere >= 10U && gOP2FsWhere <= 13U)) {
		/*
		 * b517 -- THE MINIMAL RE-BIND: two registers, nothing else.
		 *
		 * b516 showed why nothing else works. BIND_IN_DRAW is 0, so
		 * op2_c3_shader_bind -- and therefore every SP register and
		 * every CP_LOAD_STATE upload in it -- is never emitted in a
		 * drawing submission. The SP runs on the state stage 2b gave it
		 * at INIT, and b436's finding finishes the argument: this GPU's
		 * fetches are cached per address, so rewriting the page at the
		 * same address returns the OLD bytes. Every arm of b514/b515/
		 * b516 was rewriting an address the SP had already cached.
		 *
		 * b344 says a bind inside the drawing submission blocks before
		 * the draw (`fences 2/4`). It does not say WHICH of the bind's
		 * writes does, and the bind writes a great deal: HLSQ control
		 * with the restart bits, PVT memory, both length registers, both
		 * OBJ_STARTs, and two CP_LOAD_STATE uploads. This arm writes the
		 * FS's ADDRESS and nothing else -- OBJ_OFFSET with the constant
		 * object offset preserved (128, or the constants break) and
		 * OBJ_START pointing at a page the SP has never fetched from,
		 * so the per-address cache cannot answer for it.
		 *
		 * Two questions of one boot: does the submission still retire
		 * 4/4, and does the box turn grey.
		 */
		const uint32_t fsObjOff = (128U << 16) | (0U << 25);
		/*
		 * b555 -- AND AFTER THE FLIP, THIS DECLARES PAGE B TOO.
		 *
		 * Eight of the fifteen drawing slots (5, 7, 8, 9, 10-13) emit a
		 * re-bind of their own, and until now it named arm 3's page.
		 * Leaving it that way would put two different addresses in the
		 * "after" column of b555's paired table, and a reader could not
		 * tell which draw declared what. So the flip's address wins here
		 * as well: every drawing submission after the flip names page B,
		 * whichever slot it is.
		 *
		 * This is not a second variable. It is the same variable -- the
		 * address the fragment stage is told to read -- made consistent
		 * across the two places this driver writes it.
		 */
		const uint32_t fsObjStart =
		    (gOP2FsAltOn && gOP2FsAltPhys != 0U)
		    ? (uint32_t)gOP2FsAltPhys : (uint32_t)gOP2FsPagePhys;

		/*
		 * b517 -- say so, every time. If arm 5 comes back white, the
		 * first thing to rule out is that the packets were never
		 * emitted, and a boot cannot rule that out from its result.
		 */
		IOLog("OP2 GPU8916 F4b-2a: FS re-bind (arm %u) objoff 0x%08x "
		    "objstart 0x%08x (page 0x%08x, bind_in_draw %u)\n",
		    (unsigned)gOP2FsWhere, fsObjOff, fsObjStart,
		    (uint32_t)gOP2FsPagePhys,
		    (unsigned)A306_D4_BIND_IN_DRAW);

		w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG,
		    &fsObjOff, 1);
		w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG + 1U,
		    &fsObjStart, 1);

		/*
		 * b518 -- ARM 7: THE SAME TWO REGISTERS, PLUS THE ONE PACKET
		 * WHOSE JOB IS TO LOAD A PROGRAM.
		 *
		 * b517 pointed the FS at a page the SP had never fetched from
		 * and the box did not move. That is not what a3xx.xml says
		 * should happen -- BUFFER mode means "execute out of state
		 * memory", i.e. fetch from OBJ_START -- so the address alone
		 * is not the whole load.
		 *
		 * What fd3 does that this driver has never done in a drawing
		 * submission is CP_LOAD_STATE with CP_STATE_TYPE_SHADER, and
		 * b408 is the boot that says what that packet means here: the
		 * upload carried kIr3MovOne while the page carried
		 * kIr3FsProbe, and the PAGE program ran. Read that as "the
		 * payload is not the program", not as "the packet does
		 * nothing" -- the packet is the one thing that can tell the SP
		 * a program changed, and BUFFER mode then refetches it from
		 * OBJ_START.
		 *
		 * So this arm is arm 5 plus exactly one packet: if the box
		 * turns grey, the latch is the absence of a load, and F4b-2a
		 * closes. If it stays white, the payload AND the address are
		 * both irrelevant and the fragment stage is not executing this
		 * page at all.
		 *
		 * The payload is the selected program anyway. In BUFFER mode
		 * b408 says it is not what runs, and if that reading is wrong
		 * the payload gives 0.5 as well, so the arm cannot fail for
		 * the reason it was not written for.
		 *
		 * This is the last arm in the list on purpose: it is the only
		 * one that adds a packet b344 saw wedge the pipe, and a wedge
		 * here must not cost the arms before it.
		 */
		if (gOP2FsWhere == 7U) {
			const uint32_t *prog =
			    kOp2FsProgs[gOP2FsProg].prog;

			IOLog("OP2 GPU8916 F4b-2a: b518 arm 7 FS shader load "
			    "%u inst %u dwords (objstart 0x%08x, page "
			    "0x%08x, prog %u)\n", (unsigned)A306_INSTRLEN,
			    (unsigned)(A306_INSTRLEN * 2U), fsObjStart,
			    (uint32_t)gOP2FsPagePhys,
			    (unsigned)gOP2FsProg);
			w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
			    CP_STATE_TYPE_SHADER, 0, A306_INSTRLEN, prog,
			    A306_INSTRLEN * 2U);
		}
		/*
		 * b519 -- ARMS 8 AND 9: THE SAME LOAD, THROUGH THE TRANSPORT
		 * THAT IS MEASURED TO WORK IN A DRAWING SUBMISSION.
		 *
		 * Arm 7 failed and it should not have: the address registers
		 * retired 4/4 and the load packet was emitted, and the box
		 * stayed white. But arm 6 proved in the same boot that a
		 * CP_LOAD_STATE from this stream DOES reach the SP -- the
		 * constant block moved and the colour changed with it. The
		 * difference between the two loads is not the packet, it is
		 * STATE_SRC:
		 *
		 *   the constant load   SS_INDIRECT   works (arm 6, and b419)
		 *   the shader load     SS_DIRECT     inert (arm 7, and b408)
		 *
		 * b419/b420 already established that split for constants: the
		 * direct form does not deliver in the submission that draws,
		 * the indirect form does, which is why the constant load in
		 * this stream has been INDIRECT since b420. The shader load has
		 * only ever been tried DIRECT, and b408 -- the boot that
		 * concluded "the payload is not the program" -- used the direct
		 * form too. So b408 never tested the shader load; it tested the
		 * inert form of it.
		 *
		 * One packet differs from arm 7: the same bytes, from a page,
		 * by address. The page is arm 3/5/7's, which drawPrepare()
		 * fills with the SELECTED program, so the name still decides
		 * what the page holds.
		 *
		 * Arms 8 and 9 differ only in the NAME: fo1 is 0.5 and fo2 is
		 * 0.25. Two different colours from one code path is the
		 * per-name claim itself, and 0.25 is there because the program
		 * already running produces 0xffffffff -- a control expecting
		 * 0xffffffff could pass without anything happening.
		 */
		if (gOP2FsWhere == 8U || gOP2FsWhere == 9U) {
			const uint32_t src = (uint32_t)gOP2FsPagePhys;

			IOLog("OP2 GPU8916 F4b-2a: b519 arm %u FS shader load "
			    "INDIRECT %u inst from 0x%08x (prog %u)\n",
			    (unsigned)gOP2FsWhere, (unsigned)A306_INSTRLEN,
			    src, (unsigned)gOP2FsProg);
			w = op2_c3_load_state_indirect(ring, w,
			    CP_STATE_BLOCK_FS, CP_STATE_TYPE_SHADER, 0,
			    A306_INSTRLEN, src);
		}
		/*
		 * b520 -- ARMS 10-13: WHAT THE INIT-TIME BIND DECLARES AND THIS
		 * STREAM NEVER DOES.
		 *
		 * b519 settled the transport question in the negative. An
		 * INDIRECT shader load was emitted from a page holding 0.5
		 * (arm 8, prog 1) and again from one holding 0.25 (arm 9,
		 * prog 2), both retired 4/4, and both boxes stayed
		 * 0xffffffff. So CP_LOAD_STATE type SHADER does not load a
		 * program on this part in EITHER transport -- and arm 6, in
		 * the same boot, still moved the constant block and still
		 * changed the colour. The constant file is re-read per draw.
		 * The program is not.
		 *
		 * That asymmetry is the normal shape of the hardware: constants
		 * are data, read when a fragment needs them; the program is
		 * loaded into the SP's instruction store at BIND time. So the
		 * question is no longer "which packet" but "what does a bind
		 * say that this stream does not".
		 *
		 * stateProbe() writes seven things the drawing submission
		 * writes none of, and the address pair b517 proved safe is not
		 * among them:
		 *
		 *   HLSQ_VS/FS_CONTROL   CONSTLENGTH, CONSTSTARTOFFSET,
		 *                        INSTRLENGTH -- "the fragment program is
		 *                        five instructions and reads this many
		 *                        constants"
		 *   SP_FS_CTRL_REG0 d0   THREADMODE, INSTRBUFFERMODE,
		 *                        ALUSCHMODE, the register footprints,
		 *                        SHADERLENGTH
		 *   SP_FS_CTRL_REG1     CONSTLEN, CONSTFOOTPRINT (0x22e1, a
		 *                       separate register -- 0x22e0..0x22e2 is
		 *                       CTRL_REG0, CTRL_REG1, OBJ_OFFSET)
		 *   SP_FS_LENGTH_REG     the same count again
		 *   SP_FS_PVT_MEM        3 dwords of private-memory control
		 *   HLSQ_CONTROL_0       already written every draw
		 *   the four uploads     b519 says they are not the program
		 *
		 * So the bisection is: the address pair (safe, inert on its
		 * own) plus ONE declaration at a time.
		 *
		 *   10  + HLSQ_VS/FS_CONTROL, both dwords, the init values
		 *   11  + 0x22e0..0x22e2: CTRL_REG0, CTRL_REG1, OBJ_OFFSET
		 *   12  + both
		 *   13  + the WHOLE op2_c3_shader_bind, then the address pair
		 *       again so the FS still ends up reading the 0.5 page
		 *
		 * Arm 13 is last and it is the one b344 saw wedge. It is also
		 * the arm that must not be judged on a white box: the bind
		 * points the FS at the SHARED page, whose +984 holds
		 * kIr3MovOne, so a bind that "worked" and a bind that did
		 * nothing would both read 0xffffffff. Re-writing the address
		 * pair afterwards is what makes its colour mean something.
		 *
		 * Every value below is copied from the init stream, not
		 * re-derived. This boot varies WHICH group, not what it says;
		 * re-deriving them would put a second variable in the arm.
		 */
		if (gOP2FsWhere >= 10U && gOP2FsWhere <= 13U) {
			const uint32_t fsc[3] = {
			    (0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
			        (1U << 18) | (1U << 20) | (1U << 21) |
			        ((A306_INSTRLEN & 0xffU) << 24),
			    (A306_CONSTLEN & 0x3ffU) |
			        (A306_CONSTFOOTPRINT << 10) | (63U << 24),
			    (128U << 16) | (0U << 25),
			};
			const uint32_t hlsq[2] = {
			    (A306_CONSTLEN & 0x3ffU) | (0U << 12) |
			        ((A306_INSTRLEN & 0xffU) << 24),
			    (A306_CONSTLEN & 0x3ffU) | (128U << 12) |
			        ((A306_INSTRLEN & 0xffU) << 24),
			};
			const bool wantHlsq =
			    (gOP2FsWhere == 10U || gOP2FsWhere == 12U);
			const bool wantCtrl =
			    (gOP2FsWhere == 11U || gOP2FsWhere == 12U);

			IOLog("OP2 GPU8916 F4b-2a: b523 arm %u declares "
			    "hlsq %u ctrl %u bind none (page 0x%08x, prog %u)\n",
			    (unsigned)gOP2FsWhere, (unsigned)wantHlsq,
			    (unsigned)wantCtrl,
			    (uint32_t)gOP2FsPagePhys,
			    (unsigned)gOP2FsProg);

			if (gOP2FsWhere == 13U) {
				/*
				 * b522 -- arm 13 IS RETIRED, not re-run.
				 *
				 * It answered twice: b520 with this
				 * driver's order and b521 with fd3's both
				 * read fences 0/4 and left every later
				 * draw at 0/0. Running it again would
				 * cost the second process's pass and buy
				 * nothing, and a boot that contains a
				 * wedge has exactly one valid pass.
				 *
				 * So arm 13 is now an inert control: it
				 * changes nothing. In b523 that is what
				 * keeps the boot alive long enough to
				 * see whether b522's panic was the page
				 * write or something older.
				 */
				IOLog("OP2 GPU8916 F4b-2a: b523 arm 13 "
				    "RETIRED (the bind wedged in b520 and "
				    "b521) -- inert control\n");
			} else {
				if (wantHlsq) {
					w = op2_c3_type0(ring, w,
					    A3XX_HLSQ_VS_CONTROL_REG, hlsq, 2);
				}
				if (wantCtrl) {
					w = op2_c3_type0(ring, w,
					    A3XX_SP_FS_CTRL_REG0, fsc, 3);
				}
			}
		}
	}

	/*
	 * b378 -- the resolve pass: the one RB write path that does not go
	 * through the fragment pipeline at all.
	 *
	 * Everything this driver has ever tried writes through the MRT. GRAS
	 * emits fragments, the RB applies the ROP and stores them at
	 * BUF_BASE. Every primitive fails there -- a 4092 px point and a
	 * full-screen immediate rectlist alike -- while a control dword in the
	 * same submission, through the same address, proves the target is
	 * live (b377). So the fragment is lost somewhere between GRAS and the
	 * RB, and no register comparison has found it.
	 *
	 * RB_COPY_RESOLVE is a different engine. fd3 uses it as its *primary*
	 * way of getting pixels into memory -- render into GMEM, then resolve
	 * (fd3_gmem.c:330-350) -- so it is known to work on a3xx silicon, and
	 * it writes RB_COPY_DEST_BASE whether or not a fragment was ever
	 * produced. Its source is GMEM, which is uninitialised here; that does
	 * not matter, because a copy that runs overwrites the destination with
	 * *something*, and the destination is pattern-filled and controlled.
	 *
	 *   target changes      the RB's write path to system memory works,
	 *                       and every `changed 0` in this project is a
	 *                       statement about the fragment path only
	 *   target unchanged    the RB cannot write to system memory in any
	 *                       mode this driver can configure, and all the
	 *                       fragment work has been aimed one stage too
	 *                       far downstream
	 *
	 * Field notes (a3xx.xml): RB_MODE_CONTROL RENDER_MODE bits 8..10 =
	 * RB_RESOLVE_PASS(2), no GMEM_BYPASS; RB_RENDER_CONTROL gets
	 * DISABLE_COLOR_PIPE(12) | ENABLE_GMEM(13) | BIN_WIDTH, which is what
	 * fd3_gmem.c:417 writes for its resolve; RB_COPY_CONTROL MODE bits 4..6
	 * = RB_COPY_RESOLVE(1) with GMEM_BASE 0; RB_COPY_DEST_BASE takes the
	 * raw address (same convention as BUF_BASE in bypass mode); DEST_PITCH
	 * and DEST_INFO are pitch>>5 and LINEAR|R8G8B8A8|COMPONENT_ENABLE(0xf).
	 */
	if (A306_D4_RESOLVE_PASS && numIdx == A306_D4_RESOLVE) {
		const uint32_t mode = (2U << 8) | (1U << 15);
		const uint32_t rbrc = (1U << 12) | (1U << 13) |
		    A306_D4_BIN_WIDTH;
		const uint32_t sc = (2U << 4) | (1U << 12);
		const uint32_t copy[4] = {
			(1U << 4),                      /* MODE = RESOLVE, GMEM 0 */
			A306_BUF_BASE(tgtPhys),         /* DEST_BASE, shr=5      */
			(A306_TGT_PITCH >> 5),          /* DEST_PITCH, bytes >> 5 */
			(8U << 2) | (0xfU << 14),       /* LINEAR|RGBA8|enable f  */
		};
		/*
		 * b383 -- fd3_emit_tile_gmem2mem (fd3_gmem.c:350), written
		 * out in its own order. b378 had five of these registers and
		 * b382 added a sixth; the function has fifteen. The eight
		 * that were missing are the ones that decide whether the copy
		 * has geometry at all:
		 *
		 *   RB_DEPTH_CONTROL / RB_STENCIL_CONTROL / STENCILREFMASK
		 *       ZFUNC NEVER, all stencil ops KEEP -- fd3 kills the
		 *       depth and stencil paths outright so nothing can
		 *       reject the resolve's fragments.
		 *   GRAS_CL_VPORT (6 dwords)
		 *       the resolve still rasterises a rectlist, and without
		 *       a viewport that rect covers nothing. This is the one
		 *       omission most likely to explain b378 on its own.
		 *   GRAS_SU_MODE_CONTROL / GRAS_CL_CLIP_CNTL
		 *       clipping off, line width 0.
		 *   GRAS_SC_WINDOW_SCISSOR
		 *       fd3 scissor to the full surface.
		 *   VFD_INDEX_MIN..INDEX_OFFSET = 0, 2, 0, 0
		 *       the index range of a 2-vertex rectlist.
		 *   CP_WAIT_FOR_IDLE before the viewport
		 *       fd3's fd_wfi. It is in the middle of its state block,
		 *       not just before the draw, and that is where it goes.
		 *
		 * The one substitution: fd3 draws DI_PT_RECTLIST with
		 * DI_SRC_SEL_AUTO_INDEX and two vertices out of a real vertex
		 * buffer, through its solid program. This driver's vertex
		 * shader places its vertex from constants and ignores
		 * attributes, so an AUTO_INDEX rectlist would collapse to a
		 * point. The immediate rectlist carries the same 64x64 extent
		 * without needing a vbuf. That is the only respect in which
		 * this is not fd3's block, and it is the thing to suspect if
		 * the copy is silent again.
		 */
		const uint32_t spc = (1U << 16) | (1U << 18) | (1U << 20);
		const uint32_t znever = 0U;              /* ZFUNC(FUNC_NEVER)   */
		const uint32_t stnever = 0U;             /* all FUNC_NEVER/KEEP */
		const uint32_t sref[2] = { 0xff000000U, 0xff000000U };
		const uint32_t su = 0U;                  /* LINEHALFWIDTH(0)    */
		const uint32_t clip = 0U;
		const uint32_t vport[6] = {
			A306_D4_HALF,                    /* XOFFSET = w/2 - 0.5 */
			0x42000000U,                     /* XSCALE  = w/2       */
			A306_D4_HALF,                    /* YOFFSET = h/2 - 0.5 */
			0xc2000000U,                     /* YSCALE  = -(h/2)    */
			0x00000000U,                     /* ZOFFSET = 0.0       */
			0x3f800000U,                     /* ZSCALE  = 1.0       */
		};
		const uint32_t pvtc = 0x240U;            /* fd3 no-varyings     */
		const uint32_t wsc[2] = {
			0U,                              /* TL (0,0)            */
			(A306_TGT_W - 1U) |
			    ((A306_TGT_H - 1U) << 16),   /* BR (63,63)          */
		};
		const uint32_t vidx[4] = { 0U, 2U, 0U, 0U };

		w = op2_c3_type0(ring, w, 0x2100U, &znever, 1);
		w = op2_c3_type0(ring, w, 0x2104U, &stnever, 1);
		w = op2_c3_type0(ring, w, 0x2108U, sref, 2);
		w = op2_c3_type0(ring, w, 0x2070U, &su, 1);
		w = op2_c3_type0(ring, w, 0x2040U, &clip, 1);

		ring[w++] = cp_type3_packet(CP_WAIT_FOR_IDLE_OP, 1);
		ring[w++] = 0U;

		w = op2_c3_type0(ring, w, 0x2048U, vport, 6);
		w = op2_c3_type0(ring, w, 0x22c0U, &spc, 1);
		w = op2_c3_type0(ring, w, 0x20c0U, &mode, 1);
		w = op2_c3_type0(ring, w, 0x20c1U, &rbrc, 1);
		w = op2_c3_type0(ring, w, 0x2072U, &sc, 1);
		w = op2_c3_type0(ring, w, 0x21ecU, &pvtc, 1);
		w = op2_c3_type0(ring, w, 0x2079U, wsc, 2);
		w = op2_c3_type0(ring, w, 0x2242U, vidx, 4);
		w = op2_c3_type0(ring, w, 0x20ecU, copy, 4);
	}

	/*
	 * b384 -- RB_COPY_CLEAR. See A306_D4_CLEAR for what the boot decides.
	 *
	 * The four dwords are a pattern no buffer in this driver contains, so
	 * a hit cannot be confused with the fill pattern (0xdeadbeef), with the
	 * shader's red (0x00ff0000), with b348's calibration, or with the CP
	 * control (0xdeadbe01). The scan already reports the first changed
	 * dword's value, so one boot names both the address and the author.
	 */
	if (numIdx == A306_D4_CLEAR) {
		const uint32_t cc[4] = {
			0x11223344U, 0x55667788U, 0x99aabbccU, 0xddeeff00U,
		};
		const uint32_t mode = (0U << 8) | (1U << 15);
		const uint32_t rbrc = (1U << 12) | (1U << 13) |
		    A306_D4_BIN_WIDTH;
		const uint32_t copy[4] = {
			(2U << 4),                      /* MODE = RB_COPY_CLEAR  */
			A306_BUF_BASE(tgtPhys),         /* DEST_BASE, shr=5      */
			(A306_TGT_PITCH >> 5),          /* DEST_PITCH, bytes >> 5 */
			(8U << 2) | (0xfU << 14),       /* LINEAR|RGBA8|enable f  */
		};

		w = op2_c3_type0(ring, w, 0x20e8U, cc, 4);
		w = op2_c3_type0(ring, w, 0x20c0U, &mode, 1);
		w = op2_c3_type0(ring, w, 0x20c1U, &rbrc, 1);
		w = op2_c3_type0(ring, w, 0x20ecU, copy, 4);
	}

	/*
	 * b380 -- arm the sample counter before the draw. COPY means "on
	 * ZPASS_DONE, write the counters to RB_SAMPLE_COUNT_ADDR".
	 */
	if (A306_D4_SAMPLE_CNT) {
		const uint32_t cntAddr[2] = {
			statusPhys + A306_D4_SAMPLE_DW * 4U, 0U,
		};
		const uint32_t copy = 2U;   /* RB_SAMPLE_COUNT_CONTROL.COPY */
		const uint32_t perf = 1U;   /* RBBM_PERFCTR_CTL.ENABLE */

		w = op2_c3_type0(ring, w, 0x2111U, cntAddr, 2);
		w = op2_c3_type0(ring, w, 0x2110U, &copy, 1);
		w = op2_c3_type0(ring, w, 0x0080U, &perf, 1);
	}

	/* F1 -- the state retired. If this is missing, F0 named the innocent. */
	w = op2_c3_fence(ring, w, statusPhys, f1Dw, f1Val);

	/*
	 * b364 -- the target-reachability probe: ONE CP_MEM_WRITE into the
	 * render target, here, between F1 and the flush. Everything before
	 * this is state and everything after is the draw, so it is a single
	 * mem write inside a mixed stream rather than a burst (see
	 * gOP2C3TargetProbeDw for why that distinction cost a boot).
	 *
	 * If this dword reads back as 0xdeadbe01 the target's physical
	 * address is reachable and the scan is honest -- which after b362 is
	 * the assumption carrying the whole conclusion. If it does not, the
	 * buffer is the fault and no further register work can find it.
	 */
	if (gOP2C3TargetProbeDw != ~0U) {
		w = op2_c3_fence(ring, w, tgtPhys, gOP2C3TargetProbeDw,
		    0xdeadbe01U);
	}

	/*
	 * The HLSQ flush, immediately before every draw -- which is what fd3
	 * does and what step 6 of b319 was for, until it became step 0.
	 *
	 * It is now first because b319 made it the leading suspect. Steps 0-3
	 * there all retired their draw fences 3/3 with the stream fully
	 * consumed, and all four left RBBM_STATUS with the RB still busy and
	 * nothing in the target. A fence after CP_DRAW_INDX proves the CP
	 * *accepted* the draw, not that the pipe finished it, so what those
	 * four steps actually show is four draws queued into a pipe that never
	 * drained. Without this flush the SP never sees the shader 2b loaded,
	 * which is exactly a pipe that waits forever.
	 *
	 * It was ordered last while it was untested, on the theory that it is
	 * the only packet that can wedge. b319 showed the wedge came from
	 * somewhere else, and a hypothesis that is never reached cannot be
	 * tested -- so the most likely one goes first, and the b319 steps are
	 * its control.
	 */
	/*
	 * b419 -- fd3's HLSQ_CONTROL_0 VALUE, WHICH WE HAVE NEVER WRITTEN.
	 *
	 * b416 put HLSQ_CONTROL_0 into the drawing submission for the first
	 * time and used A306_HLSQ0_KICK -- bits 4, 6 and 9. a3xx.xml:1101
	 * names bit 9 SPSHADERRESTART and bit 29 SPCONSTFULLUPDATE, and
	 * fd3's value for this register (fd3_gmem.c:204-207) carries
	 * SPCONSTFULLUPDATE. KICK does not. So every boot so far has told
	 * HLSQ "a program was just written" and never "constants were just
	 * written", which is the bit a constant load needs.
	 *
	 * The supporting fact is already in this file: stateProbe() -- the
	 * one submission whose four CP_LOAD_STATEs retire their fences --
	 * has used A306_HLSQ0, bit 29 included, since it was written. The
	 * submissions that draw have all used KICK. That asymmetry has
	 * never been explained, and this boot removes it.
	 *
	 *   4/4 and 0x40ffffff   bit 29 was the commit: the load lands and
	 *                        the constant path is closed
	 *   4/4 and 0x00ffffff   the draw runs and the data still does not
	 *                        land: STATE_BLOCK or the encoding, with
	 *                        every ordering variable now measured
	 *   <4/4                 bit 29 does not rescue the load either
	 *
	 * w=154: the stream is the same length as b416 because a bit
	 * changed, not a packet.
	 */
	{
		const uint32_t v[4] = {
			A306_HLSQ0, A306_HLSQ1, A306_HLSQ2, A306_HLSQ3
		};

		w = op2_c3_type0(ring, w, A3XX_HLSQ_CONTROL_0_REG, v, 4);
	}

	ring[w++] = cp_type3_packet(CP_EVENT_WRITE_OP, 1);
	ring[w++] = CP_EVENT_HLSQ_FLUSH;

	/*
	 * b334 -- the one variable: a drain point before the draw.
	 *
	 * The driver has never emitted CP_WAIT_FOR_IDLE. The recorded reason for
	 * leaving it out was written for the C3 probe -- "it retires only when
	 * the engine reports idle, and we do not yet know that it ever will" --
	 * and that reason expired at b329, which showed me=0 with the barrier
	 * completing. The engine does report idle.
	 *
	 * freedreno brackets its state with it: OUT_WFI() is
	 * CP_WAIT_FOR_IDLE with one dword (fr_rb.h:392), and a3xx_gpu.c:68 runs
	 * HLSQ_FLUSH -> CP_WAIT_FOR_IDLE -> the timestamp. We have the flush and
	 * the timestamp and no wait between them.
	 *
	 * It goes here, after every state group and after F1 has already proved
	 * the state retired, so the pipe is known idle at this point and the
	 * wait cannot itself be the thing that hangs.
	 */
	ring[w++] = cp_type3_packet(CP_WAIT_FOR_IDLE_OP, 1);
	ring[w++] = 0U;

	/*
	 * b337 -- NO timestamp events at all, one event packet per submission.
	 *
	 * b336 put a CP_MEM_WRITE immediately after the CACHE_FLUSH_TS control
	 * and ran it with the draw packet removed. The result was unambiguous
	 * and it was about the probe, not the pipe:
	 *
	 *   step 0/3 b336: NO DRAW, structural control: ... fences 2/4
	 *   step 0 ts ctrl=0x00000000 vs=0xdeadbeef ps=0xdeadbeef
	 *
	 * With no draw in the stream the control still fired and F2 still did
	 * not land, so the CP stopped between the two -- i.e. a CP_MEM_WRITE
	 * immediately behind a CACHE_FLUSH_TS wedges the CP. That is b330's
	 * family of hazard again (two adjacent event packets deadlock it), and
	 * it means b336 measured its own fence placement.
	 *
	 * So the timestamps go. The stage-done events were never authoritative
	 * (no a3xx driver emits them) and the control's only job was to prove
	 * the event mechanism works -- which F0/F1 already prove for the
	 * mechanism that is left. What remains is one event packet per
	 * submission (the barrier) and four fences, and the fences are the
	 * whole argument:
	 *
	 *   F2 missing             the CP never got past CP_DRAW_INDX
	 *   F2 landed, F3 missing  it walked past the draw and died at the barrier
	 *   4/4                    the draw retired
	 */
	/*
	 * b403 RESULT: THE DRAW WEDGED. `fences 3/4` -- F3, the fence behind
	 * CP_DRAW_INDX, never landed -- the sample counter read 0 of 16 dwords
	 * and the target was untouched (0xa5a5a5a5 over all 4,096). So a
	 * CP_LOAD_STATE between the state writes and the draw stops the CP at
	 * the draw, exactly as b367's two scratch writes ahead of the draw
	 * did. The question it asked (does HLSQ's constant RAM survive the
	 * drawState() submission?) is therefore still open, but this is not
	 * the way to ask it: one packet in front of the draw is enough to
	 * lose the draw entirely, and a boot with no fragments measures
	 * nothing about the constants.
	 *
	 * The packet is removed here. The next question is asked with a field
	 * instead: CONSTFOOTPRINT.
	 */
	/*
	 * b420 -- SS_INDIRECT: THE ONE FIELD IN THIS PACKET NEVER EXERCISED.
	 *
	 * b419 closed the last doubt about the direct form's encoding and its
	 * surrounding state: every field verified against mesa 25.0.7, fd3's
	 * HLSQ_CONTROL_0 value written, the flush and the WFI already present,
	 * and the draw still did not retire. Six boots, one variable each.
	 *
	 * What none of them varied is STATE_SRC. Every load this driver has
	 * ever emitted is SS_DIRECT -- the CP writing the payload out of the
	 * ring. fd3's BO-backed path is SS_INDIRECT, where the packet carries
	 * an address and HLSQ fetches the data itself. That is a different
	 * engine path for the same fields, and it is the only untested variable
	 * left inside the packet.
	 *
	 * The payload is unchanged: the same 16 dwords of kFsConst, the same
	 * NUM_UNIT 8, the same DST_OFF 0 and the same block and type. Only the
	 * source of the bytes changes -- page 0x%08x instead of the ring.
	 *
	 * Three dwords instead of nineteen, so w goes 154 -> 138. b417 also
	 * measured 138 with an empty direct load, so the length alone does not
	 * identify this boot; the banner and the fence pattern do.
	 */
	if (gOP2ConstPhys != 0U) {
		/*
		 * b423 -- THE SAME TRANSPORT FOR THE VERTEX STAGE.
		 *
		 * b422 put the vertex at the target's corner while kVsConst
		 * says (0.5,0.5), which lands at dw 1007 or 3055. So the VS
		 * is not reading the block the state submission uploads, and
		 * that upload is op2_c3_load_state -- SS_DIRECT, the transport
		 * b420 proved does not deliver in the submission that draws.
		 *
		 * This is b420's fix applied to the VS: the same 16 dwords of
		 * kVsConst, the same NUM_UNIT 8 and DST_OFF 0, moved into a
		 * page and named instead of carried. Three dwords.
		 */
		w = op2_c3_load_state_indirect(ring, w, CP_STATE_BLOCK_VS,
		    CP_STATE_TYPE_CONSTANTS, 0, 8, gOP2ConstPhys + 64U);
		/*
		 * b583 -- THE LOAD, NAMED, AND ISSUED TWICE.
		 *
		 * b582 (§7.114) measured the state the draw reads as ZERO at
		 * exactly every thirtieth submission: the probe ran (G and B
		 * are immediates) and both constants it reads came back 0.
		 * Zero is not stale -- stale would name the previous arm, and
		 * no arm has R = 0. So either the load did not take effect, or
		 * the state was cleared after it.
		 *
		 * TWO THINGS, and only one of them changes the mechanism:
		 *
		 * 1. THE ADDRESS, printed per arm (the b562 rule). `base` is
		 *    what the packet's third dword declares, `phys` the page
		 *    the CPU wrote, `off` the block's offset in it. If `base`
		 *    were 0 on exactly the bad arms, the GPU would be reading
		 *    address 0 and the zeros would be explained by the address
		 *    rather than by the load. This costs nothing and excludes
		 *    a whole family.
		 *
		 * 2. THE SECOND LOAD. The same packet, same block, same
		 *    destination, same base, emitted twice in a row. A load is
		 *    idempotent, so nothing about the intended state changes;
		 *    what changes is how many times the CP is asked to do it.
		 *
		 * THE THREE ANSWERS, and they are all different:
		 *
		 *   the eight arms stop being zero -> a single load is
		 *     occasionally LOST, and doubling masks it. The next boot
		 *     is about why every thirtieth packet is dropped.
		 *   the period MOVES (30 -> ~24, since the load's state grows
		 *     by a quarter) but the arms are still zero -> the CP's
		 *     indirect-state store is a fixed-size arena that wraps,
		 *     and the period is its size divided by the state volume.
		 *   the period stays exactly 30 and the arms are still zero ->
		 *     a submission count, not a volume, and the state is being
		 *     cleared AFTER the load. The next boot then looks at what
		 *     the draw itself writes.
		 */
		{
			/*
			 * b584 -- ONE LOAD AGAIN, AND THE LINE KEEPS ITS JOB.
			 *
			 * b583 (§7.116) emitted this packet twice and measured
			 * the duplicate inert: the stream grew by exactly the
			 * 3 dwords the second packet costs, all 120 arms kept
			 * their colour, and the period did not move. So the
			 * duplicate is a revert to a measured baseline, not a
			 * variable, and b584 is b582 plus one line.
			 *
			 * The line stays because it is what made the eight
			 * arms nameable: `off` here is the offset the LOAD
			 * declares, and b583 measured base == phys + off on
			 * 120/120 with phys != 0 on 120/120. That is the
			 * address family excluded by measurement, and it is
			 * the premise b584 rests on.
			 */
			const uint32_t base = gOP2ConstPhys + gOP2C3FsConstOff;
			static uint32_t saidArm;

			if (saidArm != gOP2ArmN) {
				saidArm = gOP2ArmN;
				IOLog("OP2 GPU8916 F4b-2b: b584 L arm %u "
				    "base 0x%08x phys 0x%08x off %u num 8 "
				    "loads 1\n",
				    (unsigned)gOP2ArmN, (unsigned)base,
				    (unsigned)gOP2ConstPhys,
				    (unsigned)gOP2C3FsConstOff);
			}
			w = op2_c3_load_state_indirect(ring, w,
			    CP_STATE_BLOCK_FS, CP_STATE_TYPE_CONSTANTS,
			    A306_FS_CONST_DSTOFF, 8, base);
		}
	} else {
		w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_VS,
		    CP_STATE_TYPE_CONSTANTS, 0, 8, kVsConst, 16);
		/*
		 * The page was never set up, so the indirect form would name
		 * address 0. Fall back to the direct load rather than measure a
		 * fault this boot did not intend: w=154 here means the
		 * fallback ran, and that is the honest reading.
		 */
		w = op2_c3_load_state(ring, w, CP_STATE_BLOCK_FS,
		    CP_STATE_TYPE_CONSTANTS, A306_FS_CONST_DSTOFF, 8,
		    kFsConst, 16);
	}
	/*
	 * b561 -- THE TEXTURE BIND, IN THE SAME SUBMISSION AS THE DRAW.
	 *
	 * op2_c3_tex_state() has existed since b472 and had no caller, so TPL1
	 * has never been told where a texture's sampler, descriptor or mip
	 * table live. It goes here, after the constants and before the draw
	 * packet, because that is where fd3's emit_textures sits relative to
	 * the draw it serves -- and because SS_INDIRECT (which it uses) is the
	 * transport b420/b423 measured as the one that delivers in the
	 * submission that draws.
	 *
	 * Gated on gOP2FsTex: every draw before the flip, and every draw in
	 * every other path, keeps the stream it has always had. A texture bind
	 * in a submission whose fragment program never samples would be a
	 * change with no measurement behind it.
	 *
	 * b603 -- AND ON gOP2BandVar, WHICH IS NOT OPTIONAL.
	 *
	 * kIr3FsVarTex ends in `sam`, so the band's submission must carry the
	 * sampler state, the descriptor and the mip table or the fetch reads an
	 * unbound texture. `gOP2FsTex` is the SWEEP's flag: it is set by the
	 * arm machinery and false for the band, so without this second term the
	 * b603 draw would execute `sam` with nothing bound and the result would
	 * be a fault or a garbage texel -- and either would look like "the
	 * varying did not arrive", which is the wrong conclusion from the right
	 * observation. The band is the one draw that samples without being an
	 * arm, so it is the one draw that needs the state without the flag.
	 *
	 * Fifteen dwords against a 1024-dword reservation (the stream is 138),
	 * so the room arithmetic is unchanged.
	 */
	/*
	 * b618 -- THE BAND GETS ITS TEXTURE STATE BACK, ON ITS OWN FLAG.
	 *
	 * b604 disabled b603's second term (`|| gOP2BandVar`) to bisect the
	 * wedge, and it was never restored because nothing after it reached
	 * the fetch. The band's program ends in `sam` again, and with the
	 * varying gone there is no `gOP2BandVar` to test, so the term becomes
	 * `gOP2BandTex` -- set in the band entry point and cleared with it.
	 * The condition's SHAPE is b604's, which booted; only the flag moves.
	 */
	if ((gOP2FsTex || gOP2BandTex != 0U) && gOP2ConstPhys != 0U) {
		w = op2_c3_tex_state(ring, w, gOP2ConstPhys);
	}

	if (numIdx == A306_D4_NO_DRAW) {
		/* no CP_DRAW_INDX -- see above */
	} else if (numIdx == A306_D4_RECT_FD3 ||
	    numIdx == A306_D4_RECT_FULL || numIdx == A306_D4_RESOLVE ||
	    numIdx == A306_D4_CLEAR) {
		/*
		 * b362 -- fd3's immediate-mode rectlist, five payload dwords
		 * (fd3_gmem.c:283-291). The vertices are the two indices; for
		 * DI_PT_RECTLIST with DI_SRC_SEL_IMMEDIATE the pair is the
		 * rectangle's extent, so (2,1) is fd3's own 2x1 clear rect
		 * and (64,64) covers the whole target.
		 *
		 * This draw needs no vertex shader, no constant file and no
		 * VFD fetch, which is the point of it: if it writes, the
		 * fragment path from GRAS to memory is sound and the fault is
		 * the VS/VPC position handoff; if it is silent too, nothing in
		 * this driver can produce a fragment and the target/state is
		 * wrong in a way no register comparison found.
		 */
		const uint32_t ext = (numIdx == A306_D4_RECT_FD3) ?
		    1U : A306_TGT_H;   /* CLEAR resolves the whole 64x64 too */

		ring[w++] = cp_type3_packet(CP_DRAW_INDX_2_OP, 5);
		ring[w++] = 0U;                 /* viz query info      */
		ring[w++] = A306_DI_RECTLIST_IMM;
		ring[w++] = 2U;                 /* NumIndices          */
		ring[w++] = ext;                /* rect width          */
		ring[w++] = ext;                /* rect height         */
	} else {
		/* The draw: auto-indexed, three payload dwords. */
		ring[w++] = cp_type3_packet(CP_DRAW_INDX_OP, 3);
		ring[w++] = 0U;                 /* viz query info      */
		/*
		 * b429 -- the only field that differs from b428's draw. Three
		 * auto-indexed vertices are one triangle list triangle; the
		 * same three under PRIM_TYPE 9 are three point sprites, which
		 * is the control this define can be flipped back to.
		 */
		ring[w++] = A306_D4_TRIS ? A306_DI_TRILIST : A306_DI_ONE_POINT;
		ring[w++] = numIdx;             /* NumIndices          */
	}

	/* F2 -- the CP accepted the draw and moved on. See the note above. */
	w = op2_c3_fence(ring, w, statusPhys, f2Dw, f2Val);

	/*
	 * b472 -- A STREAM IN THE MIDDLE OF A BATCH DOES NOT DRAIN.
	 *
	 * b471 put six draws in one submission and saved 234 us of the 715 the
	 * frame model promised, and the reason is that every stream still ended
	 * in CP_WAIT_FOR_IDLE. Batching removed the CPU round trip and left the
	 * pipe draining between rectangles. The reference does not: OP2GPU.cpp's
	 * submitIndirectBuffer emits ONE CP_WAIT_FOR_IDLE for an arbitrary
	 * number of draws, at the end.
	 *
	 * So the tail of a stream -- WAIT, ZPASS_DONE, CACHE_FLUSH, F3 -- is now
	 * conditional, and op2_c3_panel_rects asks for it on the LAST stream
	 * only. The stream ends here, at F2, for every other draw.
	 *
	 * Why dropping the flush with the wait is correct, not merely cheaper:
	 * a CACHE_FLUSH that does not follow a drained pipe flushes a cache the
	 * draw may not have reached yet, which is worse than not flushing at
	 * all. The one flush at the end of the batch follows CP_WAIT_FOR_IDLE,
	 * so it covers every write the batch made -- all of it, because the
	 * pipe is in-order. ZPASS_DONE moves with it for the same reason: the
	 * sample counter is cumulative, so the last stream's ZPASS_DONE reports
	 * the whole batch and an intermediate one would report a partial count
	 * before the pipe was idle.
	 *
	 * What this cannot do is make the pipe faster. If the 52 us per 1000
	 * fragments measured by the fill ladder is a throughput limit, the six
	 * draws cost 415 us however they are batched and this changes nothing;
	 * the only saving available is the pipe-idle latency between draws.
	 * Both branches are pre-registered below.
	 */
	if (drain == 0U) {
		return w;
	}

	/*
	 * b357 -- CP_WAIT_FOR_IDLE, the packet that actually waits for the
	 * pipe, and the reason b356 measured nothing.
	 *
	 * b356 timed F3-F2 at 1, 1,024 and 65,536 vertices and got 27/30/29
	 * ticks -- flat. That looked like "the draw is discarded before the
	 * pipe", but it is a null result, and the file that says so is
	 * fd3_emit.h:94: fd3's `fd3_emit_cache_flush()` begins with
	 * `fd_wfi(batch, ring)` and *then* writes CACHE_FLUSH. The flush is
	 * the cache barrier; `fd_wfi` is the pipe barrier, and it is a
	 * separate packet. b349 recorded the same thing from the other side
	 * -- "CP_EVENT_CACHE_FLUSH does not wait for the pipe" -- and this is
	 * the second boot to build a timing on it. Any measurement whose only
	 * barrier is CACHE_FLUSH measures the CP and nothing else.
	 *
	 * CP_WAIT_FOR_IDLE is opcode 0x26 and takes one payload dword (the
	 * value is unused; measured in b315). Placed here, between the draw
	 * and the flush, F3 cannot land until the pipe is idle -- so F3-F2
	 * now contains the pipe's work, which is the only way the vertex
	 * count can show up in this driver's numbers at all.
	 *
	 * The risk is real and is the point: if the pipe does not go idle,
	 * this packet does not retire and F3 never lands. That is a louder
	 * answer than a flat tick count, and it names the pipe rather than
	 * the CP.
	 */
	ring[w++] = cp_type3_packet(CP_WAIT_FOR_IDLE_OP, 1);
	ring[w++] = 0U;

	/* b505 -- Fa: did the wait itself retire? */
	if (probe != 0U) {
		w = op2_c3_fence(ring, w, statusPhys, faDw, faVal);
	}

	/*
	 * b380 -- ZPASS_DONE, the sample-counter flush. It goes here, after
	 * CP_WAIT_FOR_IDLE has proved the pipe is idle, so the counters it
	 * writes describe the draw that just ran. A type-0 write to a scratch
	 * register separates it from CACHE_FLUSH: b330/b336 showed that two
	 * adjacent event packets wedge the CP, and the packet between them
	 * costs two dwords.
	 */
	if (A306_D4_SAMPLE_CNT) {
		const uint32_t zero = 0U;

		ring[w++] = cp_type3_packet(CP_EVENT_WRITE_OP, 1);
		ring[w++] = A306_CP_EVENT_ZPASS_DONE;
		w = op2_c3_type0(ring, w, A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
	}

	/* b505 -- Fb: did the Z pass counter arrive? */
	if (probe != 0U) {
		w = op2_c3_fence(ring, w, statusPhys, fbDw, fbVal);
	}

	/*
	 * The cache barrier, then the fence. It does not wait for the pipe --
	 * CP_WAIT_FOR_IDLE above does -- it flushes what the pipe wrote.
	 */
	ring[w++] = cp_type3_packet(CP_EVENT_WRITE_OP, 1);
	ring[w++] = CP_EVENT_CACHE_FLUSH;

	/* F3 -- the pipe went idle after the draw. */
	w = op2_c3_fence(ring, w, statusPhys, f3Dw, f3Val);

	return w;
}

/*
 * b472 -- the draining form, which is what every caller but the batch wants.
 *
 * A single draw, or the last draw of a batch, must end in CP_WAIT_FOR_IDLE:
 * that packet is the only thing that makes F3 mean "the pipe finished". The
 * wrapper exists so the twelve existing call sites do not each grow an
 * argument that is always 1, and so a reader of a call site cannot mistake
 * which behaviour it gets.
 */
static uint32_t
op2_c3_sysmem_stream(uint32_t *ring, uint32_t statusPhys, uint32_t step,
    uint32_t numIdx, uint32_t tgtPhys, uint32_t fenceDw0, uint32_t fenceVal0)
{
	return op2_c3_sysmem_stream_d(ring, statusPhys, step, numIdx, tgtPhys,
	    fenceDw0, fenceVal0, 1U, 0U);
}

/*
 * Publish one stream and wait for its last fence. Returns how many of the
 * step's four fences landed (0..4), which is the whole diagnostic: 0 the
 * submission never ran, 1 the state group stopped the pipe, 2 the CP never
 * got past CP_DRAW_INDX, 3 the CP walked past the draw and died at the
 * barrier, 4 the draw retired.
 */
static uint32_t
op2_c3_sysmem_run(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t w, uint32_t fenceDw0, uint32_t fenceVal0)
{
	uint32_t landed = 0;

	op2_flush_dcache((vm_offset_t)ring, A306_RB_BYTES);
	op2_barrier();

#if A306_D4_NOHALT
	/*
	 * b444 -- THE COMMIT IS THE WPTR WRITE, NOT THE UNHALT.
	 *
	 * This driver has halted the CP around every submission since b313,
	 * with three IODelay(100) to let the halt settle, the write land, and
	 * the unhalt take. b442 measured those four delays at 492 us of a
	 * 997 us submission: half the cost of every draw was a handshake that
	 * a real driver does not perform.
	 *
	 * It is not needed. The ring is written first, flushed, and barriered;
	 * then WPTR is written, which is the only thing the CP watches. The
	 * CP cannot see a stream before the pointer that publishes it, so the
	 * halt adds nothing to the ordering that the flush and the barrier do
	 * not already give.
	 *
	 * The halt was also the reason op2_gpu_idle returned at once in the
	 * caller: it polls CP_ME_CNTL.BUSY, which a halted ME always clears.
	 * Without the halt that call could sit for up to 100 ms waiting for a
	 * CP that is simply working, so the caller's idle wait goes with it --
	 * the previous submission's fence already proved the CP had retired.
	 *
	 * PREDICTION
	 *
	 *   997 -> ~505 us per submission (492 of delays removed)
	 *   every pixel verdict identical: 19/19, 16/16, wrap 2996/1104,
	 *   rptr 0 both, added 1332 and added 0, probes 0/0/400 both
	 *
	 *   FAST     avg ~500 us and the fences still land 4/4. The halt was
	 *            never doing anything and the frame is ~1 ms, ~1,000 fps.
	 *   NOFENCE  fences 0/4 or 1/4. The CP only re-fetches on a halt and
	 *            the unhalt was the fetch trigger -- then the commit needs
	 *            CP_RB_WPTR_DELAY or an explicit re-fetch.
	 *   WEDGE    no final line. The CP read a pointer mid-stream and the
	 *            flush/barrier ordering is not enough on this part.
	 *
	 * B444 ANSWERED: NOFENCE, and the log named the cause in one number.
	 * Sub 1 read `me=0x18000000` -- bit 28 is CP_ME_CNTL_HALT, so the ME was
	 * halted and stayed halted, because with no halt there was nothing left
	 * in the path that ever wrote 0 to CP_ME_CNTL. The halt/unhalt dance had
	 * been doing double duty: the unhalt was the only thing that ENABLED the
	 * ME. Then op2_c3_ring_wrap halted and unhalted, which enabled it, and
	 * the sixteen submissions after that ran 16/16 at 4/4 with exact
	 * fragments and correct pixels at **642 us each**.
	 *
	 * So the halt is not needed for ordering and is not the fetch trigger --
	 * sixteen consecutive submissions proved that. The UNHALT is the enable.
	 * b445 keeps the enable and drops everything else: one write of 0 to
	 * CP_ME_CNTL before the commit, no halt, no delays.
	 *
	 * Note the cost is not purely additive: 997 - 496 = 501, but no-halt
	 * measured 642. The 141 us difference is fetch latency -- without the
	 * halt the CP notices the WPTR write on its own schedule. The delays
	 * were buying a deterministic kick as well as settle time.
	 *
	 * PREDICTION (b445)
	 *
	 *   avg 642 us from the FIRST submission, not just after a wrap
	 *   every verdict passes, including the animation that stalled in b444
	 *   ~1.5 ms per frame, ~650 fps
	 */
	op2_wr(gpu, AXXX_CP_ME_CNTL, 0);
	op2_barrier();
	op2_ring_publish(gpu, w, "sysmem-a");
	op2_barrier();
#else
	op2_wr(gpu, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_ring_publish(gpu, w, "sysmem-b");
	IODelay(100);
	op2_barrier();
	op2_wr(gpu, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();
#endif

	/*
	 * Wait on the last fence and nothing else. Breaking out early on an
	 * earlier one would read the target before the draw had run, which is
	 * the one way to turn a slow pipe into a false "nothing rendered".
	 *
	 * b336: the last fence is now fenceDw0 + 3, behind the barrier. The
	 * count is four and the intermediate fences are the diagnostic, so the
	 * wait target and the count have to move together -- waiting on +2
	 * would return while the barrier was still outstanding and report a
	 * wedged pipe as a clean one.
	 */
	/*
	 * b346 -- while the fence is outstanding, sample RBBM_STATUS from the
	 * CPU.
	 *
	 * Every conclusion since b331 has rested on a CP-level fact: the ring
	 * was fetched, the fences landed, the ME is idle. None of them says
	 * the *pipe* ran. The banned instrument for that was a
	 * CP_EVENT_WRITE timestamp, which wedges the CP when a draw is in
	 * flight (b329-b336). This one adds no packet at all: it reads a
	 * register the driver already reads on every boot, from the CPU, in a
	 * tight loop. It cannot change the stream, so it cannot cause the
	 * failure it measures.
	 *
	 * RBBM_STATUS bits (a3xx.xml:571): 15 VBIF_BUSY, 16 TSE_BUSY,
	 * 17 RAS_BUSY, 18 RB_BUSY; 0 HI_BUSY, 1 CP_ME_BUSY, 2 CP_PFP_BUSY,
	 * 14 CP_NRT_BUSY. The OR over all samples is what matters -- one
	 * assertion anywhere in the window proves the block was active.
	 *
	 * Read it as:
	 *
	 *   pipe OR != 0   the front end and rasteriser ran. The draw reaches
	 *                  the pipe, and the fault is downstream: the RB's
	 *                  write configuration, not the vertex path.
	 *   pipe OR == 0,
	 *   CP OR != 0     the CP executed the stream and the pipe never
	 *                  asserted once in 400 samples/ms. The draw is
	 *                  discarded before rasterisation, and the question is
	 *                  PC/VFD/VSC, not the RB.
	 *   both 0         the instrument is blind -- the pipe ran faster than
	 *                  it can see. Raise the point count before concluding
	 *                  anything.
	 */
#if A306_D4_WITNESS
	{
		uint32_t iter = 0, pipeOr = 0, cpOr = 0, allOr = 0;
		uint32_t firstPipe = ~0U, lastChange = 0U, prev = 0U;

		/*
		 * b369 -- ONE read per millisecond, not 400 back to back.
		 *
		 * b366's page draw took this witness over 400 samples and
		 * retired 4/4. b367's and b368's took it over 120,000 and the
		 * submission hung. The loop runs long because the fence did not
		 * land, so the correlation is not proof of cause -- but 120,000
		 * AHB reads in 300 ms is one every 2.5 us, and this file
		 * already carries the lesson from CACHE_FLUSH_TS: an
		 * instrument that stands in the pipe's way creates the stall it
		 * measures. One read per millisecond cannot.
		 *
		 * Coverage goes up at the same time: 300 samples spread over
		 * the whole 300 ms instead of 400 inside the first 400 us.
		 *
		 * firstPipe is the iteration at which any pipe bit first
		 * asserted; lastChange is the iteration at which the register
		 * last changed at all. Together they separate STUCK (everything
		 * set at iteration 0, nothing changes after) from CRAWLING
		 * (bits arriving in sequence, lastChange late), which the OR
		 * alone cannot do.
		 */
		for (uint32_t i = 0; i < 300U; i++) {
			uint32_t st = op2_rd(gpu, A3XX_RBBM_STATUS);

			pipeOr |= st & A306_RBBM_PIPE_BUSY;
			cpOr |= st & A306_RBBM_CP_BUSY;
			allOr |= st;
			if ((st & A306_RBBM_ALL_BUSY) != 0U &&
			    firstPipe == ~0U) {
				firstPipe = i;
			}
			if (st != prev) {
				lastChange = i;
				prev = st;
			}
			iter++;
			op2_flush_dcache((vm_offset_t)st32, 512);
			if (st32[fenceDw0 + 3U] == fenceVal0 + 3U) {
				break;
			}
			/*
			 * b443 -- GRADUATED, 50 us then 1 ms.
			 *
			 * b442 measured this delay at 1,135 us and the whole
			 * submission at 2,067 us: the poll alone was 55% of
			 * every draw, and it was pure latency. The loop checks
			 * the fence, then waits a millisecond before it can
			 * check again, so a fence that landed in ~100 us cost
			 * 1,000 us to notice. b441's witness lines read "2
			 * samples" -- the fence was there on the second look.
			 *
			 * b369 is the reason the delay was 1 ms and it is
			 * still respected: 120,000 back-to-back AHB reads in
			 * 300 ms (one every 2.5 us) hung a submission, because
			 * an instrument that stands in the pipe's way creates
			 * the stall it measures. 50 us is 20x gentler than
			 * that and still 20x denser than a millisecond.
			 *
			 * The backoff keeps the worst case where it was:
			 * 40 x 50 us + 260 x 1 ms = 262 ms, against 300 ms
			 * before. A wedged submission still times out in the
			 * same order of magnitude, so nothing that used to be
			 * diagnosed as a wedge changes its verdict -- it only
			 * takes 40 extra reads to get there.
			 */
			if (i < 40U) {
				IODelay(50);
			} else {
				/*
				 * Left at 1 ms on purpose: this branch is
				 * dead while A306_D4_WITNESS is 0, and its
				 * 300 samples are documented as spanning
				 * 300 ms. b452's finer step belongs to the
				 * live poll below, not to this instrument.
				 */
				IODelay(1000);
			}
		}
		/*
		 * b367 -- the whole register, not bits 15..18.
		 *
		 * The OR is over every sample, so one assertion anywhere in the
		 * window counts. The decode line names each block, because
		 * "which blocks ran" is the answer and a hex mask is not.
		 */
		IOLog("OP2 GPU8916 C3Y: b367 witness: dw%u %u samples, "
		    "firstPipe=%d lastChange=%u all_or=0x%08x "
		    "pipe15_18=0x%x front19_29=0x%x cp=0x%x gpu_busy31=%u\n",
		    fenceDw0, iter,
		    (firstPipe == ~0U) ? -1 : (int)firstPipe, lastChange,
		    allOr, (pipeOr >> 15) & 0xfU,
		    (allOr & A306_RBBM_FRONT_BUSY) >> 19,
		    cpOr, (allOr >> 31) & 1U);
		IOLog("OP2 GPU8916 C3Y: b367 witness dw%u blocks: "
		    "VBIF=%u TSE=%u RAS=%u RB=%u PCdc=%u PCvsd=%u "
		    "VFD=%u VPC=%u UCHE=%u SP=%u TPL1=%u MARB=%u "
		    "VSC=%u ARB=%u HLSQ=%u\n", fenceDw0,
		    (allOr >> 15) & 1U, (allOr >> 16) & 1U,
		    (allOr >> 17) & 1U, (allOr >> 18) & 1U,
		    (allOr >> 19) & 1U, (allOr >> 20) & 1U,
		    (allOr >> 21) & 1U, (allOr >> 22) & 1U,
		    (allOr >> 23) & 1U, (allOr >> 24) & 1U,
		    (allOr >> 25) & 1U, (allOr >> 26) & 1U,
		    (allOr >> 27) & 1U, (allOr >> 28) & 1U,
		    (allOr >> 29) & 1U);
		IOLog("OP2 GPU8916 C3Y: b346 pipe witness: %u samples, "
		    "pipe_busy_or=0x%05x cp_busy_or=0x%05x -> %s\n", iter,
		    pipeOr >> 15, cpOr,
		    (pipeOr != 0U) ? "the pipe executed" :
		    ((cpOr != 0U) ? "CP ran, pipe never asserted" :
		     "blind - no sample saw either"));
	}
#else
	/*
	 * b446 -- THE LEAN POLL.
	 *
	 * b445 measured a submission at 636 us: ~150 poll, ~355 the witness,
	 * ~130 everything else. The witness is three IOLog lines PER
	 * SUBMISSION and it is 56% of every draw -- and each line is text
	 * painted into the panel being measured, which is also where the
	 * 50-60 dword noise floor in every pixel count comes from.
	 *
	 * It answered a real question once (b346: does the pipe run at all?)
	 * and the answer has been superseded: RB_SAMPLE_COUNT now reports the
	 * exact fragment count per submission, which is a stronger statement
	 * than "some busy bit was set somewhere in the window". A witness that
	 * costs more than the thing it watches should go.
	 *
	 * What remains is the poll itself. b446 ran it 50 us for the first 40
	 * looks then 1 ms, 300 looks maximum; b452 makes the second stage
	 * 100 us and 2,500 looks, which is the same ~300 ms ceiling at nine
	 * times the resolution. The RBBM_STATUS read and the three accumulators
	 * go with the witness.
	 *
	 * b452 -- WHY THE RESOLUTION MATTERS. Every timing this file reports
	 * for a draw that takes longer than 2 ms is quantized by the poll's
	 * step, because the clock is read after the poll returns. At 1 ms that
	 * is +0..1,000 us on a 11,750 us fill (8.5%) and on a 21,971 us fill
	 * (4.5%), and it is enough to invent a fixed cost per fill: a straight
	 * line through b447's and b448's two points has an intercept of
	 * ~1,528 us, which is five times the 281 us submission the driver
	 * actually costs. A poll that cannot resolve 1 ms cannot be used to
	 * argue about a 1.5 ms intercept.
	 */
	{
		uint32_t i;

		for (i = 0; i < 2500U; i++) {
			op2_flush_dcache((vm_offset_t)st32, 512);
			if (st32[fenceDw0 + 3U] == fenceVal0 + 3U) {
				break;
			}
			if (i < 40U) {
				IODelay(50);
			} else {
				IODelay(100);
			}
		}
	}
#endif /* A306_D4_WITNESS */
	op2_flush_dcache((vm_offset_t)st32, 512);

	for (uint32_t i = 0; i < 4; i++) {
		if (st32[fenceDw0 + i] == fenceVal0 + i) {
			landed++;
		}
	}
	return landed;
}

/*
 * b349 -- publish one stream and time each of its four fences.
 *
 * The question this answers is the one b346 could not: does the 3D pipe
 * execute at all? b346 asked the RBBM_STATUS busy bits and got zero across
 * 120,000 samples, which is either "the pipe never runs" or "those four bits
 * are inert on a306", and b347/b348 failed to calibrate them because a stream
 * of pure memory writes wedges the ME.
 *
 * This instrument adds nothing to the stream. It reads the four fences that
 * are already there, from the CPU, and records *when* each one landed:
 *
 *   t(F0)  the ME executed the primer
 *   t(F1)  the state group retired
 *   t(F2)  the CP accepted CP_DRAW_INDX
 *   t(F3)  CP_WAIT_FOR_IDLE behind the draw returned -- the pipe went idle
 *
 * b357 corrects the sentence that used to stand in the line above: it read
 * "CP_EVENT_CACHE_FLUSH waits for the pipe to drain, so this is the drain".
 * b349 falsified that and b356 measured it -- the flush is a cache barrier,
 * and fd3 emits `fd_wfi` *before* it (fd3_emit.h:94). Any timing whose only
 * barrier is the flush measures the CP and nothing else. The drain packet is
 * CP_WAIT_FOR_IDLE, and it is now in the stream between the draw and the flush.
 *
 * The pair that matters is t(F3) - t(F2). With CP_WAIT_FOR_IDLE in place it
 * contains the pipe's work, and it is the only quantity in this driver that can
 * grow with the number of vertices without the CP itself doing more work:
 * the draw packet is the same three dwords at 1 vertex and at 65,536.
 *
 *   t(F3)-t(F2) grows with the vertex count   the pipe is executing the
 *                                             vertices. The fault is
 *                                             downstream -- RB write
 *                                             configuration -- and b346's
 *                                             zero is a blind instrument.
 *   identical at 1 and 65,536                 the pipe does no work that
 *                                             scales with the count, so
 *                                             either it never sees the draw
 *                                             or it discards it in zero time.
 *                                             Either way the vertex path is
 *                                             where to look, and b346's zero
 *                                             is confirmed by a second,
 *                                             independent method.
 *
 * Both branches are real, and that is the point: b327, b329 and b336 each
 * failed because their success and failure modes printed the same thing.
 *
 * Timing is mach_absolute_time(), 19,200 ticks per millisecond (1 tick =
 * 52.1 ns, from OP2I2C's 19200-ticks-per-ms divisor on this SoC). t0 is
 * taken after the unhalt that starts the fetch, so what is measured is the
 * stream's execution and not the halt/write-pointer handshake.
 */
/*
 * b449 -- WAIT FOR THE CP TO STOP FETCHING BEFORE MOVING WPTR.
 *
 * b444 removed the halt, the three delays and op2_gpu_idle in one go. The
 * first two are provably unnecessary -- 16 and 19 consecutive submissions ran
 * without them. The third was not a delay: it was a POLL of
 * CP_ME_CNTL.BUSY, and it was the only thing guaranteeing the CP had finished
 * walking the ring before the pointer moved.
 *
 * The evidence that it mattered is statistical and ugly: five no-halt boots,
 * one wedge (b448a), always at sub 2, always with the CP stuck BUSY having
 * consumed 84 of 138 dwords. A fence landing proves the DRAW retired; it does
 * not prove the CP has stopped fetching, and writing WPTR inside that window
 * is the b316 mistake in a new costume.
 *
 * 50 us between looks, not op2_gpu_idle's 1 ms: when the CP is already idle --
 * which it is, because the previous submission's fence landed -- the first
 * read returns and this costs nothing. The 20 ms cap only bounds a genuine
 * hang, and a genuine hang is what the wedge verdicts are for.
 */
static void
op2_c3_wait_idle(volatile uint32_t *gpu)
{
	uint32_t i;

	for (i = 0U; i < 400U; i++) {
		if ((op2_rd(gpu, AXXX_CP_ME_CNTL) & CP_ME_CNTL_BUSY) == 0U) {
			return;
		}
		IODelay(50);
	}
}

/*
 * b529 -- WAIT FOR THE 3D PIPE, WHICH IS NOT THE THING op2_c3_wait_idle WAITS FOR.
 *
 * b528 finally printed b527's five snapshots, and they name the defect that
 * every boot since b524 has been circling:
 *
 *     b527 PIPE at 15375 st0 80004001 st1 00000001 st2 80004001 st3 c000c001
 *         st4 80000001   me 00000000 00000000 00000000
 *
 * (bit 0 is ALWAYS_ON, not a busy bit -- see RBBM_STATUS_ALWAYS_ON.) st0 says
 * CP_NRT and GPU are BOTH set when the wrap is entered: the pipe is still
 * working through the draw whose fence just landed. st2 is the important one:
 * it is read AFTER op2_c3_wait_idle returned, and it still reads
 * CP_NRT,GPU. wait_idle polls CP_ME_CNTL.BUSY, which is the ME's busy bit --
 * the microengine that walks the ring -- and the ME can be idle while the
 * fixed-function pipe it just fed is still running. So the wrap has always
 * committed into a pipe that had not drained, and the comment above
 * op2_c3_wait_idle has claimed the opposite since b449:
 *
 *     "with BUSY clear the CP has stopped walking the ring, so there is no
 *      window in which it could read a pointer mid-stream"
 *
 * True, and beside the point: the danger was never the CP reading the ring,
 * it was the PIPE being handed a new stream while the old one is in flight.
 *
 * A FENCE LANDING IS NOT A PIPE DRAIN. The fence is CP_MEM_WRITE, executed by
 * the CP when it reaches that packet -- it proves the CP got there, not that
 * the 3D work retired. That is why 25 of 27 control draws retire 4/4 and the
 * one after the wrap retires 0/4: the wrap is the only submission that
 * arrives without the pipe having gone quiet first.
 *
 * A single read is not enough to answer "is it idle" -- b528 saw st1 clear and
 * st2 busy with no submission between them, because the bits flap as the pipe
 * finishes. So this polls, and it requires the pipe to be clear on several
 * consecutive reads before it believes it.
 */
static int
op2_c3_wait_pipe_idle(volatile uint32_t *gpu, uint32_t *lastOut)
{
	const uint32_t busyMask = RBBM_STATUS_GPU_BUSY | RBBM_STATUS_CP_NRT_BUSY;
	uint32_t i, quiet = 0U, st = 0U;

	for (i = 0U; i < 2000U; i++) {
		st = op2_rd(gpu, A3XX_RBBM_STATUS);
		if ((st & busyMask) == 0U) {
			if (++quiet >= 3U) {
				*lastOut = st;
				return 1;
			}
		} else {
			quiet = 0U;
		}
		IODelay(50);
	}
	*lastOut = st;
	return 0;
}

/*
 * b450 -- THE WALKER.
 *
 * A wedge names its own position and nothing else. b448a's sub 2 started at
 * 236 and stopped with rptr 320, so the CP had consumed 84 dwords of a
 * 138-dword stream, and `me=0x20000000` says it was still BUSY -- it had
 * neither finished nor faulted. What 84 does not say is whether it is a
 * PACKET BOUNDARY, and the two answers are different bugs:
 *
 *   on a boundary    the CP decoded a header and stopped before acting on it.
 *                    The stream is well formed up to there and the packet at
 *                    offset 84 is the one it refused.
 *   inside a packet  it stopped in the middle of a payload. Nothing in the
 *                    decode explains that -- a payload is fetched, not
 *                    decoded -- so the suspicion moves to the ring read
 *                    itself: a stale line, a torn write, an address the CP
 *                    cannot reach.
 *
 * One subtraction of accumulated lengths separates those, which is why this
 * walks the stream instead of dumping hex. Both packet forms this driver
 * emits share a length rule, so one arithmetic covers the whole stream:
 * 1 header + ((dw >> 16) & 0x3fff) + 1 payload dwords. Type 0 carries a
 * register offset in bits 15:0, type 3 an opcode in bits 15:8. Any other type
 * is reported as unknown rather than skipped, because a stream with an
 * unknown type in it is itself the finding.
 */
static void
op2_c3_ring_walk(uint32_t *ring, uint32_t at, uint32_t rptr, uint32_t wptr)
{
	uint32_t p = at, i = 0U, bad = 0U, hit = 0U, trunc = 0U;
	const uint32_t consumed = (rptr >= at) ? (rptr - at) : 0U;
	const uint32_t total = (wptr >= at) ? (wptr - at) : 0U;

	/*
	 * 80, not 24. The cap has to exceed (stream dwords / 2), because the
	 * shortest packet this driver emits is a header plus one payload -- so
	 * a 138-dword stream can hold at most 69 packets, and a cap of 24 stops
	 * the walk somewhere around offset 84, which is precisely the offset
	 * that matters. Getting that wrong would have produced a truncated
	 * walk on the one boot that paid for it.
	 */
	while (p < wptr && i < 80U) {
		const uint32_t dw = ring[p];
		const uint32_t type = dw >> 30;
		const uint32_t cnt = ((dw >> 16) & 0x3fffU) + 1U;
		const uint32_t len = 1U + cnt;
		const uint32_t off = p - at;

		if (off == consumed) {
			hit = 1U;
		}
		if (type == 0U) {
			IOLog("OP2 GPU8916 C3Y: b476 pk%u off %u t0 n %u "
			    "reg 0x%04x%s%s\n", i, off, cnt, dw & 0xffffU,
			    (off == consumed) ? " RPTR" : "",
			    (off < consumed && consumed < off + len) ?
			    " INSIDE" : "");
		} else if (type == 3U) {
			IOLog("OP2 GPU8916 C3Y: b476 pk%u off %u t3 n %u "
			    "op 0x%02x%s%s\n", i, off, cnt,
			    (dw >> 8) & 0xffU,
			    (off == consumed) ? " RPTR" : "",
			    (off < consumed && consumed < off + len) ?
			    " INSIDE" : "");
		} else {
			IOLog("OP2 GPU8916 C3Y: b476 pk%u off %u t%u n %u "
			    "raw 0x%08x%s%s\n", i, off, type, cnt, dw,
			    (off == consumed) ? " RPTR" : "",
			    (off < consumed && consumed < off + len) ?
			    " INSIDE" : "");
			bad++;
		}
		p += len;
		i++;
	}
	if (p == rptr) {
		hit = 1U;
	}
	if (p < wptr) {
		trunc = 1U;
	}

	/*
	 * TRUNCATED is its own verdict. Without it a capped walk would print
	 * INSIDE A PACKET for the same reason a real mid-payload stop does --
	 * the walker never reached RPTR -- and the boot would be read as
	 * evidence for a fetch fault it never tested. b440's WRAPPED claimed
	 * "rptr 0" while testing only `rptr < 2996`; this is the same mistake
	 * with a different number.
	 */
	if (trunc != 0U) {
		IOLog("OP2 GPU8916 C3Y: b476 walk: %u pkts, consumed %u of %u, "
		    "TRUNCATED at offset %u before rptr -- inconclusive\n", i,
		    consumed, total, p - at);
	} else {
		IOLog("OP2 GPU8916 C3Y: b476 walk: %u pkts, consumed %u of %u, "
		    "rptr %s, %u unknown type%s\n", i, consumed, total,
		    (hit != 0U) ? "ON A BOUNDARY" : "INSIDE A PACKET",
		    bad, (bad == 1U) ? "" : "s");
	}
}

/*
 * b450 -- CAN THE WEDGE BE UNDONE?
 *
 * This is the question worth more than the diagnosis. A wedge currently costs
 * a whole boot: b448a hung at sub 2 and every submission after it ran 298 ms
 * to a 0/4 fence, so the boot's other four experiments were lost with it. If
 * the ME can be restarted from the driver, a wedge becomes a hiccup and the
 * boot survives -- and the way it restarts also names the mechanism.
 *
 * Two stages, because the cheap one is also the informative one:
 *
 *   stage 1  write 0 to CP_ME_CNTL. That is exactly what enables the ME at
 *            the head of every submission (b445). If the wedge is the ME
 *            having lost its enable mid-stream, this is the whole fix.
 *   stage 2  halt, settle, write 0 -- b313's dance, which resets the ME's
 *            fetch state. If stage 1 does nothing and this works, the ME was
 *            enabled and stuck, which is a fetch or pipe deadlock.
 *
 * If neither moves a fence, the CP is wedged past what CP_ME_CNTL reaches and
 * the only recovery is a reset of the block. That is worth knowing before
 * spending another boot guessing.
 */
static uint32_t
op2_c3_cp_revive(volatile uint32_t *gpu, uint32_t *st32, uint32_t fenceDw,
    uint32_t fenceVal)
{
	uint32_t i, back = 0U;

	op2_wr(gpu, AXXX_CP_ME_CNTL, 0U);
	op2_barrier();
	for (i = 0U; i < 200U; i++) {
		op2_flush_dcache((vm_offset_t)st32, 512);
		if (st32[fenceDw + 3U] == fenceVal + 3U) {
			break;
		}
		IODelay(1000);
	}
	for (i = 0U; i < A306_D3_FENCES; i++) {
		if (st32[fenceDw + i] == fenceVal + i) {
			back++;
		}
	}
	IOLog("OP2 GPU8916 C3Y: b476 revive 1: CP_ME_CNTL=0 -> fences %u/4 "
	    "rptr %u me=0x%08x\n", back, op2_rd(gpu, AXXX_CP_RB_RPTR),
	    op2_rd(gpu, AXXX_CP_ME_CNTL));
	if (back == A306_D3_FENCES) {
		return back;
	}

	op2_wr(gpu, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_wr(gpu, AXXX_CP_ME_CNTL, 0U);
	op2_barrier();
	for (i = 0U; i < 200U; i++) {
		op2_flush_dcache((vm_offset_t)st32, 512);
		if (st32[fenceDw + 3U] == fenceVal + 3U) {
			break;
		}
		IODelay(1000);
	}
	back = 0U;
	for (i = 0U; i < A306_D3_FENCES; i++) {
		if (st32[fenceDw + i] == fenceVal + i) {
			back++;
		}
	}
	IOLog("OP2 GPU8916 C3Y: b476 revive 2: halt/unhalt -> fences %u/4 "
	    "rptr %u me=0x%08x\n", back, op2_rd(gpu, AXXX_CP_RB_RPTR),
	    op2_rd(gpu, AXXX_CP_ME_CNTL));
	return back;
}

/*
 * b439 -- one submission of one block, at one slot, in one colour.
 *
 * Factored out because the animation issues nineteen of these and every one
 * of them must be identical apart from three numbers. Written inline, a typo
 * in the fourth copy would look like a GPU fault.
 *
 * `sub` is the submission index and it does double duty: it picks the vertex
 * address (sub * 64, so no two submissions ever share a line -- b436 measured
 * the fetch to be cached per address) and the fence values, which therefore
 * cannot collide between submissions.
 *
 * `constOff` is a byte offset into the constant page: 0 is white, 128 is the
 * all-zero block (b438).
 */
/*
 * b441 -- the rate accumulator.
 *
 * Every submission is timed from before the halt to after the fence poll, so
 * what it measures is the driver's own per-submission cost as it is actually
 * issued: two IODelay(100) handshakes, the append, the stream build, the
 * dcache flush and the fence wait. That is the number that decides the frame
 * rate, because the GPU's share of it is about 100 us -- 2,640 fragments
 * against a <26 M/s scanned budget -- and a frame is two submissions.
 *
 * Timing is mach_absolute_time(), 19,200 ticks per millisecond on this SoC
 * (the OP2I2C divisor), so ticks / 19.2 = microseconds.
 */
struct op2_c3_rate {
	uint64_t sum;
	uint32_t n;
	uint32_t min;
	uint32_t max;
};

static void
op2_c3_rate_init(struct op2_c3_rate *r)
{
	r->sum = 0U;
	r->n = 0U;
	r->min = ~0U;
	r->max = 0U;
}

static void
op2_c3_rate_add(struct op2_c3_rate *r, uint32_t ticks)
{
	r->sum += ticks;
	r->n++;
	if (ticks < r->min) {
		r->min = ticks;
	}
	if (ticks > r->max) {
		r->max = ticks;
	}
}

/* ticks -> microseconds, 19,200 ticks per ms */
static uint32_t
op2_c3_ticks_to_us(uint64_t ticks)
{
	return (uint32_t)((ticks * 1000ULL) / 19200ULL);
}

/*
 * b467 -- flush the quad, not the page.
 *
 * Every vertex writer used to clean all of PAGE_SIZE for a 48-byte quad.
 * That was merely wasteful while the arena was one page; at the sustained
 * compositor's base of 4,096 it would have been WRONG, because the flush
 * covers [0, 4096) and the quads are above it -- the GPU would fetch
 * whatever the cache held and the log would have said nothing.
 *
 * A quad is 48 bytes at a 64-byte-aligned offset, so one cache line holds
 * it, and op2_flush_dcache rounds out to line boundaries on its own.
 */
static void
op2_c3_vb_flush(uint32_t vbo)
{
	op2_flush_dcache((vm_offset_t)((uintptr_t)gOP2VbVirt + vbo),
	    A306_D4_FRAME_STRIDE);
}

static uint32_t
op2_c3_panel_block(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t statusPhys, uint32_t vbBase, uint32_t sub, uint32_t slot,
    uint32_t constOff, uint32_t fenceDw, uint32_t fenceVal,
    uint32_t *wEndOut, uint32_t *fragDelta)
{
	const uint32_t vbo = sub * A306_D4_FRAME_STRIDE;
	uint32_t start, rp = 0U, w, landed, prev;

	prev = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW);

	gOP2C3Verts = op2_c3_vb_frame(
	    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo), slot);
	gOP2C3VbPhys = vbBase + vbo;
	gOP2C3FsConstOff = constOff;
	op2_c3_vb_flush(vbo);

#if A306_D4_NOHALT
	/*
	 * b449 -- the idle poll comes back, because the fence does not prove
	 * the CP has stopped fetching. See op2_c3_wait_idle.
	 */
	op2_c3_wait_idle(gpu);
#else
	op2_wr(gpu, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	(void)op2_gpu_idle(gpu, 100);
#endif
	start = op2_gpu_ring_append(gpu, 8U * 96U, &rp);
	if (start == ~0U) {
		*wEndOut = ~0U;
		*fragDelta = 0U;
		return 0U;
	}

	gOP2C3Geom = &kGeomPanel;
	w = op2_c3_sysmem_stream(ring + start, statusPhys, 0U, gOP2C3Verts,
	    A306_PANEL_PHYS, fenceDw, fenceVal);
	landed = op2_c3_sysmem_run(gpu, st32, ring, start + w, fenceDw,
	    fenceVal);
	gOP2C3Geom = &kGeom64;

#if A306_D4_WALK
	if (landed != A306_D3_FENCES) {
		op2_c3_ring_walk(ring, start, op2_rd(gpu, AXXX_CP_RB_RPTR),
		    start + w);
		landed = op2_c3_cp_revive(gpu, st32, fenceDw, fenceVal);
	}
#endif

	*wEndOut = start + w;
	*fragDelta = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW) - prev;
	return landed;
}

/*
 * b440 -- pad the ring to its end and put WPTR back to zero.
 *
 * The order matters and is the whole experiment: PAD first, then write WPTR.
 * Writing WPTR = 0 while the dwords above it still hold b439's streams is
 * exactly the b316 failure -- the CP would compute (0 - 2996) mod 4096 =
 * 1,100 dwords of work, which happens to be the right count here, but the
 * dwords it would walk are stale draws. Padding replaces them with no-ops so
 * the same 1,100 dwords cost nothing whichever way the arithmetic lands.
 *
 * The halt/write/unhalt handshake is op2_c3_timed_run's, unchanged: the CP
 * reads RB_WPTR when it is running, so the write has to happen while it is
 * held. IODelay(100) on both sides of it is the same margin that function
 * has used since b380.
 *
 * The drain poll is a courtesy, not a requirement -- if RPTR has not wrapped
 * the append will say so in its own words. It exists so the log can print the
 * value RPTR actually settled on, which is the one number that distinguishes
 * "circular buffer" from "monotonic counter".
 */
/*
 * b457 -- the dword actually written at the head of the pad.
 *
 * The timing is the evidence for the experiment; this is the evidence for
 * the MECHANISM. A wrap that fell to 300 us because the pad stopped being
 * 646 executable zeros is a different result from one that fell because the
 * CP was idle sooner, and only the header distinguishes them. With the NOP
 * pad at wptr 3,450 this must read c2851000: type 3, opcode 0x10, count 645.
 * Under the clear pad it reads 00000000, which is the control's signature.
 */
static uint32_t gOP2C3WrapHdr;

/*
 * b460 -- where the 1,276 us goes.
 *
 * b459 put the wrap on a line: 1,276 us fixed + 0.318 us per pad dword, three
 * pads, residuals of 2 us. The pad is 14% of a typical wrap, so the fixed
 * 1,276 is the thing to remove -- and it cannot be removed until it has a
 * name. The wrap does five things, in this order, and each is timed
 * separately here:
 *
 *   parts[0]  the pad write and op2_flush_dcache of the whole 16 KiB ring
 *   parts[1]  op2_c3_wait_idle
 *   parts[2]  CP_ME_CNTL = 0 -- b527 removed the write, so this is 0 now
 *   parts[3]  CP_RB_WPTR = 0, the commit
 *   parts[4]  the RPTR drain poll
 *
 * The prime suspect was parts[2]: b456 removed the HALT but kept this write,
 * because with a halt the ME has to be re-enabled. With no halt there is
 * nothing to re-enable, so it may have been a ME restart costing a millisecond
 * and buying nothing -- the same shape as the halt b456 removed. b527 took it
 * out and read CP_ME_CNTL either side of where it was, which is what tells the
 * log whether that removal was a fix or a no-op.
 */
/*
 * b534 -- gOP2C3WrapParts / gOP2C3WrapBusy / gOP2C3WrapMe ARE GONE.
 *
 * All three were written only by the pad path inside op2_c3_ring_wrap, which
 * b534 deleted. Keeping arrays that nothing writes would leave the b476 log
 * below printing "flush 0 idle 0 me 0 wptr 0 poll 0" for ever -- an instrument
 * that reads as a measurement of zero rather than as a measurement that no
 * longer exists. Their five boots of readings are in docs 7.33-7.37.
 */

/*
 * b527 -- WHERE THE PIPE GOES BUSY, BECAUSE b526 LEFT TWO SUSPECTS AND THE
 * TRACE SEPARATES THEM FOR FREE.
 *
 * b526 proved the pad is well formed -- `zpad 1008`, `last 0xc0001000`, zero
 * remaining zeros -- and the wrap draw failed byte for byte as before. So the
 * pad's SHAPE is innocent and two things about the wrap are still unexamined:
 *
 *   the pad's EFFECT   ~504 TYPE-0 packets, each a write of 0 to CP register
 *                      0, executed one at a time immediately before a 3D
 *                      draw. A pad is only "safe" if executing it is safe,
 *                      and nothing has ever measured what the pipe does
 *                      while it runs.
 *
 *   CP_ME_CNTL = 0     b444's "the unhalt is the enable", kept by b456 after
 *                      the halt came out. The comment above calls it the
 *                      prime suspect, but nothing has ever read the register
 *                      across it -- and if HALT is already clear the write is
 *                      a no-op, in which case it cannot be the cause.
 *
 * A3XX_RBBM_STATUS answers the first question directly: it is the only
 * register in this driver that reports the 3D pipe (`CP_NRT_BUSY`) separately
 * from the CP (`CP_ME_BUSY`), and it is already decoded by
 * op2_rbbm_busy_names(). Five snapshots, at the five points the wrap already
 * times:
 *
 *   st[0]  on entry, before the pad     -- is the pipe idle to begin with?
 *   st[1]  after the pad + flush        -- did executing the pad hang it?
 *   st[2]  after wait_idle              -- the CP stopped; is the pipe still up?
 *   st[3]  after WPTR = 0               -- the commit
 *   st[4]  after the drain poll         -- where RPTR settled
 *
 * st[0] and st[1] are the discriminator: if the pipe is busy at st[1] the pad
 * is guilty and CP_ME_CNTL never enters the argument; if it is still idle
 * there and busy at st[4], the pad executed cleanly and the fault is the
 * restart or the first stream after it.
 *
 * The write itself comes out in the same boot, and that does not confound the
 * trace: me[0..2] read CP_ME_CNTL before the write, after it, and after the
 * commit. If HALT was already clear, the removal is provably the removal of an
 * inert write and this is b525's shape -- instrumentation only. If the
 * register changes, the removal is the experiment and me[] is its evidence.
 * One boot, either way, and the log says which it was.
 */
/* Defined with the room accounting below; b531 calls it from the wrap. */
static void op2_c3_ring_resync(volatile uint32_t *gpu);
/* b533: the unconditional RB_CNTL/RB_BASE path, defined next to it. */
static void op2_c3_ring_reprogram(volatile uint32_t *gpu, const char *why);

static uint32_t
op2_c3_ring_wrap(volatile uint32_t *gpu, uint32_t *ring, uint32_t *wptrIn,
    uint32_t *padOut, uint32_t *rptrOut)
{
	/*
	 * b534 -- `pad`, `i`, `rp`, `busy1` and `busy4` are gone with the pad.
	 * `ring` is kept in the signature because every caller passes it and
	 * one of them (b476) still reports what the wrap cost, but nothing in
	 * this function writes to the ring any more: a wrap is four register
	 * writes, not a stream.
	 */
	uint32_t wptr;

	(void)ring;
	wptr = op2_rd(gpu, AXXX_CP_RB_WPTR);
	if (wptr >= A306_RB_CP_DWORDS) {
		/*
		 * b528 -- THE DECLINE FINALLY SAYS SO.
		 *
		 * This branch has returned in silence since b440, and b527 is
		 * what that costs: a boot with zero wrap lines could not be
		 * read, because "the wrap was never reached" and "WPTR is past
		 * the end of the ring, so the wrap refuses for ever" produce
		 * exactly the same log -- nothing. A silent early-return is not
		 * a neutral instrument, it is a lie of omission.
		 *
		 * Gated to the first few so a wedged ring does not bury the
		 * log: the point is to catch the FIRST refusal, which is the
		 * one that marks the boot's turning point.
		 */
		static uint32_t declines;

		if (declines < 4U) {
			IOLog("OP2 GPU8916 F4b-2a: b528 WRAP DECLINED wptr %u "
			    ">= ring %u, rptr %u (refusal %u)\n",
			    wptr, A306_RB_CP_DWORDS,
			    op2_rd(gpu, AXXX_CP_RB_RPTR), declines + 1U);
			declines++;
		}
		*wptrIn = wptr;
		*padOut = 0U;
		*rptrOut = op2_rd(gpu, AXXX_CP_RB_RPTR);
		return 0U;
	}

	/*
	 * b534 -- ALWAYS REPROGRAM. THE GATE IS GONE, AND SO IS THE PAD.
	 *
	 * A wrap is not a pad followed by a pointer write. It is the boot
	 * sequence -- RB_CNTL, RB_BASE, WPTR = 0 -- applied mid-boot, and b533
	 * measured it: eight wraps, eight read pointers taken to 0 in 0 us, and
	 * in the window where that path was live, 315 of 315 control draws
	 * retired 4/4 with `ring full` at zero.
	 *
	 * The pad has been measured to death and every variant fails: `pad` ZERO
	 * dwords is ~504 TYPE-0 packets writing CP register 0 one at a time
	 * (b525/b526: the draw after the wrap retires 0/4), and the two
	 * single-packet encodings are worse -- A306_D4_NOP_PAD and
	 * A306_D4_TYPE2_PAD are both 0 in this file because b457 and b458 each
	 * wedged the CP at `rptr 80 of 138`, inside a packet, with
	 * me=0x20000000, while the zero pad at the same WPTRs stayed clean.
	 *
	 * b531 left the pad in place behind a counter of 8, as a fallback for a
	 * path nobody had run. b532 and b533 ran it, and the counter then became
	 * the ONLY way to reach the fault: when it exhausted, this function fell
	 * through to the pad and the ring wedged inside the same second --
	 * `ring full` 0 -> 128, `did not catch up` 0 -> 120, draws 43 of 88.
	 *
	 * So the pad is DELETED rather than kept unreachable. A fallback that
	 * still compiles is a fallback somebody eventually takes, and this one
	 * has now cost six boots. Its measurements are in docs 7.33-7.42, which
	 * is where they belong -- a comment is not a record and dead code is not
	 * a comment.
	 *
	 * b535 -- AND THE SAME GATE WAS STILL INSIDE op2_c3_ring_reprogram().
	 * b534 removed the counter from HERE and left an identical one in the
	 * function it calls, with a comment claiming it was safe. It was not:
	 * 280 wraps produced 8 reprogram verdicts, and after the eighth the ring
	 * sat at WPTR 16047 refusing every append. That gate now limits only the
	 * PRINTING; the writes happen every time. See the note there.
	 */
	{
		uint32_t rpBefore = op2_rd(gpu, AXXX_CP_RB_RPTR);

		/*
		 * b534 -- the label carries the build tag on purpose. A preflight
		 * cannot tell a stale image from a new one by the presence of a
		 * string the OLD kernel also had, so this line names the build
		 * that took the path: `b533 REPROGRAM 1 (the wrap, b535)`.
		 */
		op2_c3_ring_reprogram(gpu, "the wrap, b537");
		*wptrIn = 0U;
		*padOut = 0U;
		*rptrOut = op2_rd(gpu, AXXX_CP_RB_RPTR);
		IOLog("OP2 GPU8916 F4b-2a: b531 WRAP at %u (%u dwords of pad "
		    "NOT written): re-established the ring, rptr %u -> %u "
		    "wptr %u%s\n", wptr, A306_RB_CP_DWORDS - wptr, rpBefore,
		    *rptrOut, op2_rd(gpu, AXXX_CP_RB_WPTR),
		    (*rptrOut < 64U) ? " - the CP took it"
		    : " - the CP DID NOT take it, rptr did not move");
		return 1U;
	}
}

/*
 * b447 -- one rectangle, timed, for the fill rate.
 *
 * b446 got a submission down to 281 us, so the driver is no longer what
 * limits a frame. What limits it now is the rasteriser: a full-screen fill is
 * 480 x 854 = 409,920 fragments, and the recorded "<26 M/s scanned" would put
 * that at ~16 ms -- 62 fps for ONE full-screen draw. That figure has never
 * been measured, only extrapolated from 1,320-fragment blocks, and every real
 * UI (a background, a scrolling list, a full redraw) pays it.
 *
 * The fragment count is the sharp half of the prediction: the top-left fill
 * rule covers x0..x1-1 and y0..y1-1, so a quad from (0,0) to (480,854) must
 * produce exactly 409,920 fragments -- not 409,919, not 410,400. The time is
 * the other half, and it gives the rate.
 *
 * Timing brackets op2_c3_sysmem_run, so it includes the flush and the poll.
 * At 16 ms those are 281 us of noise: 1.7%.
 */
static uint32_t
op2_c3_panel_fill(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t statusPhys, uint32_t vbBase, uint32_t vbo,
    float x1, float y1, uint32_t scW, uint32_t scH, uint32_t constOff,
    uint32_t fenceDw, uint32_t fenceVal,
    uint32_t *fragOut, uint32_t *wEndOut, uint32_t *usOut)
{
	uint32_t start, rp = 0U, w, landed, prev;
	uint64_t t0, t1;

	prev = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW);

	gOP2C3Verts = op2_c3_vb_quad(
	    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo), 0U,
	    0.0f, 0.0f, x1, y1);
	gOP2C3VbPhys = vbBase + vbo;
	gOP2C3FsConstOff = constOff;
	op2_c3_vb_flush(vbo);

	/* b449 -- same idle poll as panel_block: the fence is not proof. */
	op2_c3_wait_idle(gpu);

	start = op2_gpu_ring_append(gpu, 8U * 96U, &rp);
	if (start == ~0U) {
		*fragOut = 0U;
		*wEndOut = ~0U;
		*usOut = 0U;
		return 0U;
	}

	gOP2C3Geom = &kGeomPanel;
	gOP2C3ScissorW = scW;
	gOP2C3ScissorH = scH;
	gOP2C3ScissorX = 0U;
	w = op2_c3_sysmem_stream(ring + start, statusPhys, 0U, gOP2C3Verts,
	    A306_PANEL_PHYS, fenceDw, fenceVal);
	gOP2C3ScissorW = 0U;
	gOP2C3ScissorH = 0U;

	t0 = mach_absolute_time();
	landed = op2_c3_sysmem_run(gpu, st32, ring, start + w, fenceDw,
	    fenceVal);
	t1 = mach_absolute_time();
	gOP2C3Geom = &kGeom64;

	*fragOut = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW) - prev;
	*wEndOut = start + w;
	*usOut = op2_c3_ticks_to_us(t1 - t0);
	return landed;
}

/*
 * b455 -- ROOM BEFORE EVERY APPEND, WHICH IS WHAT A DRIVER DOES.
 *
 * b453 and b454 both ran a block of back-to-back submissions and neither
 * wrapped the ring: b453 exhausted it at submission 15, b454 fitted with ~780
 * dwords to spare and never exercised the wrap at all. A compositor that
 * draws four frames of three blocks cannot fit in 4,096 dwords, so the wrap
 * stops being an optional experiment and becomes part of the submission path.
 *
 * The check is the append's own: `wptr + need <= A306_RB_CP_DWORDS`. When it
 * fails, pad to the end and put WPTR back to zero -- b440's mechanism, which
 * b449, b452 and b454 have each reproduced.
 *
 * `gOP2C3Wraps` counts them so the caller can say how many happened. A block
 * that claims to exercise the wrap and wrapped zero times has not.
 */
static uint32_t gOP2C3Wraps;
static uint32_t gOP2C3WrapAt;
static uint32_t gOP2C3WrapPad;
static uint32_t gOP2C3WrapRptr;
static uint32_t gOP2C3WrapUs;

/*
 * b530 -- RE-ESTABLISH THE RING INSTEAD OF REFUSING FOR THE REST OF THE BOOT.
 *
 * b526, b527, b528 and b529 all end the same way: the register reads 74244 on
 * a 16384-dword ring, every append answers "ring full", and nothing is drawn
 * again until something happens to rewind. In b529 the boot went on for
 * another 300 seconds and a later C3S sweep at t=156 s retired `fences 8/8`
 * -- so THE GPU WAS NEVER DEAD. The ring's bookkeeping was, and the driver had
 * no way back: op2_c3_ring_wrap declines for `wptr >= CP_DWORDS`, and the
 * append refuses, and both are correct in isolation while together they make
 * the fault permanent.
 *
 * A WPTR the CP can never walk is not a full ring. It means there is no
 * outstanding work of ours that the CP knows about, which is what makes the
 * first recovery step safe: publish RPTR back as WPTR, so the CP is told
 * "nothing new", and let the append that follows resume from RPTR. That is
 * exactly the state op2_gpu_ring_append already knows how to handle -- it
 * clamps `wptr = rp` when WPTR is behind RPTR.
 *
 * If the register will not hold a value we chose, then it is not ours, and
 * the second step re-establishes it the way ringStart() does at init: RB_CNTL,
 * RB_BASE, then WPTR. Both steps read back and say which one took, because
 * "I recovered it" and "I wrote to it" are different claims and only the
 * read-back distinguishes them.
 *
 * Gated to 8 attempts: after a successful resync WPTR is small and valid, so
 * this cannot fire again until something breaks it again. The gate is there
 * for the case where it does NOT take -- without it, a ring that cannot be
 * re-established would bury the log in the very lines that explain why.
 */
static void
op2_c3_ring_resync(volatile uint32_t *gpu)
{
	static uint32_t tries;
	uint32_t rp, back;

	if (tries >= 8U) {
		return;
	}
	tries++;

	rp = op2_rd(gpu, AXXX_CP_RB_RPTR);
	IOLog("OP2 GPU8916 C3Y: b530 RING RESYNC %u: wptr %u rptr %u "
	    "rbbm 0x%08x me 0x%08x\n", tries,
	    op2_rd(gpu, AXXX_CP_RB_WPTR), rp,
	    op2_rd(gpu, A3XX_RBBM_STATUS), op2_rd(gpu, AXXX_CP_ME_CNTL));

	op2_wr(gpu, AXXX_CP_RB_WPTR, rp);
	back = op2_rd(gpu, AXXX_CP_RB_WPTR);
	if (back == rp) {
		IOLog("OP2 GPU8916 C3Y: b530 RING RESYNC %u: wrote rptr %u, "
		    "read back %u - TOOK, the ring resumes at rptr\n",
		    tries, rp, back);
		return;
	}

	IOLog("OP2 GPU8916 C3Y: b530 RING RESYNC %u: wrote rptr %u, read "
	    "back %u - REFUSED, the register will not hold a value we chose; "
	    "re-establishing it the way ringStart does\n", tries, rp, back);

	op2_wr(gpu, AXXX_CP_RB_CNTL,
	    (A306_RB_BUFSZ & 0x3fU) | CP_RB_CNTL_NO_UPDATE);
	op2_wr(gpu, AXXX_CP_RB_BASE, gOP2C2.ringPhys);
	op2_wr(gpu, AXXX_CP_RB_WPTR, 0U);
	back = op2_rd(gpu, AXXX_CP_RB_WPTR);
	IOLog("OP2 GPU8916 C3Y: b530 RING RESYNC %u: RB_CNTL 0x%08x RB_BASE "
	    "0x%08x, wptr reads %u %s\n", tries,
	    op2_rd(gpu, AXXX_CP_RB_CNTL), op2_rd(gpu, AXXX_CP_RB_BASE), back,
	    (back == 0U) ? "- TOOK, the ring is programmed again"
	    : "- STILL WRONG, the CP block is not answering");
}

/*
 * b533 -- THE THREE WRITES ringStart() USES, WITH NO PRECONDITION.
 *
 * b531 and b532 both called op2_c3_ring_resync() from the wrap. b532 showed why
 * that can never work there: step 1 writes RPTR into WPTR, and at a wrap WPTR
 * already EQUALS RPTR, so the write changes nothing, the read-back confirms it,
 * the function prints "TOOK, the ring resumes at rptr", and it returns before
 * the RB_CNTL/RB_BASE writes below. Eight wraps in b532 produced eight "TOOK"
 * lines and ZERO RB_BASE writes.
 *
 * That left exactly one untested mechanism. The other was closed by b462:
 * CP_RB_RPTR_WR behind CP_RB_CNTL.RPTR_WR_EN is honoured as a register write
 * and IGNORED as a pointer write -- RPTR went 136 -> 144, it advanced instead
 * of resetting -- which is why op2_gpu_rewind has never rewound anything.
 *
 * So this function does the three writes ringStart() does to build a working
 * ring from nothing, unconditionally, and then polls RPTR until it settles. It
 * reports BOTH the value RPTR had before and the value it ends on, because
 * "the writes were accepted" and "the read pointer moved" are different claims
 * and only the second one answers the question.
 *
 * THE FAILURE MODE IS KNOWN AND IS NOT SILENT. If RB_BASE does not reset the
 * read pointer, this leaves WPTR = 0 with RPTR still high -- the b316 hazard
 * written down in b463: a gap of (0 - RPTR) mod CP_DWORDS of stale dwords for
 * the CP to walk. b461 measured what that costs (RPTR past the end of the ring,
 * BUSY, no fence landed). The append's own guard catches it in the same boot
 * and says so -- `ring inconsistent: WPTR=0 < RPTR=n - appending at RPTR` -- so
 * a failed reprogram is legible rather than a wedge with no cause on the record.
 */
static void
op2_c3_ring_reprogram(volatile uint32_t *gpu, const char *why)
{
	static uint32_t tries, failLogs;
	uint32_t rpBefore, rpAfter, i;
	bool talk;

	/*
	 * b535 -- THE GATE BELONGS ON THE LOG, NOT ON THE WRITES.
	 *
	 * b534 deleted b531's counter of 8 from the call site and left this one,
	 * with a comment claiming it was safe because "it is not on the path of a
	 * ring that can [be re-established]". That claim was wrong, and the boot
	 * says so in one line: **280 wraps, 8 reprogram verdicts**. After the
	 * eighth, this function returned without writing anything, ring_wrap
	 * still returned 1 and still logged "re-established the ring", and the
	 * ring sat at WPTR 16047 refusing every append -- `ring full` 544 while
	 * all 360 draws that DID run retired 4/4.
	 *
	 * The gate was never protecting the log from a ring that cannot be
	 * re-established. It was preventing the ring from being re-established.
	 * A rate limit that disables the action is not a rate limit.
	 *
	 * So: the writes happen EVERY time, unconditionally, and the counters
	 * below only decide how many times this is PRINTED. The first eight are
	 * logged in full; after that the path is silent unless it FAILS, in which
	 * case the failure is logged (also capped) -- because "it worked quietly"
	 * and "it stopped working quietly" must not look the same.
	 */
	tries++;
	talk = (tries <= 8U);

	rpBefore = op2_rd(gpu, AXXX_CP_RB_RPTR);
	if (talk) {
		IOLog("OP2 GPU8916 C3Y: b533 REPROGRAM %u (%s): wptr %u rptr %u "
		    "rbbm 0x%08x me 0x%08x\n", tries, why,
		    op2_rd(gpu, AXXX_CP_RB_WPTR), rpBefore,
		    op2_rd(gpu, A3XX_RBBM_STATUS),
		    op2_rd(gpu, AXXX_CP_ME_CNTL));
	}

	op2_wr(gpu, AXXX_CP_RB_CNTL,
	    (A306_RB_BUFSZ & 0x3fU) | CP_RB_CNTL_NO_UPDATE);
	op2_wr(gpu, AXXX_CP_RB_BASE, gOP2C2.ringPhys);
	op2_wr(gpu, AXXX_CP_RB_WPTR, 0U);
	op2_barrier();

	rpAfter = op2_rd(gpu, AXXX_CP_RB_RPTR);
	for (i = 0; i < 20U && rpAfter >= 64U; i++) {
		IODelay(1000);
		op2_barrier();
		rpAfter = op2_rd(gpu, AXXX_CP_RB_RPTR);
	}

	/*
	 * A failure is always worth a line, even past the eighth -- but capped,
	 * so a ring that truly cannot be re-established cannot bury the boot in
	 * the very lines that explain why.
	 */
	if (rpAfter >= 64U && failLogs < 8U) {
		failLogs++;
		talk = true;
	}

	if (talk) {
		IOLog("OP2 GPU8916 C3Y: b533 REPROGRAM %u: RB_CNTL 0x%08x "
		    "RB_BASE 0x%08x wptr %u, rptr %u -> %u after %u us - %s\n",
		    tries, op2_rd(gpu, AXXX_CP_RB_CNTL),
		    op2_rd(gpu, AXXX_CP_RB_BASE), op2_rd(gpu, AXXX_CP_RB_WPTR),
		    rpBefore, rpAfter, i * 1000U,
		    (rpAfter < 64U)
		    ? "RB_BASE DOES reset the read pointer"
		    : "RB_BASE does NOT reset the read pointer");
	}
}

static uint32_t
op2_c3_ensure_room(volatile uint32_t *gpu, uint32_t *ring, uint32_t need,
    uint32_t *padOut)
{
	const uint32_t wptr = op2_rd(gpu, AXXX_CP_RB_WPTR);
	uint32_t wt = 0U, pd = 0U, rp = 0U;
	uint64_t t0;

	*padOut = 0U;
	/*
	 * b530 -- AN IMPLAUSIBLE POINTER FIRST, BECAUSE THE ROOM TEST CANNOT SEE IT.
	 *
	 * `wptr + need <= CP_DWORDS` is an unsigned addition on a value that is
	 * supposed to be below CP_DWORDS. With wptr = 0xFFFFFFFF it wraps to
	 * 779 and the test PASSES, so the caller appends "with room" into a
	 * ring whose pointer is nonsense. With wptr = 74244 it fails, and the
	 * wrap below declines, and from then on every append says "ring full"
	 * for the rest of the boot. Neither outcome is a ring with no room;
	 * both are a pointer that has left the ring, and neither can be fixed
	 * by padding.
	 *
	 * So the check comes first and the answer is to re-establish the ring.
	 * See op2_c3_ring_resync() for why that is safe at exactly this point
	 * and for what it does when the register will not take the write.
	 */
	if (wptr >= A306_RB_CP_DWORDS) {
		op2_c3_ring_resync(gpu);
		return 0U;
	}
	if (wptr + need <= A306_RB_CP_DWORDS) {
		return 0U;
	}

	/*
	 * b456 -- TIME IT AND SAY NOTHING.
	 *
	 * b455 logged the wrap from inside the frame it happened in, so the
	 * 2,570 us it measured contained its own IOLog -- and every IOLog
	 * paints glyphs into the panel being measured. b446 showed a witness
	 * that logged per submission was 56% of that submission's cost; the
	 * same trap, one layer out.
	 *
	 * So the numbers are recorded here and printed once, after the loop,
	 * outside any timing. What is left in the measurement is the
	 * mechanism.
	 */
	t0 = mach_absolute_time();
	(void)op2_c3_ring_wrap(gpu, ring, &wt, &pd, &rp);
	gOP2C3WrapUs = op2_c3_ticks_to_us(mach_absolute_time() - t0);
	gOP2C3Wraps++;
	gOP2C3WrapAt = wt;
	gOP2C3WrapPad = pd;
	gOP2C3WrapRptr = rp;
	*padOut = pd;
	return 1U;
}

/*
 * b453 -- a rectangle ANYWHERE, which is what a dirty rectangle is.
 *
 * op2_c3_panel_fill can only draw from the origin and clip with a scissor.
 * That is exactly right for measuring clipping and useless for a compositor,
 * where the rectangle that changed is at an arbitrary (x0,y0). The geometry
 * is already 1:1 and the fill rule is top-left, so a quad from (x0,y0) to
 * (x1,y1) covers exactly x0..x1-1 by y0..y1-1 with no scissor in the stream
 * at all -- and the fragment count is (x1-x0)*(y1-y0), a product that can be
 * computed before the draw and checked after it.
 *
 * Deliberately a separate function rather than new parameters on panel_fill:
 * b452's fill block is a verified experiment, and a compositor test that
 * rewrote it would lose its control.
 */
static uint32_t
op2_c3_panel_rect(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t statusPhys, uint32_t vbBase, uint32_t vbo,
    float x0, float y0, float x1, float y1, uint32_t constOff,
    uint32_t fenceDw, uint32_t fenceVal,
    uint32_t *fragOut, uint32_t *usOut)
{
	uint32_t start, rp = 0U, w, landed, prev, pad = 0U;
	uint64_t t0, t1;

	prev = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW);

	gOP2C3Verts = op2_c3_vb_quad(
	    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo), 0U, x0, y0, x1, y1);
	gOP2C3VbPhys = vbBase + vbo;
	gOP2C3FsConstOff = constOff;
	op2_c3_vb_flush(vbo);

	op2_c3_wait_idle(gpu);
	(void)op2_c3_ensure_room(gpu, ring, 8U * 96U, &pad);

	start = op2_gpu_ring_append(gpu, 8U * 96U, &rp);
	if (start == ~0U) {
		/*
		 * b454 -- say so. b453's compositor returned 0 here and the
		 * caller recorded a frame that "ran" and drew nothing; the
		 * append's own "ring full" line was the only evidence, and it
		 * does not say which rectangle died.
		 */
		IOLog("OP2 GPU8916 C3Y: b476 rect: no room in the ring at "
		    "WPTR=%u -- this rectangle was never drawn\n",
		    op2_rd(gpu, AXXX_CP_RB_WPTR));
		*fragOut = 0U;
		*usOut = 0U;
		return 0U;
	}

	gOP2C3Geom = &kGeomPanel;
	w = op2_c3_sysmem_stream(ring + start, statusPhys, 0U, gOP2C3Verts,
	    A306_PANEL_PHYS, fenceDw, fenceVal);
	t0 = mach_absolute_time();
	landed = op2_c3_sysmem_run(gpu, st32, ring, start + w, fenceDw,
	    fenceVal);
	t1 = mach_absolute_time();
	gOP2C3Geom = &kGeom64;

	*fragOut = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW) - prev;
	*usOut = op2_c3_ticks_to_us(t1 - t0);
	return landed;
}

/*
 * b471 -- N RECTANGLES, ONE SUBMISSION.
 *
 * OP2GPU.cpp is the reference and it submits per COMMAND BUFFER, not per draw:
 * submitIndirectBuffer emits one CP_INDIRECT_BUFFER, one CP_WAIT_FOR_IDLE and
 * one fence for an arbitrary number of draws, and submitPacket does not halt
 * the ME or poll at all -- the wait happens once, in waitForFence.
 *
 * op2_c3_panel_rect submits per draw, so a six-rectangle frame is six ME
 * enables, six WPTR writes and six polls, each poll waiting for the GPU to
 * finish that rectangle before the next begins. b470 measured that round trip
 * at 144 us, which at six a frame is 864 us of a 1,737 us frame.
 *
 * This emits the same streams, back to back, into ONE ring window and runs
 * them with ONE WPTR write and ONE poll. b471 kept the drain in every stream,
 * so what it removed was the CPU round trip and nothing else -- and it
 * measured 234 us saved where the frame model promised 715. b472 takes the
 * drain out of every stream but the last, which is the reference's shape.
 *
 * The fences: each stream writes its own four dwords at fenceDw0..+3 with
 * values fenceVal0..+3, so stream i uses fenceVal0 = base + i*4. The CP
 * executes in order, so when the last stream's F3 lands the whole batch is
 * done, and the poll targets base + (n-1)*4 + 3.
 *
 * b472 -- THE FENCE BASE IS A MONOTONIC CURSOR, AND THAT IS A BUG FIX.
 *
 * b471 gave each frame a base of `FRAME_FENCE_V + 304 + frame*8`. A batch of
 * six rectangles consumes 4*6 = 24 of that space and the next frame starts 8
 * later, so consecutive frames OVERLAP: frame 0 with six rectangles polls for
 * +23, and frame 1 with four polls for 8+15 = +23 as well. The poll then finds
 * the PREVIOUS frame's value already in the dword and returns immediately.
 *
 * That is exactly what b471's `batch: 51 us a batch` is. 7,920 fragments at
 * the fill ladder's 52 us per 1,000 cannot take 51 us; the fence was stale.
 * The same defect is why `18 of 48 frames did not total 7920 fragments` -- the
 * counter was read before the GPU had written it.
 *
 * So the base is now a cursor that advances by 4*n + 8 per batch and never
 * revisits a value. `fragBad` going to zero is the test: it is an instrument
 * check with no dependence on the drain, so it reads as one number.
 *
 * The ring cost: the append RESERVES n*reserve dwords to keep the next append
 * from overrunning, but sysmem_run publishes WPTR = start + w, so the ring
 * advances by what was written (~138 dwords a draw) and no gap is ever
 * exposed. b471 reserved 768 a rectangle where a stream is 138, so
 * ensure_room wrapped at wptr ~11,500 instead of ~15,600 and the pad grew to
 * 4,792 dwords, 1,567 us a wrap. b472 reserves 256, which is still 1.8x the
 * measured stream; if a stream ever grows past it the overflow check below
 * refuses to submit rather than writing into the ring.
 */
struct op2_c3_rect {
	float x0, y0, x1, y1;
	uint32_t constOff;
};

/*
 * b472 -- where the last batch's fence base and poll target were. Read by the
 * summary line, not printed per batch: an IOLog paints glyphs into the panel
 * being measured (b446), and 48 of them inside a timing is the instrument
 * standing in the way of the thing it measures.
 */
static uint32_t gOP2C3FenceCursor;
static uint32_t gOP2C3FenceBase;
static uint32_t gOP2C3FenceTgt;
static uint32_t gOP2C3Batches;

static uint32_t
op2_c3_panel_rects(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t statusPhys, uint32_t vbBase, uint32_t vboFirst,
    uint32_t vboStep, const struct op2_c3_rect *r, uint32_t n,
    uint32_t fenceDw, uint32_t *fragOut, uint32_t *usOut)
{
	uint32_t start, rp = 0U, w = 0U, landed, prev, pad = 0U, i, fvBase;
	uint64_t t0, t1;
	const uint32_t reserve = 256U;

	*fragOut = 0U;
	*usOut = 0U;
	if (n == 0U) {
		return 0U;
	}

	/*
	 * The cursor starts ABOVE every other fence value in the boot.
	 *
	 * b471's bases started at +304 and the highest value any other block
	 * uses is the ladder's +900 + 3*16 + 10 = +958. A cursor that only
	 * grows would walk straight through that range -- 48 batches of six
	 * rectangles cover +2000..+3536 -- so it starts past it. The values
	 * are compared for equality and nothing else, so the only requirement
	 * is that no two batches and no two blocks ever write the same one.
	 */
	if (gOP2C3FenceCursor == 0U) {
		gOP2C3FenceCursor = A306_D4_FRAME_FENCE_V + 2000U;
	}
	fvBase = gOP2C3FenceCursor;
	gOP2C3FenceCursor += 4U * n + 8U;
	gOP2C3FenceBase = fvBase;
	gOP2C3FenceTgt = fvBase + (n - 1U) * 4U + 3U;
	gOP2C3Batches++;

	prev = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW);

	op2_c3_wait_idle(gpu);
	(void)op2_c3_ensure_room(gpu, ring, n * reserve + 256U, &pad);

	start = op2_gpu_ring_append(gpu, n * reserve, &rp);
	if (start == ~0U) {
		IOLog("OP2 GPU8916 C3Y: b476 batch: no room in the ring at "
		    "WPTR=%u -- %u rectangles were never drawn\n",
		    op2_rd(gpu, AXXX_CP_RB_WPTR), n);
		return 0U;
	}

	for (i = 0U; i < n; i++) {
		const uint32_t vbo = vboFirst + i * vboStep;

		gOP2C3Verts = op2_c3_vb_quad(
		    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo), 0U,
		    r[i].x0, r[i].y0, r[i].x1, r[i].y1);
		gOP2C3VbPhys = vbBase + vbo;
		gOP2C3FsConstOff = r[i].constOff;
		op2_c3_vb_flush(vbo);

		gOP2C3Geom = &kGeomPanel;
		/*
		 * b476 -- 1U, not (i + 1 == n). b472 asked for the drain on
		 * the last stream only and the batch drew NOTHING: 0 of 3,960
		 * block pixels, 36 of 48 frames short of 7,920 fragments, and
		 * every submission after it -- including the ladder's single
		 * draws, which go through the wrapper and never changed --
		 * timed out at 306 ms with 0 fragments. The drain is not
		 * optional overhead; it is what makes a stream's own state
		 * apply to its own draw, and what lets the pipe reach idle.
		 *
		 * The parameter stays so a later boot can retry it against a
		 * batch that uploads state ONCE instead of six times. That is
		 * the difference between this batch and the reference's: an IB
		 * in OP2GPU.cpp holds many draws that share one state group.
		 */
		w += op2_c3_sysmem_stream_d(ring + start + w, statusPhys, 0U,
		    gOP2C3Verts, A306_PANEL_PHYS, fenceDw,
		    fvBase + i * 4U, 1U, 0U);
	}
	gOP2C3Geom = &kGeom64;

	if (w > n * reserve) {
		/*
		 * Should be unreachable: a stream measures 138 dwords and the
		 * reservation is 256. If it ever fires, the batch wrote past
		 * its own window and the ring now holds someone else's
		 * bytes -- say so rather than submit it.
		 */
		IOLog("OP2 GPU8916 C3Y: b476 batch: %u dwords for %u "
		    "rectangles overflowed the %u-dword window -- not "
		    "submitted\n", w, n, n * reserve);
		return 0U;
	}

	t0 = mach_absolute_time();
	landed = op2_c3_sysmem_run(gpu, st32, ring, start + w, fenceDw,
	    fvBase + (n - 1U) * 4U);
	t1 = mach_absolute_time();

	*fragOut = op2_c3_status_rd(st32, A306_D4_SAMPLE_DW) - prev;
	*usOut = op2_c3_ticks_to_us(t1 - t0);
	return landed;
}

static uint32_t
op2_c3_timed_run(volatile uint32_t *gpu, uint32_t *st32, uint32_t *ring,
    uint32_t w, uint32_t fenceDw0, uint32_t fenceVal0, uint32_t *ticks)
{
	uint64_t t0, now, deadline;
	uint32_t landed = 0;

	for (uint32_t i = 0; i < 4U; i++) {
		ticks[i] = ~0U;
	}

	op2_flush_dcache((vm_offset_t)ring, A306_RB_BYTES);
	op2_barrier();

	op2_wr(gpu, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_ring_publish(gpu, w, "timed");
	IODelay(100);
	op2_barrier();
	op2_wr(gpu, AXXX_CP_ME_CNTL, 0);
	t0 = mach_absolute_time();

	/*
	 * 200 ms is a cap, not a wait. The loop exits on the sample that first
	 * sees F3, so the reported number is the fence's own latency plus one
	 * dcache invalidate -- not the poll period, and not the cap. A fence
	 * that never lands reads as ~0 and is logged as MISSING, which is a
	 * different line from "landed late".
	 */
	deadline = t0 + (19200ULL * 200ULL);

	for (;;) {
		op2_flush_dcache((vm_offset_t)st32, 512);
		now = mach_absolute_time();
		for (uint32_t i = 0; i < 4U; i++) {
			if (ticks[i] == ~0U &&
			    st32[fenceDw0 + i] == fenceVal0 + i) {
				ticks[i] = (uint32_t)(now - t0);
			}
		}
		if (ticks[3] != ~0U || now >= deadline) {
			break;
		}
	}

	op2_flush_dcache((vm_offset_t)st32, 512);
	for (uint32_t i = 0; i < 4U; i++) {
		if (st32[fenceDw0 + i] == fenceVal0 + i) {
			landed++;
		}
	}
	return landed;
}

/* Count what the GPU changed in one window, and find the first red dword. */
static void
op2_c3_sysmem_scan(const uint32_t *buf, uint32_t dwords, uint32_t *hits,
    uint32_t *redAt, uint32_t *firstOff, uint32_t *firstVal)
{
	*hits = 0;
	*redAt = ~0U;
	*firstOff = ~0U;
	*firstVal = 0U;

	for (uint32_t i = 0; i < dwords; i++) {
		if (buf[i] == A306_TGT_PATTERN) {
			continue;
		}
		if (*hits == 0U) {
			*firstOff = i;
			*firstVal = buf[i];
		}
		if (buf[i] == A306_TGT_RED && *redAt == ~0U) {
			*redAt = i;
		}
		(*hits)++;
	}
}

/*
 * The same scan against A306_FILL, for the status page.
 *
 * The page is filled with A306_FILL and the render targets with
 * A306_TGT_PATTERN, and b323's first page draw used the target's sentinel on
 * the page: every dword differed from 0xa5a5a5a5, so the scan reported
 * `changed 768 first 256=0xdeadbeef` -- the entire window as a hit, which is
 * the page being *untouched*. A sentinel that does not match what the region
 * was filled with turns "nothing happened" into "everything happened", and the
 * two look equally convincing in a log line.
 */
static void
op2_c3_page_scan(const uint32_t *buf, uint32_t dwords, uint32_t *hits,
    uint32_t *redAt, uint32_t *firstOff, uint32_t *firstVal)
{
	*hits = 0;
	*redAt = ~0U;
	*firstOff = ~0U;
	*firstVal = 0U;

	for (uint32_t i = 0; i < dwords; i++) {
		if (buf[i] == A306_FILL) {
			continue;
		}
		if (*hits == 0U) {
			*firstOff = i;
			*firstVal = buf[i];
		}
		if (buf[i] == A306_TGT_RED && *redAt == ~0U) {
			*redAt = i;
		}
		(*hits)++;
	}
}

/*
 * b379 -- ask the SMMU whether the GPU faulted, after the draws rather than
 * before them.
 *
 * Every write path this driver has tried comes out empty, and two completely
 * different engines are involved: the RB's MRT store (b377, honest control)
 * and RB_COPY_RESOLVE (b378). The CP's own CP_MEM_WRITE lands in the same
 * buffer through the same physical address, so the address, the buffer and
 * the CPU's view of it are all sound.
 *
 * A dropped SMMU transaction looks exactly like that from the CPU: the write
 * never arrives, the AHB error register does not move (the SMMU terminates
 * the transaction itself), and no GPU fault bit sets. C1 read CB0/CB1 FSR and
 * FAR once, before any draw, and both were 0 -- so a fault logged now would
 * be *this* driver's, and FAR would name the address the RB tried to touch,
 * which is the one thing the memory scan cannot tell us.
 *
 * The global SMMU registers are secure and reading them resets the SoC (see
 * the note at OP2_SMMU_CB0_PHYS), but the context banks are not, and they are
 * already mapped by C1.
 *
 *   FSR nonzero   the GPU faulted. FAR is the address. If FAR is near the
 *                 target the write path works and the address is wrong by a
 *                 known factor; if it is nowhere near, read the fault type.
 *   FSR zero      nothing the GPU did reached the SMMU as a fault, so the
 *                 RB is not issuing the write at all.
 */
static void
op2_smmu_cb_after_draws(void)
{
	volatile uint32_t *cb[2];

	cb[0] = (volatile uint32_t *)ml_io_map(OP2_SMMU_CB0_PHYS,
	    OP2_SMMU_CB_SIZE);
	cb[1] = (volatile uint32_t *)ml_io_map(OP2_SMMU_CB1_PHYS,
	    OP2_SMMU_CB_SIZE);
	if (cb[0] == NULL || cb[1] == NULL) {
		IOLog("OP2 GPU8916 C3Y: SMMU CB map failed after the draws "
		    "(cb0=%p cb1=%p)\n", cb[0], cb[1]);
		return;
	}

	for (uint32_t i = 0; i < 2; i++) {
		const uint32_t sctlr = op2_rd(cb[i], OP2_CB_SCTLR);
		const uint32_t fsr = op2_rd(cb[i], OP2_CB_FSR);
		const uint32_t far = op2_rd(cb[i], OP2_CB_FAR);

		IOLog("OP2 GPU8916 C3Y: CB%u after draws SCTLR=0x%08x M=%u "
		    "FSR=0x%08x FAR=0x%08x (C1 saw FSR=0x%08x FAR=0x%08x)\n",
		    i, sctlr, (sctlr & OP2_CB_SCTLR_M) ? 1 : 0, fsr, far,
		    gOP2TZ.cbFsr[i], gOP2TZ.cbFar[i]);
	}

	if (op2_rd(cb[0], OP2_CB_FSR) != 0U ||
	    op2_rd(cb[1], OP2_CB_FSR) != 0U) {
		IOLog("OP2 GPU8916 C3Y: THE SMMU FAULTED DURING THE DRAWS -- "
		    "FAR names the address the GPU tried to touch. A dropped "
		    "transaction is invisible to AHB_ERROR_STATUS, which is why "
		    "every scan in this project came back `changed 0`.\n");
	} else {
		IOLog("OP2 GPU8916 C3Y: the SMMU logged no fault across the "
		    "draws, so nothing the GPU issued was translated and "
		    "dropped -- the RB is not issuing the write.\n");
	}
}

/*
 * b427 -- WHERE, not just HOW MANY.
 *
 * Every panel reading from b424 to b426 was a count of dwords equal to the
 * fragment shader's colour. That was the right instrument while the question
 * was "did the fill happen at all" and it is useless for "where is the
 * vertex": a 256 px square in the middle of the panel and the same square in
 * its top-left corner produce the SAME count, 65,536 either way.
 *
 * So the scan returns a bounding box as well. Row and column are tracked
 * incrementally rather than by division -- 410,000 integer divides three
 * times over is tens of milliseconds of kernel time for nothing.
 *
 * The box is over dwords equal to `fill` only. It is not a diff against a
 * baseline: LK's image is the baseline and it contains 4,120 white dwords of
 * its own, which is why `count` alone could never be read as "the square".
 * `count` is therefore always reported as a DELTA from the before-scan, and
 * the box is reported with the before-box beside it so a scattered baseline
 * cannot be mistaken for a tight draw.
 */
struct op2_c3_panelstat {
	uint32_t count;
	uint32_t first;         /* dword offset of the first match, ~0 none  */
	uint32_t minRow, maxRow;
	uint32_t minCol, maxCol;
};

static void
op2_c3_panel_scan(volatile uint32_t *p, uint32_t dw, uint32_t fill,
    uint32_t w, op2_c3_panelstat *s)
{
	uint32_t i, row = 0U, col = 0U;

	s->count = 0U;
	s->first = ~0U;
	s->minRow = ~0U;
	s->maxRow = 0U;
	s->minCol = ~0U;
	s->maxCol = 0U;

	for (i = 0U; i < dw; i++) {
		if (p[i] == fill) {
			if (s->first == ~0U) {
				s->first = i;
			}
			if (row < s->minRow) {
				s->minRow = row;
			}
			if (row > s->maxRow) {
				s->maxRow = row;
			}
			if (col < s->minCol) {
				s->minCol = col;
			}
			if (col > s->maxCol) {
				s->maxCol = col;
			}
			s->count++;
		}
		if (++col == w) {
			col = 0U;
			row++;
		}
	}
}

/*
 * b429 -- how many dwords of one rectangle are the fill colour.
 *
 * The bounding box alone cannot tell a triangle from a square: both have the
 * same box. What separates them is that a triangle leaves half its box empty,
 * and "empty" is a COUNT over a specific rectangle, not a deduction from the
 * box. Two 64x64 probes do it -- one in a corner the triangle covers, one in
 * a corner it cannot -- so the pair is a measurement and its own control.
 *
 * Deliberately separate from op2_c3_panel_scan: that one walks 409,920 dwords
 * and is the expensive instrument, this one walks 4,096 and can be pointed at
 * two places in the same boot.
 */
static uint32_t
op2_c3_panel_count_rect(volatile uint32_t *p, uint32_t pitchDw,
    uint32_t row0, uint32_t row1, uint32_t col0, uint32_t col1,
    uint32_t dw, uint32_t fill)
{
	uint32_t r, c, n = 0U, i;

	/*
	 * b429's own bug, kept as a guard because it cost a boot: the pitch
	 * here is in DWORDS, and A306_PANEL_PITCH is in BYTES. Passing the
	 * byte pitch made row 683 land at dword 1,311,759 in a 409,920-dword
	 * mapping -- 3.2x past the end -- and the read faulted the kernel
	 * after the draw had already succeeded, so the boot measured a
	 * triangle and then panicked before it could say so.
	 *
	 * The bound is not a substitute for getting the units right; it is
	 * there so that the next time they are wrong, the boot prints a
	 * number instead of a backtrace.
	 */
	for (r = row0; r <= row1; r++) {
		for (c = col0; c <= col1; c++) {
			i = r * pitchDw + c;
			if (i < dw && p[i] == fill) {
				n++;
			}
		}
	}
	return n;
}

bool
OP2GPU8916::drawSysmem(void)
{
	gOP2C3Y.ran = true;
	gOP2C3Y.firstPixel = ~0U;
	gOP2C3Y.attempted = 0;

	if (gOP2C3D.landed != A306_D2_FENCES) {
		IOLog("OP2 GPU8916 C3Y: 2c landed %u/%u groups - not drawing\n",
		    gOP2C3D.landed, A306_D2_FENCES);
		return false;
	}

	if (fLadVirt == NULL) {
		fLadVirt = IOMallocContiguous(A306_D4_ALLOC, PAGE_SIZE,
		    &fLadPhys);
		if (fLadVirt == NULL) {
			IOLog("OP2 GPU8916 C3Y: ladder alloc failed (%u bytes)\n",
			    (unsigned)A306_D4_ALLOC);
			return false;
		}
	}
	/*
	 * b377 -- the wide scan uses the ladder buffer, not a new allocation.
	 *
	 * b374b/b375/b376 all measured `changed 0` and all three failed to reach
	 * the root-media wait -- b374b died at vfsinit with 4 MiB leaked, b375
	 * panicked on a bad free, b376 died at vfsinit with 1 MiB properly
	 * freed. The one thing they share is an IOMallocContiguous taken during
	 * the platform-expert stage. That is an instrument altering the system
	 * it measures, and the measurement is worth nothing if it costs the
	 * boot.
	 *
	 * It is also unnecessary. The ladder buffer is already A306_D4_ALLOC =
	 * 128 KiB, pattern-filled, and contiguous. Putting the target at +64 KiB
	 * covers both encodings this test claims: raw lands at +64 KiB and
	 * packed at +32 KiB, both inside 128 KiB. So the allocation, the fill
	 * and the free all go away, and the scan becomes a walk over memory
	 * that already existed.
	 */

	uint32_t *lad = (uint32_t *)fLadVirt;
	for (uint32_t i = 0; i < A306_D4_ALLOC / 4U; i++) {
		lad[i] = A306_TGT_PATTERN;
	}
	op2_flush_dcache((vm_offset_t)fLadVirt, A306_D4_ALLOC);

	uint32_t *ring = (uint32_t *)fRingVirt;
	uint32_t *st32 = (uint32_t *)fStatusVirt;
	uint32_t statusPhys = (uint32_t)fStatusPhys;
	uint32_t tgtBase = (uint32_t)fLadPhys;

	/*
	 * Four fences per step live at 48..59, the confirmation's at 60..63,
	 * the canary's at 72 and the page draw's at 73..76.
	 *
	 * The WHOLE page is filled now, not just the first 96 dwords, because
	 * the page draw at the end of this function renders into it: the pixel
	 * lands on dword 256 (byte 1024), and a dword that was never filled
	 * cannot be distinguished from one the GPU wrote.
	 */
	for (uint32_t i = 0; i < PAGE_SIZE / 4U; i++) {
		st32[i] = A306_FILL;
	}
	op2_flush_dcache((vm_offset_t)fStatusVirt, PAGE_SIZE);

	/*
	 * THE CANARY. Two dwords of primer and one fence, appended exactly the
	 * way every step below appends, and nothing else. It exists because
	 * b316/b317/b318 each spent a whole boot proving only that the *first*
	 * thing they submitted never ran, and a ladder whose step 0 fails
	 * cannot say whether that is the ring or the 3D state.
	 *
	 * A canary that lands makes every later 0-fence a statement about the
	 * stream's contents. A canary that fails stops the ladder here, and
	 * the one line says the mechanism is still wrong -- which is a
	 * different experiment, not another register.
	 *
	 * It uses fence dw 72, clear of the steps' 48..59 and the
	 * confirmation's 60..63, and its own value band so it cannot be
	 * mistaken for a step's.
	 */
	/*
	 * b347 -- the calibration. No draw, no state, no shader.
	 *
	 * b346 measured `pipe_busy_or == 0` across 120,000 CPU samples while
	 * the CP's own busy bits asserted, which is consistent with "the pipe
	 * never executes" and equally consistent with "VBIF_BUSY / TSE_BUSY /
	 * RAS_BUSY / RB_BUSY are inert on a306". Those are different
	 * conclusions with different next steps, and b346 cannot separate
	 * them. This can.
	 *
	 * The stream is nothing but CP_MEM_WRITE -- 2,048 dwords, back to
	 * back, 8 KiB of bus traffic with no front end involved. CP_MEM_WRITE
	 * takes a 32-bit byte address and N data dwords (header count = N+1),
	 * so two packets carry it.
	 *
	 *   VBIF_BUSY asserts   the bit works. Its silence during a draw then
	 *                       means the 3D path never touched memory, and
	 *                       "no primitive is produced" becomes the working
	 *                       conclusion -- with an instrument that has
	 *                       passed its own control.
	 *   VBIF_BUSY stays 0   the four pipe bits are inert here and b346's
	 *                       result is withdrawn, not confirmed. The
	 *                       question has to be asked another way.
	 *
	 * Fence dwords 80..83, a band nothing else uses.
	 *
	 * b349: NOT RUN. See A306_D4_RUN_CALIB -- this block wedges the CP, and
	 * it sits in front of the canary, so leaving it in would make the b349
	 * measurement start on a dead ME and report that as a dead pipe.
	 */
	if (A306_D4_RUN_CALIB) {
		const uint32_t fenceDw0 = 80U;
		const uint32_t fenceVal0 = A306_D4_BASE + 300U;
		const uint32_t calibDw = 1000U;
		const uint32_t chunk = 1024U;   /* one dword each: 3 ring dwords */
		uint32_t w, idle, start, rpBefore, rpAfter, landed;

		idle = op2_gpu_idle(fGPU, 100);
		start = op2_gpu_ring_append(fGPU, 3200U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: b348 calibration: no room in "
			    "the ring - not drawing\n");
			return false;
		}

		/*
		 * One dword per packet, 1,024 packets. The multi-dword form
		 * is NOT used: adreno_pm4.xml declares CP_MEM_WRITE as
		 * ADDR_LO, ADDR_HI, then data, while this board only ever
		 * wrote the 32-bit form ([addr][value], count 2) and the
		 * 64-bit form wrote 0 (stage C2). A long packet would have to
		 * pick one of those layouts and could desynchronise the
		 * stream -- which would make fences 0/4 mean "bad packet"
		 * instead of "the bit is inert", the exact ambiguity this
		 * boot exists to remove. Repeating the proven shape costs
		 * ring space and nothing else.
		 */
		w = 0;
		for (uint32_t i = 0; i < chunk; i++) {
			/*
			 * b348 -- into the ladder buffer, not the status
			 * page. b347 wrote dwords 1000..2023 of a page that
			 * is exactly 1024 dwords (PAGE_SIZE / 4), so 1,000
			 * of its 1,024 writes were past the end of the
			 * allocation: fences 0/4 and a wedged ME there
			 * measure an out-of-bounds address, not the CP's
			 * appetite for consecutive writes. The ladder buffer
			 * is 64 KiB and the ladder is compiled out, so
			 * dwords 1000..2023 of it are ours alone.
			 */
			w = op2_c3_fence(ring + start, w, tgtBase,
			    calibDw + i, 0xca1b0000U + i);
		}
		for (uint32_t i = 0; i < 4U; i++) {
			w = op2_c3_fence(ring + start, w, statusPhys,
			    fenceDw0 + i, fenceVal0 + i);
		}

		IOLog("OP2 GPU8916 C3Y: b348 calibration: %u dwords of "
		    "CP_MEM_WRITE, no draw, no state (idle=%u at=%u)\n", w,
		    idle, start);

		landed = op2_c3_sysmem_run(fGPU, st32, ring, start + w,
		    fenceDw0, fenceVal0);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		op2_flush_dcache((vm_offset_t)fLadVirt, A306_D4_ALLOC);
		{
			uint32_t wrote = 0, firstGap = ~0U;

			for (uint32_t i = 0; i < chunk; i++) {
				if (lad[calibDw + i] == 0xca1b0000U + i) {
					wrote++;
				} else if (firstGap == ~0U) {
					firstGap = i;
				}
			}
			IOLog("OP2 GPU8916 C3Y: b348 calibration: fences "
			    "%u/4 rptr %u->%u wrote %u/%u first gap %d\n",
			    landed, rpBefore, rpAfter, wrote, chunk,
			    (firstGap == ~0U) ? -1 : (int)firstGap);
		}
	}

	{
		const uint32_t canaryDw = A306_D4_CANARY_DW;
		const uint32_t canaryVal = A306_D4_BASE + 100U;
		uint32_t w, idle, start, rpBefore, rpAfter;

		idle = op2_gpu_idle(fGPU, 100);
		start = op2_gpu_ring_append(fGPU, 8U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: canary: no room in the ring - "
			    "not drawing\n");
			return false;
		}
		{
			const uint32_t zero = 0;

			w = op2_c3_type0(ring + start, 0U,
			    A3XX_CP_SCRATCH_REG0_DW, &zero, 1);
		}
		w = op2_c3_fence(ring + start, w, statusPhys, canaryDw,
		    canaryVal);

		/*
		 * Submitted by hand rather than through op2_c3_sysmem_run: that
		 * helper waits on fenceDw0 + 2, and the canary has exactly one
		 * fence, so borrowing it would spend 300 ms waiting for a word
		 * that was never going to be written.
		 */
		op2_flush_dcache((vm_offset_t)ring, A306_RB_BYTES);
		op2_barrier();
		op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
		IODelay(100);
		op2_barrier();
	op2_ring_publish(fGPU, start + w, "rect");
		IODelay(100);
		op2_barrier();
		op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
		IODelay(100);
		op2_barrier();

		for (uint32_t i = 0; i < 50 && st32[canaryDw] != canaryVal; i++) {
			op2_flush_dcache((vm_offset_t)st32, 512);
			IODelay(1000);
		}
		op2_flush_dcache((vm_offset_t)st32, 512);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);

		IOLog("OP2 GPU8916 C3Y: canary (primer + 1 fence at %u): "
		    "idle=%u rptr %u->%u wptr=%u fence=%s (0x%08x vs 0x%08x)\n",
		    start, idle, rpBefore, rpAfter,
		    op2_rd(fGPU, AXXX_CP_RB_WPTR),
		    (st32[canaryDw] == canaryVal) ? "LANDED" : "MISSING",
		    st32[canaryDw], canaryVal);

		if (st32[canaryDw] != canaryVal) {
			IOLog("OP2 GPU8916 C3Y: the ring still will not take a "
			    "submission, so the ladder would measure the ring "
			    "and not the 3D pipe. fault=0x%08x int0=0x%08x "
			    "me=0x%08x - not drawing\n",
			    op2_rd(fGPU, A3XX_CP_HW_FAULT),
			    op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS),
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));
			return false;
		}
	}

#if A306_D4_PANEL_TGT
	/*
	 * b424 -- THE PANEL PROBE. One submission, one draw, and the target is
	 * the memory the display pipe is scanning. See A306_D4_PANEL_TGT for
	 * the pre-registration; this is the code that measures it.
	 *
	 * Four readings of the panel, and the order is the argument:
	 *
	 *   before         count the dwords equal to the shader's colour, and
	 *                  take eight samples. The baseline is LK's image, so
	 *                  a count near zero is the control.
	 *   draw           the same stream that has drawn since b420, with
	 *                  gOP2C3Geom set to the panel and tgtPhys the
	 *                  scanout address.
	 *   after          the same count. This is the measurement.
	 *   after 400 ms   the same count again. If it falls back, something
	 *                  repaints the panel and a one-shot fill can never be
	 *                  visible; if it holds, the fill IS the screen and
	 *                  present() is not in this path yet.
	 *
	 * Reading the panel needs a CPU mapping of 0x83200000. There is one --
	 * fPixels, created by OP2Framebuffer for exactly this memory -- but it
	 * is a static member of a class in another file and may not exist yet
	 * when this runs. ml_io_map depends on neither: it maps the physical
	 * address the pipe's SRC0 holds, which is a fact from the bootloader
	 * and predates every driver in this kernel.
	 *
	 * The mapping is DEVICE memory, so those reads are uncached and slow
	 * (410,000 of them, three times, is most of this boot's extra time)
	 * and -- the part that matters -- a CPU read cannot be served from a
	 * stale line. That is why this boot needs no op2_flush_dcache around
	 * the panel, where every other target in this file does.
	 */
	{
		const uint32_t fenceDw0 = A306_D4_PANEL_FENCE_DW;
		const uint32_t fenceVal0 = A306_D4_BASE + 400U;
		const uint32_t sampleDw[8] = {
			0U, 1U, 480U, 1000U,
			A306_PANEL_DW / 4U, A306_PANEL_DW / 2U,
			A306_PANEL_DW - 480U, A306_PANEL_DW - 1U,
		};
		uint32_t before[8], after[8], later[8];
		op2_c3_panelstat beforeSt, afterSt, laterSt, after2St, after3St,
		    after4St;
		uint32_t landed, w, idle, start, rpBefore, rpAfter;
		uint32_t i;
		volatile uint32_t *panel;

		/*
		 * Short, on purpose. b420's banner was ~1,000 characters and
		 * IOLog cut it at ~250, so none of its predictions printed;
		 * b423's ran to the same wall. The argument is in the comment
		 * at A306_D4_PANEL_TGT. This line is the identifier and the
		 * three numbers a reader needs to interpret the readings.
		 */
		IOLog("OP2 GPU8916 C3Y: b476 ALL TWELVE -- %u verts, %u of "
		    "%u slots solid. Predicted 15840 dwords, box r360-643 "
		    "c27-452, probes 400/400.\n",
		    (unsigned)gOP2C3Verts,
		    A306_D4_BAR_DONE, A306_D4_BAR_SLOTS);
		IOLog("OP2 GPU8916 C3Y: b476 vb 0x%08x fetch 0x%08x decode "
		    "0x%08x ctl0 0x%08x total_in %u\n",
		    gOP2C3VbPhys,
		    A306_D4_VS_FETCH ? A306_D4_VFD_FETCH_ATTR :
			A306_D4_VFD_FETCH,
		    A306_D4_VS_FETCH ? A306_D4_VFD_DECODE_ATTR :
			A306_D4_VFD_DECODE,
		    A306_D4_VS_FETCH ? A306_D4_VFD_CTL0_FETCH :
			A306_D4_VFD_CTL0,
		    (unsigned)A306_VS_TOTAL_IN);

		/*
		 * b428 -- a fetch from address 0 would measure a fault this
		 * boot did not ask about. If the page is missing, say so and
		 * draw nothing: the log then contains the reason rather than
		 * a box in the corner that means "the VFD read nothing".
		 */
		if (A306_D4_VS_FETCH && gOP2C3VbPhys == 0U) {
			IOLog("OP2 GPU8916 C3Y: b476 NO VERDICT -- the vertex "
			    "page was never allocated, so there is no address "
			    "to fetch from and nothing was drawn.\n");
			return false;
		}

		/*
		 * The indirection's own control, printed before anything is
		 * drawn. The 64x64 geometry must still produce the four
		 * constants this file hardcoded until now:
		 *
		 *   fdim 0x00100040  info 0x00100008  binw 0x00000020
		 *   sc   0x003f003f
		 *
		 * If they do not, the five computed fields are not equivalent
		 * to the ones they replaced and nothing below is comparable to
		 * b423. The panel's four are printed beside them so the pitch
		 * and the scissor can be read off rather than trusted.
		 */
		IOLog("OP2 GPU8916 C3Y: b476 geom64 fdim=0x%08x info=0x%08x "
		    "binw=0x%08x sc=0x%08x\n",
		    (kGeom64.w | (kGeom64.h << 14)),
		    (8U | (((kGeom64.pitch >> 5) & 0x7fffU) << 17)),
		    ((kGeom64.w >> 5) & 0xffU) << 4,
		    (kGeom64.w - 1U) | ((kGeom64.h - 1U) << 16));
		IOLog("OP2 GPU8916 C3Y: b476 geompan fdim=0x%08x info=0x%08x "
		    "binw=0x%08x sc=0x%08x\n",
		    (kGeomPanel.w | (kGeomPanel.h << 14)),
		    (8U | (((kGeomPanel.pitch >> 5) & 0x7fffU) << 17)),
		    ((kGeomPanel.w >> 5) & 0xffU) << 4,
		    (kGeomPanel.w - 1U) | ((kGeomPanel.h - 1U) << 16));

		panel = (volatile uint32_t *)
		    ml_io_map(A306_PANEL_PHYS, A306_PANEL_BYTES);
		if (panel == NULL) {
			IOLog("OP2 GPU8916 C3Y: b476 the panel will not map "
			    "- not drawing\n");
			return false;
		}

		for (i = 0U; i < 8U; i++) {
			before[i] = panel[sampleDw[i]];
		}
		op2_c3_panel_scan(panel, A306_PANEL_DW, A306_PANEL_FILL,
		    A306_PANEL_W, &beforeSt);
		IOLog("OP2 GPU8916 C3Y: b476 before: %u dwords 0x%08x, box "
		    "r%u-%u c%u-%u; dw0=0x%08x\n",
		    beforeSt.count, A306_PANEL_FILL,
		    beforeSt.minRow, beforeSt.maxRow,
		    beforeSt.minCol, beforeSt.maxCol, before[0]);

		gOP2C3Geom = &kGeomPanel;
		/*
		 * No control dword this boot, and that is a change from every
		 * wide draw since b377. The control is a CP_MEM_WRITE ahead
		 * of the draw, so a fill that covers the panel overwrites it;
		 * and if the fill does NOT cover the panel, a surviving
		 * control dword is a second thing that changed and the count
		 * can no longer attribute anything. The submission's own four
		 * fences are the control: they prove the CP executed this
		 * stream, and the RB's store is then the only remaining
		 * author of a change in the panel.
		 */
		gOP2C3TargetProbeDw = ~0U;

		op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
		IODelay(100);
		op2_barrier();
		idle = op2_gpu_idle(fGPU, 100);
		start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: b476 no room in the ring - "
			    "not drawing\n");
			gOP2C3Geom = &kGeom64;
			return false;
		}

		IOLog("OP2 GPU8916 C3Y: b476 panel draw: idle=%u at=%u "
		    "tgt=0x%08x %ux%u pitch=%u\n", idle, start,
		    A306_PANEL_PHYS, (unsigned)A306_PANEL_W,
		    (unsigned)A306_PANEL_H, (unsigned)A306_PANEL_PITCH);

		/*
		 * b450 -- the three CP registers that decide whether a WPTR
		 * race is even possible. b449's header named WPTR_DELAY the
		 * next suspect and then never read it, which is the mistake
		 * this line exists to stop repeating: RB_WPTR_DELAY nonzero
		 * means the CP batches pointer updates and an immediate commit
		 * is a race by construction; zero means the race theory is
		 * dead and the wedge is elsewhere. RB_CNTL carries the ring
		 * size and the no-update bit, RB_BASE the address the CP is
		 * actually reading -- and b447's lesson was that the address
		 * is worth reading rather than assuming.
		 */
		IOLog("OP2 GPU8916 C3Y: b476 cp: rb_cntl 0x%08x wptr_delay "
		    "0x%08x rb_base 0x%08x rptr_wr 0x%08x\n",
		    op2_rd(fGPU, AXXX_CP_RB_CNTL),
		    op2_rd(fGPU, AXXX_CP_RB_WPTR_DELAY),
		    op2_rd(fGPU, AXXX_CP_RB_BASE),
		    op2_rd(fGPU, AXXX_CP_RB_RPTR_WR));

		w = op2_c3_sysmem_stream(ring + start, statusPhys, 0U,
		    gOP2C3Verts, A306_PANEL_PHYS, fenceDw0, fenceVal0);
		landed = op2_c3_sysmem_run(fGPU, st32, ring, start + w,
		    fenceDw0, fenceVal0);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		gOP2C3Geom = &kGeom64;

		/*
		 * b424's MEASUREMENT ERROR, CORRECTED HERE.
		 *
		 * op2_c3_sysmem_run gives the last fence 300 samples x 1 ms.
		 * On a 64x64 target that is generous -- the draw is ~26 ms --
		 * but the RB clips each point to the TARGET, so the same 512
		 * points at 4092 px cost 512 x 4096 = 2.1 M fragments on 64x64
		 * and 512 x 410K = 210 M on the panel. At the ~81 M/s b373
		 * measured that is 2.6 s, and b424 duly reported `fences 3/4`
		 * with `samples 0/16` -- the stream had not reached ZPASS_DONE
		 * yet when the helper gave up.
		 *
		 * The count was still right (the `after` scan already read
		 * 409,920 of 409,920), but the verdict line was silenced, and
		 * a boot that cannot state its own verdict is a boot that has
		 * to be argued about later. So the wait is extended here rather
		 * than in the shared helper: this is the only target in the
		 * file whose draw does not fit in 300 ms, and changing the
		 * helper would move the budget under eight other callers.
		 *
		 * 8 s against a predicted 2.6 s -- the margin is deliberate,
		 * because a timeout that fires just short is indistinguishable
		 * from a wedge and costs another boot to tell apart.
		 */
		if (landed != A306_D3_FENCES) {
			uint32_t extra = 0U;

			for (extra = 0U; extra < 8000U; extra++) {
				op2_flush_dcache((vm_offset_t)st32, 512);
				if (st32[fenceDw0 + 3U] == fenceVal0 + 3U) {
					break;
				}
				IODelay(1000);
			}
			landed = 0;
			for (i = 0U; i < A306_D3_FENCES; i++) {
				if (st32[fenceDw0 + i] == fenceVal0 + i) {
					landed++;
				}
			}
			IOLog("OP2 GPU8916 C3Y: b476 extended wait %u ms -> "
			    "fences %u/4\n", extra, landed);
		}

		IOLog("OP2 GPU8916 C3Y: b476 fences %u/4 rptr %u->%u w=%u "
		    "me=0x%08x fault=0x%08x\n", landed, rpBefore, rpAfter, w,
		    op2_rd(fGPU, AXXX_CP_ME_CNTL),
		    op2_rd(fGPU, A3XX_CP_HW_FAULT));

		/*
		 * The sample counter first, for the reason b380 wrote it
		 * first: it is the one instrument that says whether fragments
		 * reached the RB, and reading it before the slow panel scan
		 * means a slow scan cannot be mistaken for a silent
		 * ZPASS_DONE.
		 */
		{
			uint32_t written = 0U, sum = 0U, firstNzVal = 0U;
			uint32_t firstNz = ~0U;

			for (i = 0U; i < A306_D4_SAMPLE_N; i++) {
				const uint32_t v = op2_c3_status_rd(st32,
					    A306_D4_SAMPLE_DW + i);

				if (v == A306_FILL) {
					continue;
				}
				if (written == 0U) {
					firstNz = i;
					firstNzVal = v;
				}
				sum += v;
				written++;
			}
			IOLog("OP2 GPU8916 C3Y: b476 samples written %u/%u "
			    "first +%d=0x%08x sum=%u\n", written,
			    (unsigned)A306_D4_SAMPLE_N,
			    (firstNz == ~0U) ? -1 : (int)firstNz,
			    firstNzVal, sum);
		}

		for (i = 0U; i < 8U; i++) {
			after[i] = panel[sampleDw[i]];
		}
		op2_c3_panel_scan(panel, A306_PANEL_DW, A306_PANEL_FILL,
		    A306_PANEL_W, &afterSt);
		IOLog("OP2 GPU8916 C3Y: b476 after: %u dwords 0x%08x, box "
		    "r%u-%u c%u-%u, first dw %u; dw0=0x%08x\n",
		    afterSt.count, A306_PANEL_FILL,
		    afterSt.minRow, afterSt.maxRow,
		    afterSt.minCol, afterSt.maxCol, afterSt.first, after[0]);

		/*
		 * The repaint question, asked with the only instrument that
		 * can answer it: the same memory, 400 ms later. The framebuffer
		 * has a vsync timer and present() writes panel memory on a
		 * client swap, so a fill that survives 400 ms survived at
		 * least six vsync periods and no swap.
		 */
		IODelay(400000);
		for (i = 0U; i < 8U; i++) {
			later[i] = panel[sampleDw[i]];
		}
		op2_c3_panel_scan(panel, A306_PANEL_DW, A306_PANEL_FILL,
		    A306_PANEL_W, &laterSt);
		IOLog("OP2 GPU8916 C3Y: b476 later: %u dwords 0x%08x, box "
		    "r%u-%u c%u-%u; dw0=0x%08x\n",
		    laterSt.count, A306_PANEL_FILL,
		    laterSt.minRow, laterSt.maxRow,
		    laterSt.minCol, laterSt.maxCol, later[0]);

		/*
		 * b433 -- ALL TWELVE, OR ELEVEN AND A RING.
		 *
		 * The same two probe rectangles b431 used, with the same coordinates:
		 *
		 *   slot 0   rows 610-629 cols 32-51    400 of 400  (solid in both)
		 *   slot 11  rows 610-629 cols 430-449  400 of 400  (ring in b431)
		 *
		 * b431 measured 400/0 here. This boot changes one constant --
		 * A306_D4_BAR_DONE 11 -> 12 -- so slot 11 is a solid quad and the
		 * same probe must read 400. Nothing else about the layout moved,
		 * which is what makes the pair a discriminator rather than a
		 * repeat: 400/0 is b431's bar, 400/400 is this one, and the
		 * difference between them is one block of 1,320 px minus the 280 px
		 * ring it replaced.
		 *
		 * The count is the DELTA and it is exact:
		 *
		 *   12 solid x 1,320            15,840
		 *   + splash 4,120              19,960
		 *   samples at 2.0000           31,680
		 *
		 * b431's 14,800 + 1,040 = 15,840, so the two boots differ by
		 * exactly one ring-to-block conversion.
		 */
		{
			const uint32_t drew = afterSt.count - beforeSt.count;
			/*
			 * A306_PANEL_W is the pitch in DWORDS; A306_PANEL_PITCH is
			 * the same number in BYTES. b429 passed the byte pitch to
			 * this helper and faulted 3.2x past the mapping.
			 */
			const uint32_t first = op2_c3_panel_count_rect(panel,
			    A306_PANEL_W, 610U, 629U, 32U, 51U,
			    A306_PANEL_DW, A306_PANEL_FILL);
			const uint32_t last = op2_c3_panel_count_rect(panel,
			    A306_PANEL_W, 610U, 629U, 430U, 449U,
			    A306_PANEL_DW, A306_PANEL_FILL);

			IOLog("OP2 GPU8916 C3Y: b476 probes: slot0 %u of 400, "
			    "slot11 %u of 400\n", first, last);

			if (landed != A306_D3_FENCES) {
				IOLog("OP2 GPU8916 C3Y: b476 NO VERDICT -- "
				    "%u of 4 fences landed, so the stream "
				    "stopped and the bar is not a result.\n",
				    landed);
			} else if (drew < 1000U) {
				IOLog("OP2 GPU8916 C3Y: b476 NOTHING DREW -- "
				    "%u dwords before, %u after, 4/4 "
				    "fences.\n", beforeSt.count,
				    afterSt.count);
			} else if (first >= 380U && last >= 380U &&
			    drew >= 15000U && drew <= 16600U) {
				IOLog("OP2 GPU8916 C3Y: b476 ALL TWELVE "
				    "SOLID -- %u dwords, probes %u/%u. "
				    "Every slot is a block, so the bar now "
				    "reports twelve of twelve stages "
				    "measured.\n", drew, first, last);
			} else if (first >= 380U && last < 16U) {
				IOLog("OP2 GPU8916 C3Y: b476 ELEVEN AND A "
				    "RING -- %u dwords, probes %u/%u. "
				    "Slot 11 is still hollow: "
				    "A306_D4_BAR_DONE did not reach the "
				    "layout loop.\n", drew, first, last);
			} else {
				IOLog("OP2 GPU8916 C3Y: b476 ELSEWHERE -- "
				    "box r%u-%u c%u-%u, %u dwords, probes "
				    "%u/%u.\n",
				    afterSt.minRow, afterSt.maxRow,
				    afterSt.minCol, afterSt.maxCol,
				    drew, first, last);
			}
			if (laterSt.count + 1000U < afterSt.count) {
				IOLog("OP2 GPU8916 C3Y: b476 AND IT WAS "
				    "PAINTED OVER -- %u dwords at 400 ms "
				    "against %u at 0.\n", laterSt.count,
				    afterSt.count);
			}
		}

		/*
		 * b434 -- THE SECOND SUBMISSION.
		 *
		 * Everything above this line has been measured before anything
		 * risky happens. That ordering is the experiment: b328, b339 and
		 * b367 all wedged on a second submission, and every one of them
		 * wedged without having printed a complete first-draw result, so
		 * the boot could not say whether the first draw was fine and the
		 * second one killed it, or whether the first was already broken.
		 * Here the first draw's count, box, probes and samples are all in
		 * the log before this block is entered. If the second submission
		 * hangs, the boot still answers the twelve-stage question.
		 *
		 * What is deliberately IDENTICAL to the first submission:
		 *
		 *   the vertex page        same address, same page
		 *   the vertex count       72, so VFD_INDEX_MAX is unchanged
		 *   the stream             same op2_c3_sysmem_stream call
		 *   the state              same twelve blocks, same constants
		 *   the target             same scanout address, same geometry
		 *   the colour             same fragment program, same 0xffffffff
		 *
		 * What differs, and it is exactly one thing: the twelve blocks sit
		 * at y=680 instead of y=600. That is the minimum that makes the
		 * second draw's pixels its own. Without it the second draw would
		 * repaint pixels that are already white, the count delta would be
		 * zero, and "the ring was reused" could not be told from "the draw
		 * was dropped".
		 *
		 * PREDICTIONS, written before the measurement:
		 *
		 *   fences         4/4 at dwords 104..107, values 0xc3d401f4..f7
		 *   count          after2 - after1 = 15,840
		 *                  after2 - before = 31,680 (two bars, one splash)
		 *   box            after2 r360-723 c27-452
		 *   probes         bar1 slot0 400 (survived the second draw)
		 *                  bar2 slot0 400 (was 0 before this submission)
		 *                  bar2 slot11 400
		 *   samples        31,680 if ZPASS_DONE copies-and-clears,
		 *                  63,360 if it accumulates. Both are 2.0000 per
		 *                  fragment and both say the second draw
		 *                  rasterised 15,840 fragments; which one it is is
		 *                  a fact about the counter, not about the ring.
		 *
		 * The ME is halted and re-unhalted around the write pointer, the
		 * same handshake sysmem_run has used since b313. The ring is NOT
		 * rewound: op2_gpu_ring_append returns the current WPTR, which is
		 * the end of the first stream, so the second stream is queued
		 * behind the first exactly as a real driver would queue it.
		 */
#if A306_D4_RUN2
		{
			const uint32_t f2Dw0 = A306_D4_PANEL_FENCE2_DW;
			const uint32_t f2Val0 = A306_D4_PANEL_FENCE2_V;
			uint32_t landed2 = 0U, w2 = 0U, idle2 = 0U;
			uint32_t start2, rp2Before = 0U, rp2After = 0U;

			gOP2C3Verts = A306_D4_LAYOUT_BAR ?
			    op2_c3_vb_bar((uint32_t *)gOP2VbVirt,
			    A306_D4_BAR2_Y) :
			    op2_c3_vb_diamond((uint32_t *)gOP2VbVirt);
			op2_flush_dcache((vm_offset_t)gOP2VbVirt, PAGE_SIZE);

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();
			idle2 = op2_gpu_idle(fGPU, 100);
			start2 = op2_gpu_ring_append(fGPU, 8U * 96U,
			    &rp2Before);

			/*
			 * The prediction goes in the log BEFORE the risk, so a
			 * wedge below cannot be read as "we never said what we
			 * expected".
			 *
			 * idle2 belongs here rather than after the submission:
			 * it is the precondition for a clean halt-and-unhalt,
			 * and if the second submission wedges there is no
			 * later line to carry it. A non-idle ME here would
			 * mean the first draw had not drained and the halt
			 * below landed in the middle of it -- which is a
			 * different failure from "the ring cannot be reused"
			 * and has to be distinguishable.
			 */
			IOLog("OP2 GPU8916 C3Y: b476 sub2 predicted %u verts "
			    "y=%u idle=%u at=%u: 15840 dwords, box r%u-%u, "
			    "probes 400/400/400\n",
			    (unsigned)gOP2C3Verts, A306_D4_BAR2_Y, idle2,
			    start2, A306_D4_BAR2_Y,
			    A306_D4_BAR2_Y + A306_D4_BAR_H - 1U);

			if (start2 == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b476 sub2 NO ROOM "
				    "in the ring - the second draw did not "
				    "run, so this boot says nothing about "
				    "reuse\n");
			} else {
				gOP2C3Geom = &kGeomPanel;
				w2 = op2_c3_sysmem_stream(ring + start2,
				    statusPhys, 0U, gOP2C3Verts,
				    A306_PANEL_PHYS, f2Dw0, f2Val0);
				landed2 = op2_c3_sysmem_run(fGPU, st32, ring,
				    start2 + w2, f2Dw0, f2Val0);
				rp2After = op2_rd(fGPU, AXXX_CP_RB_RPTR);
				gOP2C3Geom = &kGeom64;

				if (landed2 != A306_D3_FENCES) {
					uint32_t extra = 0U;

					for (extra = 0U; extra < 8000U;
					    extra++) {
						op2_flush_dcache(
						    (vm_offset_t)st32, 512);
						if (st32[f2Dw0 + 3U] ==
						    f2Val0 + 3U) {
							break;
						}
						IODelay(1000);
					}
					landed2 = 0U;
					for (i = 0U;
					    i < A306_D3_FENCES; i++) {
						if (st32[f2Dw0 + i] ==
						    f2Val0 + i) {
							landed2++;
						}
					}
					IOLog("OP2 GPU8916 C3Y: b476 sub2 "
					    "extended wait %u ms -> fences "
					    "%u/4\n", extra, landed2);
				}

				IOLog("OP2 GPU8916 C3Y: b476 sub2 fences "
				    "%u/4 rptr %u->%u at=%u w=%u me=0x%08x\n",
				    landed2, rp2Before, rp2After, start2,
				    start2 + w2,
				    op2_rd(fGPU, AXXX_CP_ME_CNTL));

#if A306_D4_WALK
				/*
				 * b450 -- this is the wedge every no-halt
				 * boot risks, and the only boot where the
				 * stream that hung is still sitting in the
				 * ring unread. Walk it before anything else
				 * touches the ring, then try to revive the
				 * ME: if it comes back, the rest of this
				 * boot's experiments survive the hang.
				 */
				if (landed2 != A306_D3_FENCES) {
					op2_c3_ring_walk(ring, start2,
					    op2_rd(fGPU, AXXX_CP_RB_RPTR),
					    start2 + w2);
					landed2 = op2_c3_cp_revive(fGPU, st32,
					    f2Dw0, f2Val0);
					rp2After = op2_rd(fGPU,
					    AXXX_CP_RB_RPTR);
				}
#endif

				{
					uint32_t written = 0U, sum = 0U;
					uint32_t firstNz = ~0U, fnv = 0U;

					for (i = 0U;
					    i < A306_D4_SAMPLE_N; i++) {
						const uint32_t v = op2_c3_status_rd(st32,
						    A306_D4_SAMPLE_DW + i);

						if (v == A306_FILL) {
							continue;
						}
						if (written == 0U) {
							firstNz = i;
							fnv = v;
						}
						sum += v;
						written++;
					}
					IOLog("OP2 GPU8916 C3Y: b476 sub2 "
					    "samples written %u/%u first "
					    "+%d=0x%08x sum=%u\n", written,
					    (unsigned)A306_D4_SAMPLE_N,
					    (firstNz == ~0U) ? -1 :
					    (int)firstNz, fnv, sum);
				}

				op2_c3_panel_scan(panel, A306_PANEL_DW,
				    A306_PANEL_FILL, A306_PANEL_W, &after2St);
				IOLog("OP2 GPU8916 C3Y: b476 after2: %u dwords "
				    "0x%08x, box r%u-%u c%u-%u\n",
				    after2St.count, A306_PANEL_FILL,
				    after2St.minRow, after2St.maxRow,
				    after2St.minCol, after2St.maxCol);

				{
					const uint32_t b1 = op2_c3_panel_count_rect(
					    panel, A306_PANEL_W, 610U, 629U,
					    32U, 51U, A306_PANEL_DW,
					    A306_PANEL_FILL);
					const uint32_t b2 = op2_c3_panel_count_rect(
					    panel, A306_PANEL_W, 690U, 709U,
					    32U, 51U, A306_PANEL_DW,
					    A306_PANEL_FILL);
					const uint32_t b2last =
					    op2_c3_panel_count_rect(panel,
					    A306_PANEL_W, 690U, 709U, 430U, 449U,
					    A306_PANEL_DW, A306_PANEL_FILL);
					const uint32_t d1 = afterSt.count -
					    beforeSt.count;
					const uint32_t d2 = after2St.count -
					    afterSt.count;

					IOLog("OP2 GPU8916 C3Y: b476 probes "
					    "bar1 %u/400 bar2 %u/400 "
					    "bar2last %u/400; deltas %u then "
					    "%u\n", b1, b2, b2last, d1, d2);

					if (landed2 != A306_D3_FENCES) {
						IOLog("OP2 GPU8916 C3Y: "
						    "b476 SECOND WEDGED -- "
						    "%u of 4 fences at "
						    "104..107, so the second "
						    "stream was accepted "
						    "and never retired. "
						    "The first draw's "
						    "numbers above still "
						    "stand.\n", landed2);
					} else if (d2 < 1000U) {
						IOLog("OP2 GPU8916 C3Y: "
						    "b476 FENCES BUT NO "
						    "PIXELS -- 4/4 and %u "
						    "new dwords. The CP "
						    "walked the second "
						    "stream and the RB did "
						    "not store, which is "
						    "b349's blocking second "
						    "draw in a new "
						    "form.\n", d2);
					} else if (b1 >= 380U && b2 >= 380U &&
					    b2last >= 380U &&
					    d2 >= 15000U && d2 <= 16600U) {
						IOLog("OP2 GPU8916 C3Y: "
						    "b476 TWO DRAWS -- "
						    "%u then %u dwords, "
						    "probes %u/%u/%u. The "
						    "ring was reused "
						    "inside one boot and "
						    "the second draw "
						    "stored its own "
						    "pixels.\n", d1, d2,
						    b1, b2, b2last);
					} else {
						IOLog("OP2 GPU8916 C3Y: "
						    "b476 PARTIAL -- deltas "
						    "%u then %u, probes "
						    "%u/%u/%u, box "
						    "r%u-%u. Read the "
						    "numbers, not this "
						    "line.\n", d1, d2,
						    b1, b2, b2last,
						    after2St.minRow,
						    after2St.maxRow);
					}
				}
			}
		}
#endif /* A306_D4_RUN2 */

		/*
		 * b435 -- TWELVE MORE, ONE EVERY 400 ms.
		 *
		 * b434 asked whether the ring can be reused and got yes. This asks
		 * the question the answer was for: can the driver submit again and
		 * again, separated in time, while the rest of the kernel runs --
		 * interrupts, the console painting, other drivers booting?
		 *
		 * Two things make this different from "b434 with a bigger number":
		 *
		 *   time      400 ms between frames, so each submission starts on
		 *             a pipe that has been idle for a while rather than
		 *             one that drained a microsecond ago. A driver that
		 *             only works back-to-back would fail here and pass
		 *             b434.
		 *   count     each frame draws ONE block, so VFD_INDEX_MAX is 5
		 *             instead of 71. The vertex count has been 72 for two
		 *             boots; a second value that still produces the right
		 *             fragment count is worth more than a third boot at 72.
		 *
		 * The per-frame instrument is the sample counter, not the panel
		 * count. Each frame draws 30x44 = 1,320 fragments and the counter
		 * reads a fragment count directly, so twelve frames must read
		 * 1,320 twelve times. The panel count cannot carry that: the
		 * console paints white glyphs into the same buffer (b434), and
		 * twelve frames is twelve opportunities for it to interfere.
		 *
		 * PREDICTIONS:
		 *
		 *   per frame   fences 4/4 at dwords 108..111, values 0xc3d40258
		 *               upward in steps of 4
		 *   per frame   sample counter 1,320
		 *   per frame   1,320 new dwords in the panel
		 *   wptr        374 + 12 x 138 = 2,030, of the 4,096 the CP can
		 *               address -- so "no room" cannot happen, and if it
		 *               prints, something else is wrong
		 *   after 3     box r360-783 c27-452; added 15,840
		 *   probes      frame 0 (750-769, 32-51) 400
		 *               frame 11 (750-769, 430-449) 400
		 */
#if A306_D4_FRAMES
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			uint32_t prevFrag = op2_c3_status_rd(st32,
			    A306_D4_SAMPLE_DW);
			uint32_t okF = 0U, okG = 0U, wEnd = 0U;
			uint32_t k, landedK = 0U, fragK = 0U, idleK = 0U;
			uint32_t startK = 0U, wK = 0U, rpK = 0U;

			/*
			 * b436 -- one address per frame. b435 rewrote the page
			 * in place and got twelve draws of the same block, so
			 * this boot stops reusing an address: frame k writes
			 * to and fetches from base + k*64, and every one of
			 * those lines is read exactly once in the whole boot.
			 */
			IOLog("OP2 GPU8916 C3Y: b476 loop: %u frames, one block "
			    "each at its own address, %u ms apart, y=%u. "
			    "Predicted +1320 dwords and +1320 fragments per "
			    "frame, box r360-%u.\n",
			    (unsigned)A306_D4_FRAMES,
			    (unsigned)A306_D4_FRAME_MS,
			    (unsigned)A306_D4_FRAME_Y,
			    A306_D4_FRAME_Y + A306_D4_BAR_H - 1U);

			for (k = 0U; k < A306_D4_FRAMES; k++) {
				const uint32_t fkVal =
				    A306_D4_FRAME_FENCE_V + k * 4U;
				const uint32_t vbo =
				    k * A306_D4_FRAME_STRIDE;

				gOP2C3Verts = op2_c3_vb_frame(
				    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo),
				    k);
				gOP2C3VbPhys = vbBase + vbo;
				op2_c3_vb_flush(vbo);

				op2_wr(fGPU, AXXX_CP_ME_CNTL,
				    CP_ME_CNTL_HALT);
				IODelay(100);
				op2_barrier();
				idleK = op2_gpu_idle(fGPU, 100);
				startK = op2_gpu_ring_append(fGPU,
				    8U * 96U, &rpK);
				if (startK == ~0U) {
					IOLog("OP2 GPU8916 C3Y: b476 frame "
					    "%u NO ROOM -- wptr %u of %u, "
					    "so the loop stopped short.\n",
					    k, wEnd,
					    (unsigned)A306_RB_CP_DWORDS);
					break;
				}

				gOP2C3Geom = &kGeomPanel;
				wK = op2_c3_sysmem_stream(ring + startK,
				    statusPhys, 0U, gOP2C3Verts,
				    A306_PANEL_PHYS, fkDw, fkVal);
				landedK = op2_c3_sysmem_run(fGPU, st32, ring,
				    startK + wK, fkDw, fkVal);
				gOP2C3Geom = &kGeom64;
				wEnd = startK + wK;

				if (landedK == A306_D3_FENCES) {
					okF++;
				}
				/*
				 * b435 measured the counter to be CUMULATIVE
				 * -- sub 2 read 31,680 for two 15,840 draws --
				 * so the per-frame instrument is the
				 * INCREMENT, not the absolute value. Frame k
				 * reads 31,680 + (k+1) x 1,320, and the
				 * comparison below is a difference, which is
				 * also the only form that survives a wrap.
				 */
				fragK = op2_c3_status_rd(st32,
				    A306_D4_SAMPLE_DW);
				if (fragK - prevFrag == 1320U) {
					okG++;
				}

				/*
				 * Two lines for twelve frames. Every line is
				 * text on the panel, and the panel is the
				 * thing being measured -- so the loop reports
				 * at the first and last frame and keeps quiet
				 * in between. A wedge shows up as a missing
				 * final line with the first one present,
				 * which is enough to know where it stopped.
				 */
				if (k == 0U || k + 1U == A306_D4_FRAMES) {
					IOLog("OP2 GPU8916 C3Y: b476 frame "
					    "%u: idle=%u fences %u/4 frag +%u "
					    "(at %u) vbo %u wptr %u\n", k,
					    idleK, landedK,
					    fragK - prevFrag, fragK, vbo,
					    wEnd);
				}
				prevFrag = fragK;
				IODelay(A306_D4_FRAME_MS * 1000U);
			}
			gOP2C3VbPhys = vbBase;

			op2_c3_panel_scan(panel, A306_PANEL_DW,
			    A306_PANEL_FILL, A306_PANEL_W, &after3St);
			{
				const uint32_t added = after3St.count -
				    after2St.count;
				const uint32_t f0 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 32U, 51U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t fl = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U,
				    430U, 449U, A306_PANEL_DW,
				    A306_PANEL_FILL);

				IOLog("OP2 GPU8916 C3Y: b476 after3: %u dwords, "
				    "box r%u-%u c%u-%u; added %u; probes "
				    "%u/%u\n", after3St.count,
				    after3St.minRow, after3St.maxRow,
				    after3St.minCol, after3St.maxCol,
				    added, f0, fl);

				if (okF < A306_D4_FRAMES) {
					IOLog("OP2 GPU8916 C3Y: b476 LOOP "
					    "STALLED -- %u of %u frames "
					    "reached 4/4, wptr %u. A loop "
					    "that stops is a different "
					    "failure from one that draws "
					    "nothing.\n", okF,
					    (unsigned)A306_D4_FRAMES, wEnd);
				} else if (okG < A306_D4_FRAMES) {
					IOLog("OP2 GPU8916 C3Y: b476 LOOP "
					    "RAN, FRAGMENTS ODD -- all %u "
					    "frames 4/4 but only %u added "
					    "exactly 1320. Read the "
					    "per-frame line above.\n",
					    (unsigned)A306_D4_FRAMES, okG);
				} else if (f0 >= 380U && fl >= 380U &&
				    added >= 15000U && added <= 18000U) {
					IOLog("OP2 GPU8916 C3Y: b476 LOOP "
					    "DREW -- %u of %u frames 4/4 and "
					    "+1320 fragments each, %u dwords "
					    "added against 15840 predicted, "
					    "probes %u/%u. Twelve blocks in "
					    "twelve places: a fresh address "
					    "is fetched fresh, and the "
					    "driver now draws something "
					    "that changes.\n", okF,
					    (unsigned)A306_D4_FRAMES, added,
					    f0, fl);
				} else if (fl < 16U) {
					IOLog("OP2 GPU8916 C3Y: b476 SAME "
					    "PLACE AGAIN -- %u of %u frames "
					    "4/4 with exact fragments, but "
					    "frame 0's probe reads %u and "
					    "frame 11's reads %u. A fresh "
					    "address did NOT defeat the "
					    "fetch, so the cache is not "
					    "per-address and the fix is a "
					    "CP cache invalidate.\n", okF,
					    (unsigned)A306_D4_FRAMES, f0, fl);
				} else {
					IOLog("OP2 GPU8916 C3Y: b476 LOOP "
					    "PARTIAL -- %u dwords added, "
					    "probes %u/%u, box r%u-%u. "
					    "Read the numbers, not this "
					    "line.\n", added, f0, fl,
					    after3St.minRow, after3St.maxRow);
				}
			}
		}
#endif /* A306_D4_FRAMES */

		/*
		 * b437 -- THE ERASE.
		 *
		 * Three submissions, and the third is the one that matters:
		 *
		 *   s=0  white block at x=27        probe x27 -> 400
		 *   s=1  the SAME rectangle, the    probe x27 -> 0
		 *        same vertices, the same
		 *        address+64, but a zero
		 *        constant block
		 *   s=2  white block at x=63        probe x27 -> 0, x63 -> 400
		 *
		 * The final state is ONE block, at the second position. If the
		 * erase works the panel ends with exactly one block and the
		 * total is the b434 baseline plus 1,320 -- not plus 2,640. If it
		 * does not, both blocks are there and both probes read 400.
		 *
		 * That is the whole difference between drawing and animating: a
		 * frame can already be drawn somewhere new (b436); this asks
		 * whether the previous one can be taken away.
		 *
		 * Each step gets its own vertex address for the reason b436
		 * measured: the fetch is cached per address, and step 1's
		 * vertices are byte-identical to step 0's, so reusing the
		 * address would draw step 0's data and prove nothing.
		 */
#if A306_D4_ERASE
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			uint32_t s, wEnd = 0U, okF = 0U;
			uint32_t prevCount = after2St.count;
			uint32_t cnt[3], ph[3], pn[3];

			for (s = 0U; s < 3U; s++) {
				cnt[s] = 0U;
				ph[s] = 0U;
				pn[s] = 0U;
			}

			/*
			 * b438 -- the zero block goes into the constant page
			 * at byte 128, and the load names that offset. b437
			 * tried to select it with a pointer that nothing read
			 * (BIND_IN_DRAW is 0); the page is what the live
			 * stream actually fetches from.
			 */
			if (gOP2ConstVirt != NULL) {
				memcpy((void *)((uintptr_t)gOP2ConstVirt + 128U),
				    kFsConstZero, 16U * 4U);
				op2_flush_dcache((vm_offset_t)gOP2ConstVirt,
				    PAGE_SIZE);
			}

			IOLog("OP2 GPU8916 C3Y: b476 erase: white at x=27, then "
			    "the same rect with a zero constant, then white at "
			    "x=63. Predicted probes 400 / 0 / 0 and 400, net "
			    "+1320.\n");

			for (s = 0U; s < 3U; s++) {
				const uint32_t vbo = s * A306_D4_FRAME_STRIDE;
				const uint32_t slot = (s == 2U) ? 1U : 0U;
				const uint32_t fkVal =
				    A306_D4_FRAME_FENCE_V + s * 4U;
				uint32_t landedS = 0U, wS = 0U;
				uint32_t startS, rpS = 0U, idleS = 0U;

				gOP2C3Verts = op2_c3_vb_frame(
				    (uint32_t *)((uintptr_t)gOP2VbVirt + vbo),
				    slot);
				gOP2C3VbPhys = vbBase + vbo;
				gOP2C3FsConstOff = (s == 1U) ? 128U : 0U;
				op2_c3_vb_flush(vbo);

				op2_wr(fGPU, AXXX_CP_ME_CNTL,
				    CP_ME_CNTL_HALT);
				IODelay(100);
				op2_barrier();
				idleS = op2_gpu_idle(fGPU, 100);
				startS = op2_gpu_ring_append(fGPU,
				    8U * 96U, &rpS);
				if (startS == ~0U) {
					IOLog("OP2 GPU8916 C3Y: b476 step %u "
					    "NO ROOM -- wptr %u of %u\n", s,
					    wEnd,
					    (unsigned)A306_RB_CP_DWORDS);
					break;
				}

				gOP2C3Geom = &kGeomPanel;
				wS = op2_c3_sysmem_stream(ring + startS,
				    statusPhys, 0U, gOP2C3Verts,
				    A306_PANEL_PHYS, fkDw, fkVal);
				landedS = op2_c3_sysmem_run(fGPU, st32, ring,
				    startS + wS, fkDw, fkVal);
				gOP2C3Geom = &kGeom64;
				wEnd = startS + wS;
				if (landedS == A306_D3_FENCES) {
					okF++;
				}

				op2_c3_panel_scan(panel, A306_PANEL_DW,
				    A306_PANEL_FILL, A306_PANEL_W, &after3St);
				cnt[s] = after3St.count;
				ph[s] = op2_c3_panel_count_rect(panel,
				    A306_PANEL_W, 750U, 769U, 32U, 51U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				pn[s] = op2_c3_panel_count_rect(panel,
				    A306_PANEL_W, 750U, 769U, 70U, 89U,
				    A306_PANEL_DW, A306_PANEL_FILL);

				IOLog("OP2 GPU8916 C3Y: b476 step %u (%s): "
				    "idle=%u fences %u/4 count %u delta %d, "
				    "x27 %u x63 %u wptr %u\n", s,
				    (s == 1U) ? "zero" : "white", idleS,
				    landedS, cnt[s],
				    (int)(cnt[s] - prevCount), ph[s], pn[s],
				    wEnd);
				prevCount = cnt[s];
				IODelay(A306_D4_FRAME_MS * 1000U);
			}
			gOP2C3FsConstOff = 0U;
			gOP2C3VbPhys = vbBase;

			if (okF < 3U) {
				IOLog("OP2 GPU8916 C3Y: b476 NO VERDICT -- "
				    "%u of 3 steps reached 4/4.\n", okF);
			} else if (ph[1] < 16U && ph[2] < 16U &&
			    pn[2] >= 380U) {
				IOLog("OP2 GPU8916 C3Y: b476 ERASED -- x27 read "
				    "%u, %u, %u and x63 read %u. The zero "
				    "constant removed the block and the next "
				    "draw landed elsewhere: the panel ends "
				    "with ONE block, so a frame can now be "
				    "taken away as well as added.\n",
				    ph[0], ph[1], ph[2], pn[2]);
			} else if (ph[1] >= 380U) {
				IOLog("OP2 GPU8916 C3Y: b476 NOT ERASED -- x27 "
				    "still reads %u after the zero-constant "
				    "draw. Either the RB discarded an "
				    "alpha-0 fragment or the constant did "
				    "not reach the FS; the next boot tells "
				    "those apart by using a colour with "
				    "alpha 1.\n", ph[1]);
			} else {
				IOLog("OP2 GPU8916 C3Y: b476 PARTIAL -- x27 "
				    "%u/%u/%u, x63 %u, counts %u/%u/%u. "
				    "Read the numbers, not this line.\n",
				    ph[0], ph[1], ph[2], pn[2], cnt[0],
				    cnt[1], cnt[2]);
			}
		}
#endif /* A306_D4_ERASE */

		/*
		 * b439 -- THE ANIMATION LOOP.
		 *
		 * Ten frames. Frame k erases the block frame k-1 drew and draws
		 * its own one slot to the right. The panel therefore holds
		 * exactly one block at all times, and it moves.
		 *
		 * PREDICTIONS
		 *
		 *   submissions      1 (frame 0) + 9 x 2 = 19
		 *   wptr            374 + 19 x 138 = 2,996 of 4,096
		 *   every one       4/4 fences, and a fragment increment of
		 *                   exactly 1,320 -- erases included, because an
		 *                   erase is a draw that stores a different
		 *                   colour
		 *   final panel     ONE block, at slot 9 (cols 351..380)
		 *   final count     baseline + 1,320, not + 13,200
		 *
		 * The last two are the whole test. If the erase failed, ten
		 * blocks accumulate and the count grows by 13,200. If the
		 * animation worked, nine of them were taken away again and the
		 * count is the baseline plus one.
		 *
		 * The probes are at slot 0 (cols 32..51), slot 4 (cols 176..195)
		 * and slot 9 (cols 355..374). Predicted 0 / 0 / 400.
		 */
#if A306_D4_PRIM
		/*
		 * b442 -- WHAT THE 2 MS IS MADE OF.
		 *
		 * b441 measured 2,065 us per submission with a spread of +-1.7%
		 * over 35 submissions and two different lap sizes. A spread that
		 * tight is not work; it is a fixed wait. The code names four
		 * candidates and every one of them is a constant:
		 *
		 *   op2_c3_sysmem_run polls the fence, and the poll checks the
		 *   status page, then waits IODelay(1000) before checking again.
		 *   The b441 witness lines read "2 samples" -- so the fence was
		 *   already there on the second look and the submission paid a
		 *   FULL millisecond to find out. That is the floor, and it is
		 *   half of the measurement.
		 *
		 *   four IODelay(100) per submission: one in panel_block before
		 *   the append, three in sysmem_run around the WPTR write.
		 *
		 *   op2_flush_dcache(ring, 32 KiB) -- 1,024 cache lines cleaned
		 *   and invalidated on the CPU, every submission, for a stream
		 *   that is 138 dwords long.
		 *
		 *   three IOLog lines from the b346/b367 witness.
		 *
		 * This boot measures the primitives instead of arguing about
		 * them. Nothing else changes: every pixel verdict below must
		 * still hold exactly.
		 *
		 * PREDICTION
		 *
		 *   IODelay(100)    ~100 us     (it is documented as microseconds)
		 *   IODelay(1000)  ~1,000 us
		 *   flush 32 KiB    100-250 us
		 *   flush 512 B      <5 us
		 *
		 *   so 2,065 us = 1,000 (poll) + 400 (4 x 100) + ~150 (flush)
		 *   + the rest in text and register reads: the poll is HALF,
		 *   the fixed delays a fifth, the flush under a tenth.
		 *
		 *   If IODelay(100) instead reads ~1,000 us the port treats its
		 *   argument as milliseconds and the four calls are 4 ms -- which
		 *   the 2,065 us measurement already rules out, so this is a
		 *   check on the clock, not on the arithmetic.
		 */
		{
			uint64_t p0;
			uint32_t d100, d1000, df32, df512;

			p0 = mach_absolute_time();
			IODelay(100);
			d100 = (uint32_t)(mach_absolute_time() - p0);

			p0 = mach_absolute_time();
			IODelay(1000);
			d1000 = (uint32_t)(mach_absolute_time() - p0);

			p0 = mach_absolute_time();
			op2_flush_dcache((vm_offset_t)ring, A306_RB_BYTES);
			df32 = (uint32_t)(mach_absolute_time() - p0);

			p0 = mach_absolute_time();
			op2_flush_dcache((vm_offset_t)st32, 512U);
			df512 = (uint32_t)(mach_absolute_time() - p0);

			IOLog("OP2 GPU8916 C3Y: b476 primitives: d100 %u us, "
			    "d1000 %u us, flush32K %u us, flush512 %u us. "
			    "Predicted 2065 = 1x1000 + 4x100 + flush + text.\n",
			    op2_c3_ticks_to_us(d100),
			    op2_c3_ticks_to_us(d1000),
			    op2_c3_ticks_to_us(df32),
			    op2_c3_ticks_to_us(df512));
		}
#endif /* A306_D4_PRIM */

#if A306_D4_ANIM_FRAMES
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			uint32_t sub = 0U, k, subs = 0U;
			uint32_t wEnd = 0U, okF = 0U, okN = 0U;
			uint32_t landed, delta;
			struct op2_c3_rate rate;
			uint64_t t0;

			op2_c3_rate_init(&rate);

			if (gOP2ConstVirt != NULL) {
				memcpy((void *)((uintptr_t)gOP2ConstVirt + 128U),
				    kFsConstZero, 16U * 4U);
				op2_flush_dcache((vm_offset_t)gOP2ConstVirt,
				    PAGE_SIZE);
			}

			IOLog("OP2 GPU8916 C3Y: b476 anim: %u frames, erase then "
			    "draw, %u ms apart, y=%u. Predicted 19 submissions, "
			    "wptr 2996, one block left at slot %u.\n",
			    (unsigned)A306_D4_ANIM_FRAMES,
			    (unsigned)A306_D4_FRAME_MS,
			    (unsigned)A306_D4_FRAME_Y,
			    (unsigned)(A306_D4_ANIM_FRAMES - 1U));

			for (k = 0U; k < A306_D4_ANIM_FRAMES; k++) {
				if (k > 0U) {
					t0 = mach_absolute_time();
					landed = op2_c3_panel_block(fGPU, st32,
					    ring, statusPhys, vbBase, sub++,
					    k - 1U, 128U, fkDw,
					    A306_D4_FRAME_FENCE_V +
					    subs * 4U, &wEnd, &delta);
					op2_c3_rate_add(&rate, (uint32_t)
					    (mach_absolute_time() - t0));
					subs++;
					if (landed == A306_D3_FENCES) {
						okF++;
					}
					if (delta == 1320U) {
						okN++;
					}
				}

				t0 = mach_absolute_time();
				landed = op2_c3_panel_block(fGPU, st32, ring,
				    statusPhys, vbBase, sub++, k, 0U, fkDw,
				    A306_D4_FRAME_FENCE_V + subs * 4U,
				    &wEnd, &delta);
				op2_c3_rate_add(&rate,
				    (uint32_t)(mach_absolute_time() - t0));
				subs++;
				if (landed == A306_D3_FENCES) {
					okF++;
				}
				if (delta == 1320U) {
					okN++;
				}

				if (k == 0U ||
				    k + 1U == A306_D4_ANIM_FRAMES) {
					IOLog("OP2 GPU8916 C3Y: b476 frame "
					    "%u: fences %u/4 frag +%u wptr "
					    "%u\n", k, landed, delta, wEnd);
				}
				if (A306_D4_FRAME_MS != 0U) {
					IODelay(A306_D4_FRAME_MS * 1000U);
				}
			}
			IOLog("OP2 GPU8916 C3Y: b476 rate anim: %u submissions, "
			    "avg %u us, min %u us, max %u us, %u ticks/ms. "
			    "A frame is two of these.\n", rate.n,
			    rate.n ? op2_c3_ticks_to_us(rate.sum / rate.n) : 0U,
			    op2_c3_ticks_to_us(rate.min),
			    op2_c3_ticks_to_us(rate.max), 19200U);
			gOP2C3FsConstOff = 0U;
			gOP2C3VbPhys = vbBase;

			op2_c3_panel_scan(panel, A306_PANEL_DW,
			    A306_PANEL_FILL, A306_PANEL_W, &after3St);
			{
				const uint32_t p0 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 32U, 51U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t p4 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 176U, 195U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t p9 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 355U, 374U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t added = after3St.count -
				    after2St.count;

				IOLog("OP2 GPU8916 C3Y: b476 after3: %u dwords, "
				    "box r%u-%u c%u-%u; added %u; probes "
				    "s0 %u s4 %u s9 %u\n", after3St.count,
				    after3St.minRow, after3St.maxRow,
				    after3St.minCol, after3St.maxCol, added,
				    p0, p4, p9);

				if (okF < subs) {
					IOLog("OP2 GPU8916 C3Y: b476 STALLED -- "
					    "%u of %u submissions reached 4/4, "
					    "wptr %u.\n", okF, subs, wEnd);
				} else if (p0 < 16U && p4 < 16U && p9 >= 380U &&
				    added <= 3000U) {
					IOLog("OP2 GPU8916 C3Y: b476 MOTION -- "
					    "%u of %u submissions 4/4 and %u "
					    "with exact fragments, probes %u/%u/"
					    "%u, %u dwords net. One block, "
					    "moving: erase and draw in the "
					    "same loop.\n", okF, subs, okN,
					    p0, p4, p9, added);
				} else if (p0 >= 380U || p4 >= 380U) {
					IOLog("OP2 GPU8916 C3Y: b476 TRAIL -- "
					    "probes %u/%u/%u, %u dwords net. "
					    "Earlier blocks survived, so the "
					    "erase in the loop did not take "
					    "even though b438's did.\n", p0,
					    p4, p9, added);
				} else {
					IOLog("OP2 GPU8916 C3Y: b476 ELSEWHERE "
					    "-- probes %u/%u/%u, %u dwords, "
					    "box r%u-%u.\n", p0, p4, p9,
					    added, after3St.minRow,
					    after3St.maxRow);
				}
			}
		}
#endif /* A306_D4_ANIM_FRAMES */

#if A306_D4_WRAP
		/*
		 * TWO laps, not one, and the second is the one that matters.
		 *
		 * b466 runs a 16,384-dword ring, so lap 1 wraps at WPTR 2,996
		 * and pads 13,388 dwords, and lap 2 wraps at 1,104 and pads
		 * 15,280. Both are far above the 767-dword bound that
		 * ensure_room's reserve puts on a pad, so both pads cover
		 * ground this boot has written: lap 1's covers the animation
		 * streams b439 leaves above 2,996, and lap 2's covers all of
		 * them. That is the case every real lap after the first will
		 * be in, and the case b316 died in. A driver that only
		 * survives lap 1 has not wrapped a ring, it has wrapped a
		 * zero page.
		 *
		 * These are also the longest walks the project has measured.
		 * b465 fitted `0.326 us x (ring - wptr)` over walks
		 * 4,742..7,088 with an intercept of -38 us; 13,388 and 15,280
		 * extend that range 3.2x, so this boot is the far end of the
		 * line and the place where a non-zero intercept would show.
		 */
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			uint32_t n = A306_D4_ANIM_FRAMES * 2U - 1U;
			uint32_t lap, k, subs = 0U, okF = 0U, okN = 0U;
			uint32_t wEnd = 0U, landed, delta;
			uint32_t wIn[2], pad[2], rpA[2];
			struct op2_c3_rate wrate;
			uint64_t wt0;

			op2_c3_rate_init(&wrate);

			IOLog("OP2 GPU8916 C3Y: b476 wrap: two laps, 4 frames "
			    "each, y=%u, ring %u. Predicted pad 13388 then "
			    "15280, rptr 0 after each, 16 submissions, "
			    "wptr 1104, one block left at slot 9.\n",
			    (unsigned)A306_D4_FRAME_Y,
			    (unsigned)A306_RB_CP_DWORDS);

			for (lap = 0U; lap < 2U; lap++) {
				uint32_t wUs;

				/*
				 * b458 -- TIME THE WRAP HERE, WHERE IT
				 * HAPPENS.
				 *
				 * b456 measured 1,422 us for a wrap and
				 * that number came from ensure_room, in
				 * the compositor block. The wrap block's
				 * own two wraps were never timed -- the
				 * per-submission timer starts after
				 * ring_wrap returns -- so when b457's
				 * pad killed the CP at the first wrap,
				 * the boot lost the measurement it
				 * existed to make. The timing is taken
				 * before lap 1 runs and before the
				 * IOLog, so a fatal pad still reports
				 * what the pad cost.
				 */
				wt0 = mach_absolute_time();
				(void)op2_c3_ring_wrap(fGPU, ring,
				    &wIn[lap], &pad[lap], &rpA[lap]);
				wUs = op2_c3_ticks_to_us(
				    mach_absolute_time() - wt0);
				IOLog("OP2 GPU8916 C3Y: b476 wrap %u: wptr %u "
				    "pad %u rptr %u took %u us hdr %08x\n",
				    lap, wIn[lap], pad[lap], rpA[lap],
				    wUs, gOP2C3WrapHdr);
				/*
				 * b534 -- the b460 "five parts" line is gone with
				 * the pad it timed. flush/idle/me/wptr/poll were
				 * the pad's phases; a wrap is now four register
				 * writes and the line above already carries what
				 * the wrap cost (`took %u us`), which is the same
				 * number and is measured on the path that runs.
				 */

				for (k = 0U; k < 4U; k++) {
					uint32_t from, to;

					if (lap == 0U) {
						from = 9U - k;
						to = 8U - k;
					} else {
						from = 5U + k;
						to = 6U + k;
					}

					wt0 = mach_absolute_time();
					landed = op2_c3_panel_block(fGPU, st32,
					    ring, statusPhys, vbBase, n, from,
					    128U, fkDw,
					    A306_D4_FRAME_FENCE_V + n * 4U,
					    &wEnd, &delta);
					op2_c3_rate_add(&wrate, (uint32_t)
					    (mach_absolute_time() - wt0));
					subs++;
					if (landed == A306_D3_FENCES) {
						okF++;
					}
					if (delta == 1320U) {
						okN++;
					}

					wt0 = mach_absolute_time();
					landed = op2_c3_panel_block(fGPU, st32,
					    ring, statusPhys, vbBase, n + 1U, to,
					    0U, fkDw, A306_D4_FRAME_FENCE_V +
					    (n + 1U) * 4U, &wEnd, &delta);
					op2_c3_rate_add(&wrate, (uint32_t)
					    (mach_absolute_time() - wt0));
					n += 2U;
					subs++;
					if (landed == A306_D3_FENCES) {
						okF++;
					}
					if (delta == 1320U) {
						okN++;
					}
				}
			}
			IOLog("OP2 GPU8916 C3Y: b476 rate wrap: %u submissions, "
			    "avg %u us, min %u us, max %u us. The pad is walked "
			    "by the CP, so lap 2 should not cost more than lap "
			    "1.\n", wrate.n,
			    wrate.n ? op2_c3_ticks_to_us(wrate.sum / wrate.n) :
			    0U, op2_c3_ticks_to_us(wrate.min),
			    op2_c3_ticks_to_us(wrate.max));
			gOP2C3FsConstOff = 0U;
			gOP2C3VbPhys = vbBase;

			op2_c3_panel_scan(panel, A306_PANEL_DW,
			    A306_PANEL_FILL, A306_PANEL_W, &after4St);
			{
				const uint32_t q0 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 32U, 51U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t q5 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 140U, 159U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t q9 = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 750U, 769U, 355U, 374U,
				    A306_PANEL_DW, A306_PANEL_FILL);
				const uint32_t added2 = after4St.count -
				    after3St.count;

				IOLog("OP2 GPU8916 C3Y: b476 after4: %u dwords, "
				    "box r%u-%u c%u-%u; added %u; probes "
				    "s0 %u s5 %u s9 %u\n", after4St.count,
				    after4St.minRow, after4St.maxRow,
				    after4St.minCol, after4St.maxCol, added2,
				    q0, q5, q9);

				/*
				 * b466 -- the guard is `rptr < 64`, not
				 * `rptr < 2996`. The old constant was the
				 * wptr where the 4,096-dword ring used to
				 * stop; on a 16,384-dword ring a drained
				 * RPTR is 0 and anything else means the
				 * pointer never came back. Testing the
				 * ring size here would have made the
				 * verdict depend on a constant it does not
				 * need.
				 */
				if (wEnd == ~0U || rpA[0] >= 64U ||
				    rpA[1] >= 64U) {
					IOLog("OP2 GPU8916 C3Y: b476 NO WRAP -- "
					    "wptr %u, rptr %u then %u, %u of %u "
					    "submissions 4/4. RPTR is monotonic "
					    "here; the re-arm needs "
					    "CP_RB_RPTR_WR.\n", wEnd, rpA[0],
					    rpA[1], okF, subs);
				} else if (okF == subs && okN == subs &&
				    wEnd == 1104U && q9 >= 380U && q5 < 16U &&
				    q0 < 16U && rpA[0] < 64U && rpA[1] < 64U) {
					IOLog("OP2 GPU8916 C3Y: b476 WRAPPED -- "
					    "rptr 0 after both laps, %u of %u "
					    "submissions 4/4, %u with exact "
					    "fragments, wptr back to %u, "
					    "probes %u/%u/%u. The ring is "
					    "circular and motion is no longer "
					    "capped at 29 submissions.\n", okF,
					    subs, okN, wEnd, q0, q5, q9);
				} else {
					IOLog("OP2 GPU8916 C3Y: b476 STALE -- "
					    "%u of %u 4/4, %u exact, wptr %u, "
					    "rptr %u then %u, probes %u/%u/%u, "
					    "%u dwords, box r%u-%u. The pad did "
					    "not cover what the CP walked.\n", okF,
					    subs, okN, wEnd, rpA[0], rpA[1], q0,
					    q5, q9, added2, after4St.minRow,
					    after4St.maxRow);
				}
			}
		}
#endif /* A306_D4_WRAP */

#if A306_D4_FILL
		/*
		 * b448 -- THE SCISSOR, and the last thing this boot draws.
		 *
		 * b447 measured a full-screen fill at 409,920 fragments exact,
		 * 21,969 us, 18 M/s, against a submission cost of 281 us. So
		 * the only way a UI gets a frame rate is by touching less than
		 * the whole panel -- and that needs the screen scissor to clip,
		 * a field that has only ever held the full target.
		 *
		 * Two fills, one variable between them:
		 *
		 *   fill 1  full quad, no scissor,      WHITE  control
		 *   fill 2  full quad, scissor 480x427, ZERO   clipped
		 *
		 * The SAME full-screen quad is drawn both times, so the vertex
		 * data and the window are identical and only the scissor
		 * differs. Fill 2 paints black, so the pixels say where it
		 * went: the top half of the panel should go white -> black
		 * while the bottom half stays white.
		 *
		 * PREDICTION
		 *
		 *   frag 1  409,920 (reproducing b447)      us 1 ~22,000
		 *   frag 2  204,960 = 480 x 427             us 2 ~11,000
		 *   after fill 2: white top ~0, bottom ~204,960 plus text
		 *
		 *   CLIPPED   frag 2 exact and the top went black. The scissor
		 *             clips and dirty rectangles are possible.
		 *   IGNORED   frag 2 = 409,920. The scissor is decorative on
		 *             this part and the clip must come from binning or
		 *             from the vertex data instead.
		 *   ELSEWHERE frag 2 exact but the black landed somewhere else.
		 */
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			uint32_t f1, f2, f3, w1, w2, w3, u1, u2, u3;
			uint32_t l1, l2, l3;
			uint32_t top, bot;

			IOLog("OP2 GPU8916 C3Y: b476 scissor: full quad twice, "
			    "%ux%u then clipped to %ux%u. Predicted 409920 "
			    "then 204960.\n", (unsigned)A306_PANEL_W,
			    (unsigned)A306_PANEL_H, (unsigned)A306_PANEL_W,
			    (unsigned)(A306_PANEL_H / 2U));

			l1 = op2_c3_panel_fill(fGPU, st32, ring, statusPhys,
			    vbBase, 3000U, (float)A306_PANEL_W,
			    (float)A306_PANEL_H, 0U, 0U, 0U, fkDw,
			    A306_D4_FRAME_FENCE_V + 200U, &f1, &w1, &u1);
			IOLog("OP2 GPU8916 C3Y: b476 fill 1: fences %u/4 frag "
			    "%u in %u us\n", l1, f1, u1);

			l2 = op2_c3_panel_fill(fGPU, st32, ring, statusPhys,
			    vbBase, 3072U, (float)A306_PANEL_W,
			    (float)A306_PANEL_H, A306_PANEL_W,
			    A306_PANEL_H / 2U, 128U, fkDw,
			    A306_D4_FRAME_FENCE_V + 204U, &f2, &w2, &u2);

			top = op2_c3_panel_count_rect(panel, A306_PANEL_W,
			    0U, A306_PANEL_H / 2U - 1U, 0U,
			    A306_PANEL_W - 1U, A306_PANEL_DW,
			    A306_PANEL_FILL);
			bot = op2_c3_panel_count_rect(panel, A306_PANEL_W,
			    A306_PANEL_H / 2U, A306_PANEL_H - 1U, 0U,
			    A306_PANEL_W - 1U, A306_PANEL_DW,
			    A306_PANEL_FILL);

			/*
			 * b452 -- THE THIRD POINT, AND WHY TWO WERE NOT
			 * ENOUGH.
			 *
			 * b447 and b448 left two areas measured: 409,920
			 * fragments in 21,971 us and 204,960 in 11,750. Two
			 * points always fit a line, and this line's intercept
			 * came out at ~1,528 us -- five times the 281 us
			 * submission the driver charges for everything else.
			 * Either a panel fill really does carry 1.5 ms of
			 * fixed cost that no other draw pays, or the poll was
			 * quantizing the time and the intercept is an
			 * artifact. Two points cannot tell those apart.
			 *
			 * 30 x 44 = 1,320 fragments can. It is the same
			 * rectangle the bar already draws, and it sits so far
			 * down the line that the two models are not close:
			 *
			 *   quantization only   281 + 1,320/20.05M =   347 us
			 *   real fixed cost   1,528 + 1,320/20.05M = 1,594 us
			 *
			 * A factor of 4.6 with no ambiguity in between. The
			 * fit line then reports both coefficients, so the
			 * answer is in the log rather than in the argument.
			 *
			 * It is drawn AFTER the top/bottom counts on purpose:
			 * it paints white at (0,0), which is inside the half
			 * that fill 2 turned black, and counting first is what
			 * keeps that count meaningful.
			 */
			l3 = op2_c3_panel_fill(fGPU, st32, ring, statusPhys,
			    vbBase, 3144U, 30.0f, 44.0f, 30U, 44U, 0U, fkDw,
			    A306_D4_FRAME_FENCE_V + 208U, &f3, &w3, &u3);
			IOLog("OP2 GPU8916 C3Y: b476 fill 3: fences %u/4 frag "
			    "%u in %u us, wptr %u; 30x44 at the origin\n",
			    l3, f3, u3, w3);

			{
				const uint32_t bigF = A306_PANEL_DW;
				const uint32_t smlF = 30U * 44U;
				uint64_t perK = 0U;
				int64_t icept = 0;

				if (u1 > u3 && bigF > smlF) {
					perK = ((uint64_t)(u1 - u3) * 1000U) /
					    (uint64_t)(bigF - smlF);
					icept = (int64_t)u3 -
					    (int64_t)(((uint64_t)(u1 - u3) *
					    (uint64_t)smlF) /
					    (uint64_t)(bigF - smlF));
				}
				IOLog("OP2 GPU8916 C3Y: b476 fit: %u frag "
				    "%u us, %u frag %u us, %u frag %u us; "
				    "%llu us per 1000 frag, intercept "
				    "%lld us\n", smlF, u3,
				    (unsigned)(A306_PANEL_W *
				    (A306_PANEL_H / 2U)), u2, bigF, u1,
				    perK, icept);
			}

			IOLog("OP2 GPU8916 C3Y: b476 fill 2: fences %u/4 frag "
			    "%u in %u us, wptr %u; white top %u bottom "
			    "%u\n", l2, f2, u2, w2, top, bot);

			if (l1 < A306_D3_FENCES || l2 < A306_D3_FENCES) {
				IOLog("OP2 GPU8916 C3Y: b476 STALLED -- fences "
				    "%u/4 then %u/4.\n", l1, l2);
			} else if (f2 == A306_PANEL_DW) {
				IOLog("OP2 GPU8916 C3Y: b476 IGNORED -- fill 2 "
				    "wrote %u fragments, the whole target. "
				    "The scissor does not clip.\n", f2);
			} else if (f2 == (A306_PANEL_W * (A306_PANEL_H / 2U)) &&
			    top < 200U && bot > 200000U) {
				IOLog("OP2 GPU8916 C3Y: b476 CLIPPED -- %u of "
				    "%u fragments, top %u bottom %u, %u us "
				    "against %u. The scissor clips: a draw can "
				    "touch half the panel and cost half the "
				    "time.\n", f2, A306_PANEL_DW, top, bot, u2,
				    u1);
			} else {
				IOLog("OP2 GPU8916 C3Y: b476 ELSEWHERE -- %u "
				    "fragments, top %u bottom %u, %u us.\n",
				    f2, top, bot, u2);
			}

			/*
			 * b454 -- THE MISSING RESTORE, AND THE BUG IT CAUSED.
			 *
			 * Every other block that captures `vbBase` puts it back
			 * before it returns (b439's animation, both wrap blocks,
			 * the bar). The fill block did not, so it left
			 * gOP2C3VbPhys at vbBase + 3,144 -- fill 3's vertex
			 * offset -- and b453's compositor captured THAT as its
			 * base and added 1,300 more. The CPU wrote its vertices
			 * at page + 1,300; the GPU fetched from page + 4,444.
			 *
			 * The log said so in the only way that matters: a
			 * full-screen background came back in 73 us with 0
			 * fragments, and a 30 x 44 rectangle reported 115,440
			 * fragments and then a whole screen. Garbage vertices
			 * from an address nobody wrote.
			 *
			 * This is the b447 lesson with a different address:
			 * what the GPU fetches from is a number, and the number
			 * has to be the one the CPU wrote to.
			 */
			gOP2C3VbPhys = vbBase;
		}
#endif /* A306_D4_FILL */

#if A306_D4_COMPOSE
		/*
		 * b453 -- THE COMPOSITOR.
		 *
		 * Everything before this measured one draw. This is the first
		 * block that draws a FRAME the way a UI has to: paint the
		 * background once, then touch only the rectangles that
		 * changed, and prove that nothing else moved.
		 *
		 * The design rests on b452's fit -- 139 us + 0.0524 us per
		 * fragment -- which says a 30 x 44 rectangle costs 208 us of
		 * GPU time, not the 1.5 ms the old quantized numbers implied.
		 * If that is right, a frame of two small rectangles is under a
		 * millisecond and the rasteriser stops being the limit for
		 * anything but a full-screen redraw.
		 *
		 * The background is one full-screen fill (black, 409,920
		 * fragments, ~21.6 ms) and is paid ONCE. Then eight frames,
		 * each erasing the block where it was and drawing it where it
		 * now is. The block walks 40 px right per frame along y = 200,
		 * which is deliberately ABOVE the console box (r360-479): the
		 * three band counts below have to be able to say "untouched",
		 * and a region the kernel console paints into cannot say that.
		 *
		 * PREDICTION
		 *
		 *   bg          409,920 fragments, ~21,600 us
		 *   each frame  2 x 1,320 = 2,640 fragments, two submissions,
		 *               ~560 us (the animation's 281 us per submission)
		 *   every frame the new rectangle is exactly 1,320 white, the
		 *               old one is 0, and the only white pixels in rows
		 *               100..299 are the block
		 *   after       rows 0..99 and 300..340 are still 0 white
		 *
		 *   COMPOSED  all of the above. The screen is a canvas: a frame
		 *             costs two small draws and leaves the rest alone.
		 *   SMEARED   the old rectangle is not 0 -- the erase did not
		 *             happen and the block leaves a trail.
		 *   SPILLED   white outside the block's own rectangle. The quad
		 *             is not the size the fill rule says it is.
		 *   STALLED   fences short.
		 */
		{
			const uint32_t fkDw = A306_D4_FRAME_FENCE_DW;
			const uint32_t vbBase = gOP2C3VbPhys;
			/*
			 * b455 -- 64, not 128, and that is safe because the
			 * base is ALIGNED. b453's fault was a quad straddling
			 * a line: base 1,300 put quad k at [1,300, 1,348),
			 * which spans [1,280,1,344) and [1,344,1,408), and
			 * quad k+1 then began inside that same line at 1,364.
			 * At an aligned base with stride 64 a 48-byte quad
			 * starts on a line boundary and ends inside the same
			 * line, so no two quads ever share one. b439's
			 * animation has used exactly this all along.
			 *
			 * The page is no longer the constraint. b467 moved
			 * this block to A306_D4_VB_SUSTAIN_BASE (4,096) in an
			 * eight-page arena, because a sustained run needs one
			 * cache line per quad and 48 frames x 3 blocks x 2
			 * submissions is 288 of them -- 18,432 bytes. The
			 * four-frame budget was 25 quads in 1,280..2,880.
			 */
			const uint32_t vboBase = A306_D4_VB_SUSTAIN_BASE;
			const uint32_t vboStep = 64U;
			const uint32_t bw = 30U, bh = 44U;
			/*
			 * b469 -- THE STEP IS NOW SHORTER THAN THE BLOCK.
			 *
			 * Twenty against a thirty-wide block, so every
			 * move overlaps by ten columns. That is the whole
			 * point: at forty the old and new rectangles are
			 * disjoint, which makes "the old rectangle must
			 * be empty" true by construction and leaves the
			 * damage model untested. A real compositor moves
			 * things by less than their width most of the
			 * time, and that is when the two rectangles
			 * interact.
			 *
			 * It also makes the ORDER of the two submissions
			 * observable for the first time. Erase-then-draw
			 * is correct; draw-then-erase would wipe ten
			 * columns of the block that was just placed, and
			 * only an overlapping move can show it.
			 */
			const uint32_t step = 20U;
			const uint32_t frames = A306_D4_SUSTAIN_FRAMES;
			const uint32_t blocks = 3U;
			const uint32_t xFirst = 40U;
			const uint32_t yFirst = 120U, yStep = 80U;
			/*
			 * b467 -- the blocks stay on the panel for the whole
			 * run. At four frames the old arithmetic never left
			 * x = 270; at forty-eight it would reach 2,000 and
			 * the last thirty-five frames would draw off-screen,
			 * which is a bug that looks exactly like success.
			 * `span` is the room a block has to move in, and the
			 * phase wraps inside it.
			 */
			const uint32_t span = A306_PANEL_W - bw - xFirst;
			const uint32_t bwF = bw * bh;
			const uint32_t sample = A306_D4_SUSTAIN_SAMPLE;
			const uint32_t countsPerFrame = blocks * 2U;
			uint32_t k = 0U, bgF = 0U, bgU = 0U, bgL = 0U;
			uint32_t i2, b2, ok = 0U, bad = 0U, trail = 0U;
			uint32_t nCounted = 0U, nRaw = 0U;
			uint32_t sumCounted = 0U, sumRaw = 0U;
			uint32_t nDisj = 0U, nOver = 0U, nTele = 0U;
			uint32_t fragBad = 0U, subTotal = 0U;
			struct op2_c3_rate fr, frRaw;

			op2_c3_rate_init(&fr);
			op2_c3_rate_init(&frRaw);
			gOP2C3Wraps = 0U;

			IOLog("OP2 GPU8916 C3Y: b476 loop: background once, "
			    "then %u frames of %u blocks of %ux%u stepping "
			    "%u right, phase wrapped inside %u. Predicted "
			    "409920, then ONE submission a frame of %u "
			    "rectangles, %u quads from %u to %u in a "
			    "%u-byte arena.\n", frames,
			    blocks, bw, bh, step, span, blocks * 2U,
			    1U + frames * blocks * 2U, vboBase,
			    vboBase + (frames * blocks * 2U) * vboStep,
			    (unsigned)A306_D4_VB_ALLOC);
			/*
			 * b469 -- the sample rate on its own line, under
			 * a name that cannot be confused with `samples
			 * written` one line further down the log.
			 *
			 * b468 appended it to the banner above and the
			 * sentence was cut mid-word: "Panel counts on 1
			 * frame in 8, s". IOLog truncates around 290
			 * characters and the banner was already 272. The
			 * numbers survived in `raw:` and `cost:`, so
			 * nothing was unmeasurable -- but a banner that
			 * ends inside a word reads as corruption, and the
			 * b440 lesson is that a pre-registration which
			 * does not fit the log is not one.
			 */
			IOLog("OP2 GPU8916 C3Y: b476 cadence: panel counts "
			    "on 1 frame in %u, %u of %u frames timed "
			    "without the instrument\n", sample,
			    frames - (frames / sample) - 1U, frames);

			bgL = op2_c3_panel_rect(fGPU, st32, ring, statusPhys,
			    vbBase, vboBase + (k++ * vboStep),
			    0.0f, 0.0f, (float)A306_PANEL_W,
			    (float)A306_PANEL_H, 128U, fkDw,
			    A306_D4_FRAME_FENCE_V + 300U, &bgF, &bgU);
			IOLog("OP2 GPU8916 C3Y: b476 background: fences %u/4 "
			    "frag %u in %u us\n", bgL, bgF, bgU);

			for (i2 = 0U; i2 < frames; i2++) {
				uint64_t t0, t1;
				uint32_t frameOk = 1U;
				/*
				 * b468 -- count on one frame in `sample`,
				 * and always on the last, because the
				 * end-state scan below is only a
				 * meaningful cross-check if the final
				 * frame's own rectangles were verified.
				 */
				const uint32_t doCount =
				    ((i2 % sample) == 0U ||
				    (i2 + 1U) == frames) ? 1U : 0U;
				struct op2_c3_rect rc[16];
				uint32_t oldXs[16], newXs[16];
				uint32_t nRects = 0U, lBatch = 0U;
				uint32_t fBatch = 0U, uBatch = 0U;

				/*
				 * b471 -- ONE SUBMISSION A FRAME.
				 *
				 * b470 measured the round trip at 144 us
				 * and a frame is six of them, so 864 of
				 * 1,737 us was the CPU waiting for a GPU
				 * that had already been told everything it
				 * needed. The reference submits per
				 * COMMAND BUFFER; this now does too.
				 *
				 * Two passes build the list and one
				 * submission runs it. The order is
				 * preserved exactly -- all three erases,
				 * then all three draws -- so the
				 * erase-then-draw property b469 made
				 * observable still holds inside the batch.
				 */
				t0 = mach_absolute_time();
				for (b2 = 0U; b2 < blocks; b2++) {
					const uint32_t y = yFirst + b2 * yStep;
					const uint32_t ph = (b2 * step +
					    i2 * step) % span;
					const uint32_t oldX = xFirst + ph;
					const uint32_t newX = xFirst +
					    ((ph + step) % span);

					oldXs[b2] = oldX;
					newXs[b2] = newX;

					/*
					 * b469 -- CLASSIFY THE MOVE. Cheap,
					 * no memory reads, and it runs on
					 * every frame so the log can say
					 * which damage cases were actually
					 * exercised. A verdict that asserts
					 * "no trails" over a run where only
					 * one case occurred is asserting
					 * something about one case.
					 */
					if (newX < oldX) {
						nTele++;
					} else if ((newX - oldX) < bw) {
						nOver++;
					} else {
						nDisj++;
					}

					rc[nRects].x0 = (float)oldX;
					rc[nRects].y0 = (float)y;
					rc[nRects].x1 = (float)(oldX + bw);
					rc[nRects].y1 = (float)(y + bh);
					rc[nRects].constOff = 128U;
					nRects++;
				}

				/*
				 * Pass two: the draws. Every erase is
				 * already in the list, so no block can be
				 * drawn and then erased by another
				 * block's erase -- which is the property
				 * b469 made observable and the one thing
				 * a single submission could silently
				 * break.
				 */
				for (b2 = 0U; b2 < blocks; b2++) {
					const uint32_t y = yFirst + b2 * yStep;
					const uint32_t newX = newXs[b2];

					rc[nRects].x0 = (float)newX;
					rc[nRects].y0 = (float)y;
					rc[nRects].x1 = (float)(newX + bw);
					rc[nRects].y1 = (float)(y + bh);
					rc[nRects].constOff = 0U;
					nRects++;
				}

				lBatch = op2_c3_panel_rects(fGPU, st32, ring,
				    statusPhys, vbBase,
				    vboBase + (k * vboStep), vboStep,
				    rc, nRects, fkDw, &fBatch, &uBatch);
				k += nRects;
				subTotal += uBatch;

				if (lBatch != A306_D3_FENCES) {
					frameOk = 0U;
				}
				/*
				 * The fragment total is a diagnostic, not
				 * a verdict. b470 found the sample counter
				 * bleeding across short submissions
				 * because it is read at the start of a
				 * call and the fence does not wait for it;
				 * here it is read once at the end of a
				 * drained batch, so it should be exact --
				 * and if it is not, that is worth knowing
				 * without failing a frame whose pixels are
				 * provably right.
				 */
				if (fBatch != nRects * bwF) {
					fragBad++;
				}

				/*
				 * The verification, now AFTER the frame
				 * instead of between two draws. Same
				 * assertion: the new rectangle is full,
				 * and the rectangle the block vacated --
				 * old minus new -- is empty.
				 *
				 * b468 -- the defaults are the pass
				 * values. An uncounted frame cannot fail
				 * the pixel half of the test because it
				 * did not run it. Anything else would be a
				 * verdict asserting a number the log never
				 * measured.
				 */
				for (b2 = 0U; b2 < blocks; b2++) {
					const uint32_t y = yFirst + b2 * yStep;
					const uint32_t oldX = oldXs[b2];
					const uint32_t newX = newXs[b2];
					uint32_t cnt, dmgWhite, dmgW;

					cnt = bwF;
					dmgWhite = 0U;
					dmgW = 0U;
					if (doCount != 0U) {
						cnt = op2_c3_panel_count_rect(
						    panel, A306_PANEL_W, y,
						    y + bh - 1U, newX,
						    newX + bw - 1U,
						    A306_PANEL_DW,
						    A306_PANEL_FILL);
						/*
						 * b469 -- THE DAMAGE IS
						 * `old \ new`, NOT `old`.
						 *
						 * The new rectangle
						 * covers ten columns of
						 * the old one at step 20
						 * against a 30-wide
						 * block, and those ten
						 * are erased and then
						 * redrawn. Testing the
						 * whole old rectangle
						 * would read them as a
						 * trail and fail a frame
						 * that behaved
						 * correctly.
						 *
						 * The set difference of
						 * two equal-width
						 * intervals is at most
						 * two strips: count both,
						 * require zero. With
						 * step < bw the right
						 * strip is empty; on a
						 * phase wrap the left is
						 * empty and the whole old
						 * rectangle is vacated.
						 */
						if (oldX < newX) {
							const uint32_t e =
							    (newX < oldX + bw) ?
							    newX : (oldX + bw);

							dmgW += e - oldX;
							dmgWhite +=
							    op2_c3_panel_count_rect(
							    panel, A306_PANEL_W, y,
							    y + bh - 1U, oldX,
							    e - 1U, A306_PANEL_DW,
							    A306_PANEL_FILL);
						}
						if (newX + bw < oldX + bw) {
							const uint32_t s2 =
							    (newX + bw > oldX) ?
							    (newX + bw) : oldX;

							dmgW += (oldX + bw) - s2;
							dmgWhite +=
							    op2_c3_panel_count_rect(
							    panel, A306_PANEL_W, y,
							    y + bh - 1U, s2,
							    oldX + bw - 1U,
							    A306_PANEL_DW,
							    A306_PANEL_FILL);
						}
					}

					if (cnt != bwF || dmgWhite != 0U) {
						frameOk = 0U;
						if (dmgWhite != 0U) {
							trail++;
						}
						IOLog("OP2 GPU8916 C3Y: "
						    "b476 frame %u block %u: "
						    "white %u of %u at x=%u "
						    "y=%u, damage %u white of "
						    "%u at x=%u..%u, "
						    "counted %u\n",
						    i2, b2, cnt, bwF, newX, y,
						    dmgWhite, dmgW, oldX,
						    oldX + bw, doCount);
					}
				}
				t1 = mach_absolute_time();
				op2_c3_rate_add(&fr, (uint32_t)(t1 - t0));
				if (doCount != 0U) {
					nCounted++;
					sumCounted += (uint32_t)(t1 - t0);
				} else {
					nRaw++;
					sumRaw += (uint32_t)(t1 - t0);
					op2_c3_rate_add(&frRaw,
					    (uint32_t)(t1 - t0));
				}
				if (frameOk != 0U) {
					ok++;
				} else {
					bad++;
				}
			}

			/*
			 * b456 -- the wrap report, outside every timing. The
			 * line names the first wrap's three numbers and the
			 * cost of the last one, so a boot with a single wrap
			 * reads exactly like b455's line plus the time.
			 *
			 * b457 -- and the pad's first dword. 646 zeros and one
			 * NOP covering 646 dwords are indistinguishable in
			 * every other number this boot prints, so without the
			 * header the timing would be evidence for a mechanism
			 * the log never showed.
			 */
			if (gOP2C3Wraps != 0U) {
				IOLog("OP2 GPU8916 C3Y: b476 room: %u wrap%s, "
				    "first at %u pad %u rptr %u, last took "
				    "%u us, pad hdr %08x\n", gOP2C3Wraps,
				    (gOP2C3Wraps == 1U) ? "" : "s",
				    gOP2C3WrapAt, gOP2C3WrapPad,
				    gOP2C3WrapRptr, gOP2C3WrapUs,
				    gOP2C3WrapHdr);
			}

			{
				uint32_t atNew = 0U, atOld = 0U;
				const uint32_t band = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 100U, 339U, 0U,
				    A306_PANEL_W - 1U, A306_PANEL_DW,
				    A306_PANEL_FILL);
				const uint32_t above = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 0U, 99U, 0U,
				    A306_PANEL_W - 1U, A306_PANEL_DW,
				    A306_PANEL_FILL);
				const uint32_t below = op2_c3_panel_count_rect(
				    panel, A306_PANEL_W, 340U, 359U, 0U,
				    A306_PANEL_W - 1U, A306_PANEL_DW,
				    A306_PANEL_FILL);

				for (b2 = 0U; b2 < blocks; b2++) {
					const uint32_t y = yFirst + b2 * yStep;
					/*
					 * b467 -- the same wrap the loop
					 * used, evaluated once more: the
					 * last frame drew at phase
					 * (b*step + frames*step) % span.
					 */
					const uint32_t finX = xFirst +
					    ((b2 * step + frames * step) %
					    span);

					atNew += op2_c3_panel_count_rect(panel,
					    A306_PANEL_W, y, y + bh - 1U,
					    finX, finX + bw - 1U,
					    A306_PANEL_DW, A306_PANEL_FILL);
					atOld += op2_c3_panel_count_rect(panel,
					    A306_PANEL_W, y, y + bh - 1U,
					    xFirst + b2 * step,
					    xFirst + b2 * step + bw - 1U,
					    A306_PANEL_DW, A306_PANEL_FILL);
				}

				IOLog("OP2 GPU8916 C3Y: b476 rate: %u frames, "
				    "avg %u us, min %u, max %u; %u of %u "
				    "clean, %u trails, %u wraps\n", fr.n,
				    (fr.n != 0U) ? op2_c3_ticks_to_us(fr.sum /
				    fr.n) : 0U,
				    (fr.n != 0U) ? op2_c3_ticks_to_us(fr.min) :
				    0U,
				    (fr.n != 0U) ? op2_c3_ticks_to_us(fr.max) :
				    0U, ok, frames, trail, gOP2C3Wraps);
				/*
				 * b468 -- THE LOOP WITHOUT THE INSTRUMENT.
				 *
				 * This is the number the project has
				 * been quoting the wrong way round. b467
				 * said 2,548 us a frame and called the
				 * GPU part 1,704 us by subtracting a
				 * figure measured in a different block.
				 * Here the same loop, in the same boot,
				 * on the same pixels, is timed with the
				 * counts removed: whatever this line
				 * says is what a frame costs when nothing
				 * is verifying it.
				 *
				 * The fps is computed from these frames
				 * only, so it is the rate the loop would
				 * hold if it did no checking at all --
				 * not a projection, an observation.
				 */
				{
					const uint32_t rawUs =
					    (nRaw != 0U) ?
					    op2_c3_ticks_to_us(sumRaw / nRaw) :
					    0U;
					const uint32_t rawFps = (rawUs != 0U) ?
					    (uint32_t)(((uint64_t)nRaw *
					    1000000ULL) /
					    op2_c3_ticks_to_us(sumRaw)) : 0U;

					IOLog("OP2 GPU8916 C3Y: b476 raw: "
					    "%u of %u frames uncounted, "
					    "avg %u us, min %u, max %u, "
					    "%u fps\n", nRaw, frames, rawUs,
					    (frRaw.n != 0U) ?
					    op2_c3_ticks_to_us(frRaw.min) : 0U,
					    (frRaw.n != 0U) ?
					    op2_c3_ticks_to_us(frRaw.max) : 0U,
					    rawFps);
				}
				/*
				 * b468 -- and the instrument, as a
				 * difference rather than a subtraction.
				 *
				 * Both halves are timed inside the same
				 * loop over the same work, so
				 * (counted frame - uncounted frame) is
				 * the cost of `countsPerFrame` panel
				 * counts with nothing else in it. If
				 * b467's 137 us a count was right, this
				 * divides to 137; if the counts were
				 * cheap and the frame was slow for
				 * another reason, this is the boot that
				 * says so.
				 */
				{
					uint32_t perCountUs = 0U;
					uint32_t frameDelta = 0U;

					if (nCounted != 0U && nRaw != 0U) {
						const uint32_t cTicks =
						    sumCounted / nCounted;
						const uint32_t rTicks =
						    sumRaw / nRaw;

						if (cTicks > rTicks) {
							frameDelta =
							    op2_c3_ticks_to_us(
							    cTicks - rTicks);
						}
						perCountUs = op2_c3_ticks_to_us(
						    (cTicks > rTicks) ?
						    ((cTicks - rTicks) /
						    countsPerFrame) : 0U);
					}
					IOLog("OP2 GPU8916 C3Y: b476 cost: "
					    "%u counted frames paid %u us "
					    "more than %u uncounted, %u us "
					    "a count over %u counts\n",
					    nCounted, frameDelta, nRaw,
					    perCountUs, countsPerFrame);
				}
				/*
				 * b467 -- SUSTAINED, as one number. The
				 * per-frame average is the number the rest of
				 * the project quotes, but a loop is only a loop
				 * if it can be run for a while, and the run's
				 * own total is the honest denominator: it
				 * includes the frames that were slow.
				 */
				{
					const uint32_t tot =
					    op2_c3_ticks_to_us(fr.sum);
					const uint32_t fps = (tot != 0U) ?
					    (uint32_t)(((uint64_t)frames *
					    1000000ULL) / tot) : 0U;

					IOLog("OP2 GPU8916 C3Y: b476 "
					    "sustain: %u frames in %u us, "
					    "%u fps held, %u submissions, "
					    "%u quads, %u wraps\n",
					    frames, tot, fps, frames,
					    1U + frames * blocks * 2U,
					    gOP2C3Wraps);
				}
				IOLog("OP2 GPU8916 C3Y: b476 compose: blocks %u "
				    "of %u, first slots %u, band %u of %u, "
				    "above %u, below %u\n", atNew,
				    blocks * bwF, atOld, band, blocks * bwF,
				    above, below);
				/*
				 * b471 -- the batching claim, as numbers.
				 * `subTotal` is the time inside
				 * sysmem_run summed over the frames, so
				 * it is the submit-and-wait half of the
				 * frame and directly comparable with
				 * b470's 6 x 289 us.
				 *
				 * b472 -- and the fence base is printed
				 * with it, because b471's 51 us a batch
				 * was a stale fence and no reader could
				 * have told from the line. A base that
				 * repeats is a number that means nothing.
				 */
				IOLog("OP2 GPU8916 C3Y: b476 batch: %u "
				    "batches in %u frames, %u us a "
				    "batch, last fence base 0x%08x "
				    "target 0x%08x, %u of %u frames did "
				    "not total %u fragments\n",
				    gOP2C3Batches, frames,
				    (fr.n != 0U) ?
				    op2_c3_ticks_to_us(subTotal / fr.n) : 0U,
				    gOP2C3FenceBase, gOP2C3FenceTgt,
				    fragBad, frames, blocks * 2U * bwF);
				/*
				 * b472 -- is the batch number a GPU
				 * number at all? The fill ladder's 52 us
				 * per 1,000 fragments and 143 us per
				 * submission put a floor under a
				 * six-rectangle batch, and a batch
				 * shorter than that floor did not wait
				 * for the pipe. This is the instrument
				 * checking itself, and it is the one
				 * line in the boot whose answer does not
				 * depend on the drain.
				 */
				{
					const uint32_t floorUs =
					    (blocks * 2U * bwF * 52U) / 1000U +
					    143U;
					const uint32_t avgUs =
					    (fr.n != 0U) ?
					    op2_c3_ticks_to_us(subTotal /
					    fr.n) : 0U;

					IOLog("OP2 GPU8916 C3Y: b476 "
					    "drain: %u us a batch against "
					    "a %u us floor from the fill "
					    "ladder -- %s\n", avgUs,
					    floorUs,
					    (avgUs * 4U >= floorUs * 3U) ?
					    "the fence is live, so this is "
					    "the GPU's own time" :
					    "THE FENCE IS STILL STALE and "
					    "this batch number is not a "
					    "measurement");
				}
				/*
				 * b469 -- which damage cases the run
				 * actually exercised. "0 trails" over a run
				 * where every move was disjoint says nothing
				 * about overlapping moves; this line is the
				 * denominator for the verdict below, and the
				 * verdict refuses to pass without both of the
				 * cases this boot exists to test.
				 */
				IOLog("OP2 GPU8916 C3Y: b476 damage: %u "
				    "disjoint, %u overlapping, %u teleport "
				    "moves, step %u against a %u-wide "
				    "block\n", nDisj, nOver, nTele, step, bw);

				if (bgL != A306_D3_FENCES || bgF !=
				    A306_PANEL_DW) {
					IOLog("OP2 GPU8916 C3Y: b476 NO "
					    "BACKGROUND -- fences %u/4, %u of "
					    "%u fragments. Nothing below is a "
					    "compositor test.\n", bgL, bgF,
					    A306_PANEL_DW);
				} else if (trail != 0U) {
					/*
					 * b467 -- the failure this boot
					 * was built to name. A block that
					 * stops erasing leaves a trail,
					 * and a trail costs LESS work: the
					 * frame gets faster and every
					 * other number stays correct. So
					 * it must be its own verdict, not
					 * a line inside "frames failed".
					 */
					IOLog("OP2 GPU8916 C3Y: b476 "
					    "TRAILED -- %u vacated "
					    "rectangles still white across "
					    "the %u sampled frames. The "
					    "erase did not land, and the "
					    "frame time improved because "
					    "of it.\n", trail, nCounted);
				} else if (ok != frames) {
					IOLog("OP2 GPU8916 C3Y: b476 FRAMES "
					    "FAILED -- %u of %u clean, %u "
					    "trails, see the per-frame "
					    "lines. Fences 4/4 with a short "
					    "rectangle is the per-address "
					    "fetch cache: a quad was drawn "
					    "from a line that already held "
					    "something else.\n", ok, frames,
					    trail);
				} else if (atOld != 0U) {
					IOLog("OP2 GPU8916 C3Y: b476 SMEARED "
					    "-- the first slots still have %u "
					    "white dwords. The erase did not "
					    "land.\n", atOld);
				} else if (band != blocks * bwF || above != 0U ||
				    below != 0U) {
					IOLog("OP2 GPU8916 C3Y: b476 SPILLED "
					    "-- band %u of %u, above %u, below "
					    "%u. White outside the blocks' own "
					    "rectangles.\n", band,
					    blocks * bwF, above, below);
				} else if (gOP2C3Wraps == 0U) {
					/*
					 * b467 -- this used to be the
					 * good news. At 48 frames x 828
					 * dwords the run crosses a
					 * 16,384-dword ring twice, so no
					 * wrap means the run was shorter
					 * than it says it was.
					 */
					IOLog("OP2 GPU8916 C3Y: b476 NOT "
					    "LONG ENOUGH -- %u frames of %u "
					    "blocks and the ring never "
					    "wrapped. At 828 dwords a frame "
					    "a 16,384-dword ring must wrap "
					    "twice, so the run did not do "
					    "the work it claims.\n", frames,
					    blocks);
				} else if (nOver == 0U || nTele == 0U) {
					/*
					 * b469 -- the verdict that stops
					 * a green run from meaning
					 * nothing. If every move was
					 * disjoint, the damage test was
					 * b467's test and the overlap
					 * case -- the one this boot
					 * exists for -- never ran. A
					 * case count of zero is not a
					 * pass, it is an unexercised
					 * field.
					 */
					IOLog("OP2 GPU8916 C3Y: b476 "
					    "UNEXERCISED -- %u overlapping "
					    "and %u teleport moves of %u. "
					    "The damage model this boot "
					    "exists to test did not run, so "
					    "a clean result says nothing "
					    "about it.\n", nOver, nTele,
					    frames * blocks);
				} else {
					/*
					 * b468 -- "0 trails" now names
					 * the denominator. The trail
					 * assertion ran on the sampled
					 * frames only, so a verdict that
					 * said "0 trails" without saying
					 * over how many would assert a
					 * measurement that did not
					 * happen -- the b440 WRAPPED
					 * mistake, one boot from being
					 * repeated.
					 */
					IOLog("OP2 GPU8916 C3Y: b476 "
					    "SUSTAINED -- %u frames of %u "
					    "blocks, %u of %u clean, %u "
					    "trails in %u of %u sampled, %u "
					    "wraps; damage old-minus-new "
					    "over %u overlapping and %u "
					    "teleport moves of %u, the "
					    "overlap erased then "
					    "redrawn.\n",
					    fr.n, blocks, ok, frames, trail,
					    nCounted, frames, gOP2C3Wraps,
					    nOver, nTele, frames * blocks);
				}
			}

			/*
			 * b470 -- WHAT A SUBMISSION COSTS.
			 *
			 * OP2GPU.cpp's submitIndirectBuffer is ONE
			 * submission per command buffer: an arbitrary
			 * number of draws, a single CP_WAIT_FOR_IDLE, a
			 * single fence -- and submitPacket does not halt
			 * the ME or poll at all. The wait happens once,
			 * later, in waitForFence.
			 *
			 * op2_c3_panel_rect submits per DRAW. Six
			 * rectangles are six ME enables, six WPTR writes
			 * and six polls, and each poll waits for the GPU
			 * to finish that rectangle before the next one
			 * starts. The frame is SERIALISED, and the frame
			 * model has been quoting the serialisation as GPU
			 * work.
			 *
			 * So measure it, at CONSTANT FRAGMENTS so the only
			 * variable is the submission count: 1,320
			 * fragments as 1, 2, 4 and 11 submissions. Same
			 * pixels, same fill, four different round-trip
			 * counts.
			 *
			 *   cost(N) = N x S + 0.0524 x 1320 = N x S + 69
			 *     S = 220 -> 289, 509, 949, 2489
			 *     S = 144 -> 213, 357, 645, 1653
			 *
			 * The slope is what the batching work is worth.
			 * The intercept says whether the fill model's own
			 * 144 us is a submission cost or a fill ramp.
			 *
			 * `ensure_room` is called BEFORE each point, not
			 * inside it, so a ring wrap lands between the
			 * measurements instead of inside one and adding
			 * its ~215 us to a point.
			 */
			{
				static const uint32_t lN[4] = { 1U, 2U, 4U, 11U };
				static const uint32_t lH[4] = { 44U, 22U, 11U, 4U };
				uint32_t lUs[4], lW[4];
				uint32_t li, lj;

				for (li = 0U; li < 4U; li++) {
					uint32_t tot = 0U, fr2 = 0U, pad = 0U;
					const uint32_t w0 = gOP2C3Wraps;

					(void)op2_c3_ensure_room(fGPU, ring,
					    lN[li] * 900U + 256U, &pad);

					for (lj = 0U; lj < lN[li]; lj++) {
						uint32_t f = 0U, u = 0U;

						(void)op2_c3_panel_rect(
						    fGPU, st32, ring, statusPhys,
						    vbBase,
						    vboBase + (lj * vboStep),
						    0.0f,
						    (float)(lj * lH[li]),
						    30.0f,
						    (float)((lj + 1U) * lH[li]),
						    0U, fkDw,
						    A306_D4_FRAME_FENCE_V +
						    900U + (li * 16U) + lj,
						    &f, &u);
						fr2 += f;
						tot += u;
					}
					lUs[li] = tot;
					lW[li] = gOP2C3Wraps - w0;
					IOLog("OP2 GPU8916 C3Y: b476 "
					    "ladder %u: %u submissions, "
					    "%u fragments, %u us, %u "
					    "wraps\n", li, lN[li], fr2,
					    tot, lW[li]);
				}

				{
					uint32_t slope = 0U, fixed = 0U;
					uint32_t bi = 0U, bj = 0U, span2 = 0U;

					for (li = 0U; li < 4U; li++) {
						for (lj = li + 1U; lj < 4U;
						    lj++) {
							const uint32_t d =
							    lN[lj] - lN[li];

							if (lW[li] != 0U ||
							    lW[lj] != 0U) {
								continue;
							}
							if (d > span2 &&
							    lUs[lj] > lUs[li]) {
								span2 = d;
								bi = li;
								bj = lj;
							}
						}
					}
					if (span2 != 0U) {
						slope = (lUs[bj] -
						    lUs[bi]) / span2;
						if (lUs[bi] > slope *
						    lN[bi]) {
							fixed = lUs[bi] -
							    slope * lN[bi];
						}
					}
					IOLog("OP2 GPU8916 C3Y: b476 "
					    "submit: %u us per submission "
					    "from %u and %u, %u us left "
					    "for 1320 fragments, batching "
					    "six into one saves %u us a "
					    "frame\n", slope, lN[bi],
					    lN[bj], fixed,
					    (slope > 0U) ? (5U * slope) :
					    0U);
				}
			}
		}
#endif /* A306_D4_COMPOSE */

		/*
		 * b424's rule, still in force for everything BELOW this point:
		 * the ladder and the wide draw would be a further submission,
		 * and this boot has now spent its second one deliberately. The
		 * return here is what keeps a third from happening by accident.
		 */
		return true;
	}
#endif /* A306_D4_PANEL_TGT */

	/*
	 * b350 -- the drain probe, and the one register b349 said to look at.
	 *
	 * b349 established the instrument: a second draw is a pipe-drain probe.
	 * If its F2 lands, the first draw drained; if it blocks, the first draw
	 * is still in the pipe. Two boots agreed, and the vertex count was
	 * swapped between them without changing the outcome -- so what blocks
	 * is the second draw, always, and `fences 4/4` means "accepted and
	 * never retired" rather than "finished".
	 *
	 * b350 applies that instrument to the one defect static comparison
	 * found: SP_VS_CTRL_REG1.INITIALOUTSTANDING was 0 while
	 * VFD_CONTROL_0.TOTALATTRTOVS said 1. The vertex fetch had an input
	 * component to deliver and the shader processor had no outstanding
	 * input slot to deliver it into. See A306_VS_TOTAL_IN.
	 *
	 * Both runs are one vertex and carry the same state; the only thing
	 * that changed from b349 is that register. Run 0 is the draw, run 1 is
	 * the probe.
	 *
	 *   run 1 lands 4/4   the pipe drained draw 0. The hang was the input
	 *                     handshake, the vertex path is alive, and the next
	 *                     question is why no fragment reaches the RB --
	 *                     a much smaller question, asked with a working
	 *                     pipe for the first time.
	 *   run 1 stops at F2  the input handshake was not it. The probe then
	 *                     reports the same 2/4 as b349, and the witness
	 *                     sample below says whether the CP's busy bits are
	 *                     the only thing that moved.
	 *
	 * Fence bands 64..67 and 68..71, inside the 96 dwords the status page
	 * pre-fills and clear of every other band this file uses.
	 */
	/*
	 * b367 -- which packet of a mid-ring submission actually executes?
	 *
	 * b366 wrote CP_SCRATCH_REG0 as the *first* packet of a submission that
	 * began at dword 98 of a running ring, and read back 0 -- while the four
	 * packets behind it in the same stream all landed, the fences landed
	 * 4/4, and the CP reported idle. So the packet was fetched and not
	 * executed, or the write path to that register is broken only in this
	 * position, and b366 cannot tell which.
	 *
	 * The same register written from dword 0 of a fresh ring (C2, 0xc0ffee01)
	 * and from an indirect buffer (C3, 0xc3ffee03) both land. The address is
	 * right, the encoding is right, and the CPU read is right. The only
	 * variable left is position -- and this file already has the mechanism
	 * written down in op2_gpu_ring_append's b313 note: after a fetch restart
	 * the first packet can be consumed without executing. That is exactly
	 * why every stream here is built primer-first.
	 *
	 * Shape: two scratch writes, back to back, into two DIFFERENT registers,
	 * and then read both. Only one write per register, so nothing is
	 * overwritten and each readback names exactly one packet:
	 *
	 *   pass 0   packet 0 -> REG1 = 0xdead0001
	 *            packet 1 -> REG0 = 0xa5a50002
	 *   pass 1   packet 0 -> REG0 = 0xbeef0001
	 *            packet 1 -> REG1 = 0xcafe0002      (positions exchanged)
	 *
	 * Pass 1 is the reason this is two submissions and not one: REG0 still
	 * holds 0xa5a50002 from pass 0, so if pass 1's first packet is dropped
	 * REG0 reads 0xa5a50002 rather than 0xbeef0001, and a stale value is
	 * distinguishable from a fresh one. A single pass could not tell
	 * "dropped" from "never written".
	 *
	 * | reading                                  | meaning                                                              |
	 * |------------------------------------------|----------------------------------------------------------------------|
	 * | pass 0 REG1=0xdead0001, REG0=0xa5a50002  | both packets ran. The first-packet story is wrong; b366's scratch     |
	 * |                                          | failure has another cause and the control is broken some other way.   |
	 * | pass 0 REG1=0,          REG0=0xa5a50002  | the first packet of a mid-ring submission is not executed. b366's     |
	 * | pass 1 REG0=0xa5a50002, REG1=0xcafe0002  | control failure is explained, and the primer-first convention is what  |
	 * |                                          | has been silently protecting every other stream in this file.         |
	 * | both registers 0 in both passes           | scratch writes from a mid-ring stream never land at all, position     |
	 * |                                          | independent. Then b366's control was measuring the ring, not the 3D   |
	 * |                                          | block, and only its three 3D results stand.                           |
	 *
	 * Fence dwords 96..103, clear of every other band and inside the 128
	 * dwords of the status page that op2_flush_dcache covers.
	 */
	if (A306_RUN_B367) {
		static const uint32_t kReg0Dw = A3XX_CP_SCRATCH_REG0_DW;   /* 0x0578 */
		static const uint32_t kReg1Dw = 0x0579U;                   /* CP_SCRATCH_REG1 */
		uint32_t pre0, pre1;

		pre0 = op2_rd(fGPU, kReg0Dw * 4U);
		pre1 = op2_rd(fGPU, kReg1Dw * 4U);
		IOLog("OP2 GPU8916 C3Y: b367: does the first packet of a "
		    "mid-ring submission execute? two scratch writes, positions "
		    "exchanged between passes. pre: REG0=0x%08x REG1=0x%08x\n",
		    pre0, pre1);

		for (uint32_t pass = 0; pass < 2U; pass++) {
			uint32_t ticks[4];
			uint32_t fenceDw0 = 96U + pass * 4U;
			uint32_t fenceVal0 = A306_D4_BASE + 700U + pass * 4U;
			uint32_t firstReg = (pass == 0U) ? kReg1Dw : kReg0Dw;
			uint32_t firstVal = (pass == 0U) ? 0xdead0001U :
			    0xbeef0001U;
			uint32_t secondReg = (pass == 0U) ? kReg0Dw : kReg1Dw;
			uint32_t secondVal = (pass == 0U) ? 0xa5a50002U :
			    0xcafe0002U;
			uint32_t landed, w, start, rpBefore;
			uint32_t r0, r1;

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();

			start = op2_gpu_ring_append(fGPU, 8U * 16U, &rpBefore);
			if (start == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b367 pass %u: no room "
				    "in the ring - stopping\n", pass);
				break;
			}

			w = 0;
			w = op2_c3_type0(ring + start, w, firstReg,
			    &firstVal, 1);
			w = op2_c3_type0(ring + start, w, secondReg,
			    &secondVal, 1);
			ring[start + w++] = cp_type3_packet(
			    CP_WAIT_FOR_IDLE_OP, 1);
			ring[start + w++] = 0U;
			for (uint32_t i = 0; i < 4U; i++) {
				w = op2_c3_fence(ring + start, w, statusPhys,
				    fenceDw0 + i, fenceVal0 + i);
			}

			landed = op2_c3_timed_run(fGPU, st32, ring, start + w,
			    fenceDw0, fenceVal0, ticks);
			r0 = op2_rd(fGPU, kReg0Dw * 4U);
			r1 = op2_rd(fGPU, kReg1Dw * 4U);

			/*
			 * Verdict, spelled out. Pass 1's pkt0 is the one that
			 * matters: REG0 still holds pass 0's pkt1 value, so
			 * "0xa5a50002" means pass 1's first packet did not
			 * execute and "0xbeef0001" means it did. The second
			 * register says whether the packet behind it ran.
			 */
			{
				const char *v;
				uint32_t firstRead =
				    (firstReg == kReg0Dw) ? r0 : r1;
				uint32_t secondRead =
				    (secondReg == kReg0Dw) ? r0 : r1;

				if (landed != 4U) {
					v = "fences did not land - unreadable";
				} else if (firstRead == firstVal &&
				    secondRead == secondVal) {
					v = "pkt0 ran and pkt1 ran";
				} else if (firstRead != firstVal &&
				    secondRead == secondVal) {
					v = "PKT0 DID NOT RUN, pkt1 did";
				} else if (secondRead != secondVal) {
					v = "pkt1 did not run either - "
					    "scratch writes from this "
					    "position do not land at all";
				} else {
					v = "unexpected - neither value is "
					    "one this pass wrote";
				}
				IOLog("OP2 GPU8916 C3Y: b367 pass %u: fences "
				    "%u/4 rptr %u w=%u me=0x%08x\n", pass,
				    landed, rpBefore, w,
				    op2_rd(fGPU, AXXX_CP_ME_CNTL));
				IOLog("OP2 GPU8916 C3Y: b367 pass %u: pkt0 "
				    "-> REG0x%04x = 0x%08x   pkt1 -> "
				    "REG0x%04x = 0x%08x\n", pass, firstReg,
				    firstVal, secondReg, secondVal);
				IOLog("OP2 GPU8916 C3Y: b367 pass %u: read "
				    "REG0 (0x0578) = 0x%08x  REG1 (0x0579) "
				    "= 0x%08x  -> %s\n", pass, r0, r1, v);
			}
		}
	}

	if (A306_RUN_B366) {
		/*
		 * b366 -- do our writes to the 3D registers stick at all?
		 *
		 * Everything in this file assumes the GRAS/RB block is taking
		 * the configuration. That has never been checked. This project
		 * has read back CP_SCRATCH_REG0, CP_RB_RPTR, CP_ME_CNTL,
		 * RBBM_STATUS, GDSCR and the VBIF trio -- not one GRAS or RB
		 * register. So every register comparison here compares our
		 * *intent* with fd3's *intent*, and neither with what the
		 * silicon holds.
		 *
		 * Shape, decided by two existing rules:
		 *
		 *  - a CPU write to the pipe window (dword >= 0x2000) resets
		 *    the SoC, so the writes are CP type-0 packets from the
		 *    ring, exactly as the drawing stream already writes them;
		 *  - a probe must control itself, so CP_SCRATCH_REG0 (dword
		 *    0x0578, outside the window) is probed first and in the
		 *    same way. If the control holds and a 3D register does
		 *    not, the block is not accepting writes and that is the
		 *    answer. If nothing holds, the probe is wrong.
		 *
		 * Only the readback is a CPU read, and that is the one part
		 * with no precedent -- every register this project has ever
		 * read is outside 0x2000..0x2400. If the results are nonsense,
		 * suspect the read before the hardware. The control is read
		 * first for that reason, and each result is logged the moment
		 * it is taken, so a reset names its own culprit as the
		 * register after the last line printed.
		 *
		 * Two values per register with disjoint bits, so a readback
		 * that returns a stale or stuck value cannot pass both.
		 *
		 *   pass 0  probe A          pass 1  probe B
		 *   pass 2  restore the canonical values, unconditionally:
		 *           RB_MODE_CONTROL back to 0x8080 (GMEM_BYPASS |
		 *           MARB_CACHE_SPLIT), GRAS_SC_CONTROL to 0,
		 *           PC_PRIM_VTX_CNTL to 0x240, RB_MRT0.BUF_BASE to
		 *           tgtPhys. A probe must not leave the stream's state
		 *           changed for the next boot.
		 */
		static const uint32_t kOff[5] = {
			A3XX_CP_SCRATCH_REG0_DW,	/* 0x0578 control */
			0x20c0U,			/* RB_MODE_CONTROL */
			0x2072U,			/* GRAS_SC_CONTROL */
			0x21ecU,			/* PC_PRIM_VTX_CNTL */
			0x20c6U,			/* RB_MRT0.BUF_BASE */
		};
		/*
		 * b366 -- the values b366 used for GRAS_SC_CONTROL were
		 * worthless: 5 (0b0101) and 0xa (0b1010) set only bits 0..3,
		 * and every defined field of that register starts at bit 4
		 * (RENDER_MODE 4..7, MSAA_SAMPLES 8..11, RASTER_MODE 12..15),
		 * so both encode to all-zero and reading back 0 proved
		 * nothing. These values put a bit inside a real field:
		 *
		 *   A 0x00000010  RENDER_MODE = 1 = RB_TILING_PASS
		 *   B 0x00000100  RASTER_MODE = 1
		 *
		 * RB_MODE_CONTROL becomes a positive control that can fail:
		 * 0x8080 and 0x8081 differ in one bit, so a masked or stuck
		 * read cannot pass both.
		 */
		static const uint32_t kA[5] = {
			0xa5a50001U, 0x00008080U, 0x00000010U,
			0x00000240U, 0x12340000U,
		};
		static const uint32_t kB[5] = {
			0xa5a50002U, 0x00008081U, 0x00000100U,
			0x00000000U, 0x00001234U,
		};
		static const char *const kN[5] = {
			"CP_SCRATCH_REG0", "RB_MODE_CONTROL",
			"GRAS_SC_CONTROL", "PC_PRIM_VTX_CNTL",
			"RB_MRT0.BUF_BASE",
		};
		uint32_t ra[5], rb[5], restore[5];

		for (uint32_t i = 0; i < 5U; i++) {
			ra[i] = ~0U;
			rb[i] = ~0U;
		}
		restore[0] = kA[0];
		restore[1] = 0x00008080U;
		restore[2] = 0U;
		restore[3] = A306_D4_PRIMVTX_FD3;
		restore[4] = tgtBase;

		IOLog("OP2 GPU8916 C3Y: b366: do writes to the 3D registers "
		    "stick? writes go through the ring (a CPU write to >=0x2000 "
		    "resets the SoC); only the readback is a CPU read, which has "
		    "no precedent here. Control is CP_SCRATCH_REG0, outside the "
		    "pipe window. tgtPhys=0x%08x me_init=%u\n",
		    tgtBase, A306_RUN_ME_INIT);

		for (uint32_t pass = 0; pass < 3U; pass++) {
			const uint32_t *vals = (pass == 0U) ? kA :
			    (pass == 1U) ? kB : restore;
			uint32_t ticks[4];
			uint32_t fenceDw0 = 80U + pass * 4U;
			uint32_t fenceVal0 = A306_D4_BASE + 500U + pass * 4U;
			uint32_t landed, w, start, rpBefore;

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();

			start = op2_gpu_ring_append(fGPU, 8U * 16U, &rpBefore);
			if (start == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b366 pass %u: no room "
				    "in the ring - stopping\n", pass);
				break;
			}

			w = 0;
			for (uint32_t i = 0; i < 5U; i++) {
				w = op2_c3_type0(ring + start, w, kOff[i],
				    &vals[i], 1);
			}
			/* The writes must be committed before they are read. */
			ring[start + w++] = cp_type3_packet(
			    CP_WAIT_FOR_IDLE_OP, 1);
			ring[start + w++] = 0U;
			for (uint32_t i = 0; i < 4U; i++) {
				w = op2_c3_fence(ring + start, w, statusPhys,
				    fenceDw0 + i, fenceVal0 + i);
			}

			landed = op2_c3_timed_run(fGPU, st32, ring, start + w,
			    fenceDw0, fenceVal0, ticks);
			IOLog("OP2 GPU8916 C3Y: b366 pass %u (%s): fences "
			    "%u/4 rptr %u w=%u me=0x%08x\n", pass,
			    (pass == 0U) ? "probe A" :
			    (pass == 1U) ? "probe B" : "restore",
			    landed, rpBefore, w,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));

			if (pass == 2U) {
				break;
			}
			if (landed != 4U) {
				IOLog("OP2 GPU8916 C3Y: b366 pass %u: "
				    "fences %u/4 -- the writes were never "
				    "committed, so the readback would be "
				    "meaningless and is skipped\n",
				    pass, landed);
				break;
			}

			for (uint32_t i = 0; i < 5U; i++) {
				uint32_t v = op2_rd(fGPU, kOff[i] * 4U);

				if (pass == 0U) {
					ra[i] = v;
				} else {
					rb[i] = v;
				}
				IOLog("OP2 GPU8916 C3Y: b366 %s %s (0x%04x) "
				    "= 0x%08x wrote 0x%08x %s\n",
				    (pass == 0U) ? "A" : "B", kN[i], kOff[i],
				    v, vals[i], (v == vals[i]) ? "OK" : "NO");
			}
		}

		for (uint32_t i = 0; i < 5U; i++) {
			IOLog("OP2 GPU8916 C3Y: b366 verdict %s (0x%04x): "
			    "A 0x%08x/%s B 0x%08x/%s\n", kN[i], kOff[i],
			    ra[i], (ra[i] == kA[i]) ? "OK" : "NO",
			    rb[i], (rb[i] == kB[i]) ? "OK" : "NO");
		}
	}

	if (A306_RUN_B364) {
		/*
		 * b364 -- is the render target reachable by the GPU at all?
		 *
		 * Every fence this project has ever used writes into the
		 * *status page*. Not one has ever written into the render
		 * target. So "the GPU can write memory" is proved for exactly
		 * one 4 KiB buffer, and `changed 0` on the target has always
		 * been read as "the rasteriser produced nothing" -- which
		 * assumes the target's physical address is reachable and that
		 * the scan reads what the GPU wrote. Neither has been
		 * measured, and after b362 that assumption carries the whole
		 * conclusion: the vertex shader is not needed, the register
		 * set is mechanically complete against fd3, and the values
		 * match.
		 *
		 * b363 tried this with seven consecutive CP_MEM_WRITEs and
		 * wedged the ME after the CP had consumed all 21 dwords
		 * (`rptr 98->119`, `me=0x20000000`, `fences 0/4`, and the page
		 * draw behind it could not be submitted). That is b347/b348's
		 * mem-write burst, i.e. the boot measured a dead CP. So the
		 * probe is now ONE write, emitted by the stream itself between
		 * F1 and the flush, inside the same 144-dword mixed submission
		 * that b362 ran 4/4 twice.
		 *
		 *   run 0  probe dword 0 of the target
		 *   run 1  probe dword 16383, the last dword of the 64 KiB
		 *          window, so a write that lands at the wrong *end* of
		 *          the buffer is distinguishable from one that lands
		 *          nowhere
		 *
		 * Both runs draw fd3's rectlist as well, so each is a complete
		 * b362 run plus one dword: if the probe lands and the draw
		 * still does not, the two facts are from the same submission.
		 *
		 *   probe misses  THE TARGET IS NOT REACHABLE. Every
		 *                 `changed 0` since b319 is downstream of the
		 *                 buffer, not the pipe; re-allocate the target
		 *                 instead of touching another register.
		 *   probe lands   the buffer and the scan are honest and the
		 *                 RB specifically writes nothing. The fault is
		 *                 in the RB's write path; next instrument is
		 *                 RB_COPY (0x20ec).
		 *
		 * Both boots must agree.
		 */
		static const uint32_t kDw0[2] = { 64U, 68U };
		static const uint32_t kProbeDw[2] = { 0U,
		    A306_D4_WINDOW_DW - 1U };
		uint32_t hits, redAt, firstOff, firstVal;

		IOLog("OP2 GPU8916 C3Y: b364: is the TARGET reachable? one "
		    "CP_MEM_WRITE inside the proven 144-dword stream, at dw 0 "
		    "(run 0) and dw %u (run 1), value 0xdeadbe01. The first "
		    "time any fence has not gone to the status page. "
		    "tgtPhys=0x%08x me_init=%u\n",
		    A306_D4_WINDOW_DW - 1U, tgtBase, A306_RUN_ME_INIT);

		for (uint32_t r = 0; r < 2U; r++) {
			uint32_t ticks[4];
			uint32_t fenceDw0 = kDw0[r];
			uint32_t fenceVal0 = A306_D4_BASE + 400U + r * 4U;
			uint32_t landed, w, idle, start, rpBefore, rpAfter;

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();
			idle = op2_gpu_idle(fGPU, 100);

			for (uint32_t i = 0; i < A306_D4_WINDOW_DW; i++) {
				lad[i] = A306_TGT_PATTERN;
			}
			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();

			start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
			if (start == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b364 run %u: no room "
				    "in the ring - stopping\n", r);
				break;
			}

			gOP2C3TargetProbeDw = kProbeDw[r];
			w = op2_c3_sysmem_stream(ring + start, statusPhys,
			    1U, A306_D4_RECT_FD3, tgtBase, fenceDw0,
			    fenceVal0);
			gOP2C3TargetProbeDw = ~0U;

			landed = op2_c3_timed_run(fGPU, st32, ring, start + w,
			    fenceDw0, fenceVal0, ticks);
			rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);

			IOLog("OP2 GPU8916 C3Y: b364 run %u (probe dw %u): "
			    "fences %u/4 rptr %u->%u w=%u me=0x%08x\n",
			    r, kProbeDw[r], landed, rpBefore, rpAfter, w,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));

			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();
			op2_c3_sysmem_scan(lad, A306_D4_WINDOW_DW, &hits,
			    &redAt, &firstOff, &firstVal);
			IOLog("OP2 GPU8916 C3Y: b364 run %u target: changed %u "
			    "first %u=0x%08x | probe[%u]=0x%08x "
			    "(want 0xdeadbe01)\n", r, hits, firstOff,
			    firstVal, kProbeDw[r], lad[kProbeDw[r]]);
			if (hits != 0U && gOP2C3Y.firstPixel == ~0U) {
				gOP2C3Y.firstPixel = r;
			}
		}
	}

	if (A306_RUN_B362) {
		/*
		 * b362 -- take the vertex shader out of the experiment.
		 *
		 * b361 closed the last fragment-side register: GRAS_SC_CONTROL
		 * and the nine-register group are neutral on two agreeing
		 * boots. And the timing already says where the work stops --
		 * 65,536 points of 4092 px is 268 million fragments, which
		 * cannot cost the 131,229 ticks b357 measured (6.7 M ticks at
		 * any plausible fill rate, 51x the whole submission). The
		 * vertex shader runs once per vertex; nothing downstream of it
		 * ever fires.
		 *
		 * So the question is now narrow: is the position the VS
		 * produces never handed on, or can this pipe not produce a
		 * fragment at all? Every experiment so far has used the VS to
		 * place the vertex, so both readings predict `changed 0`
		 * identically and no boot could separate them.
		 *
		 * fd3 has a draw that needs no vertex shader, no constant
		 * file, no VFD fetch and no index buffer: the clear pass it
		 * uses to write memory (fd3_gmem.c:283-291), a CP_DRAW_INDX_2
		 * with DI_PT_RECTLIST and DI_SRC_SEL_IMMEDIATE whose rectangle
		 * is the two indices in the packet. See A306_DI_RECTLIST_IMM.
		 *
		 * Both runs carry identical state -- the full b361 set,
		 * including GRAS_SC_CONTROL and the nine -- and differ only in
		 * the rectangle:
		 *
		 *   run 0  fd3's exact clear: indices (2,1), VFD_INDEX_MAX 2,
		 *          window scissor TL(0,1) BR(0,1). Predicts dword 64.
		 *   run 1  the same mechanism scaled to the target: indices
		 *          (64,64), VFD_INDEX_MAX 64, full scissor. Predicts
		 *          dwords 0..4095.
		 *
		 * run 0 red    the fragment path from GRAS to memory is sound
		 *              and the fault is the VS/VPC position handoff --
		 *              a much smaller question than the one this file
		 *              has been asking since b319.
		 * run 1 red    same conclusion, reached without relying on my
		 *              reading of the immediate rectangle's units.
		 * both silent  nothing this driver can submit produces a
		 *              fragment, and the target/state is wrong in a way
		 *              no register comparison found. The next instrument
		 *              is then the RB's own copy engine, which writes
		 *              memory with no GRAS involvement at all.
		 *
		 * Both boots must agree before any of those is written down.
		 */
		static const uint32_t kDw0[2] = { 64U, 68U };
		uint32_t hits, redAt, firstOff, firstVal;

		IOLog("OP2 GPU8916 C3Y: b362: fd3's immediate-mode rectlist -- no "
		    "vertex shader, no constant file, no VFD fetch. run 0 is "
		    "fd3's exact clear (indices 2,1; scissor (0,1)-(0,1)), "
		    "run 1 scales it to the target (64,64; full scissor). "
		    "tgtPhys=0x%08x me_init=%u\n",
		    tgtBase, A306_RUN_ME_INIT);

		for (uint32_t r = 0; r < 2U; r++) {
			uint32_t ticks[4];
			uint32_t fenceDw0 = kDw0[r];
			uint32_t fenceVal0 = A306_D4_BASE + 400U + r * 4U;
			uint32_t landed, w, idle, start, rpBefore, rpAfter;
			uint32_t numIdx = (r == 0U) ? A306_D4_RECT_FD3 :
			    A306_D4_RECT_FULL;

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();
			idle = op2_gpu_idle(fGPU, 100);

			for (uint32_t i = 0; i < A306_D4_WINDOW_DW; i++) {
				lad[i] = A306_TGT_PATTERN;
			}
			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();

			start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
			if (start == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b362 run %u: no room "
				    "in the ring - stopping\n", r);
				break;
			}

			/*
			 * `step` is 1 + r for both runs, so the gate at
			 * `step >= 1` gives both the identical full state
			 * and the only variable left in this boot is the
			 * draw. The draw itself is chosen by `numIdx`, not
			 * by step -- see the note on A306_D4_RECT_FD3.
			 */
			w = op2_c3_sysmem_stream(ring + start, statusPhys,
			    1U + r, numIdx, tgtBase, fenceDw0, fenceVal0);

			landed = op2_c3_timed_run(fGPU, st32, ring, start + w,
			    fenceDw0, fenceVal0, ticks);
			rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);

			IOLog("OP2 GPU8916 C3Y: b362 run %u (%s): "
			    "fences %u/4 rptr %u->%u w=%u me=0x%08x\n",
			    r,
			    (r == 0U) ? "fd3 clear rect (2,1)" :
			     "full-target rect (64,64)",
			    landed, rpBefore, rpAfter, w,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));
			{
				int32_t t0 = (ticks[0] == ~0U) ? -1 :
				    (int32_t)ticks[0];
				int32_t t1 = (ticks[1] == ~0U) ? -1 :
				    (int32_t)ticks[1];
				int32_t t2 = (ticks[2] == ~0U) ? -1 :
				    (int32_t)ticks[2];
				int32_t t3 = (ticks[3] == ~0U) ? -1 :
				    (int32_t)ticks[3];
				int32_t d21 = (t1 < 0 || t2 < 0) ? -1 : (t2 - t1);
				int32_t d32 = (t2 < 0 || t3 < 0) ? -1 : (t3 - t2);

				IOLog("OP2 GPU8916 C3Y: b362 run %u: t(F0)=%d "
				    "t(F1)=%d t(F2)=%d t(F3)=%d ticks "
				    "(f2-f1=%d f3-f2=%d) idle=%u\n", r,
				    t0, t1, t2, t3, d21, d32, idle);
			}

			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();
			op2_c3_sysmem_scan(lad, A306_D4_WINDOW_DW, &hits,
			    &redAt, &firstOff, &firstVal);
			IOLog("OP2 GPU8916 C3Y: b362 run %u target: changed %u "
			    "red %d%s%u=0x%08x predicted dw %u\n", r, hits,
			    (redAt == ~0U) ? -1 : (int)redAt,
			    (hits != 0U) ? " first " : "",
			    (hits != 0U) ? firstOff : 0U,
			    (hits != 0U) ? firstVal : 0U,
			    (r == 0U) ? 64U : 0U);
			if (hits != 0U && gOP2C3Y.firstPixel == ~0U) {
				gOP2C3Y.firstPixel = r;
			}
		}
	}

	if (A306_RUN_B361) {
		/*
		 * b361 -- GRAS_SC_CONTROL, and the last of the unwritten set.
		 *
		 * b360 ran two geometries in one boot: fd3's clear pass (1:1
		 * viewport, CLIP_DISABLE | VP_XFORM_DISABLE |
		 * PERSP_DIVISION_DISABLE, 4092 px point) and the b325 viewport
		 * as its control, with GRAS_CL_CLIP_CNTL, RB_DEPTH_CONTROL,
		 * RB_STENCIL_CONTROL, RB_STENCILREFMASK and RB_Z_CLAMP written
		 * explicitly for the first time. Both silent, 4/4 fences.
		 *
		 * That is a fragment at window (0.5, 0.5), with clipping off,
		 * the divide off, depth and stencil explicitly off, a point
		 * covering the entire target and a target the GPU demonstrably
		 * writes, and it still produced nothing. So the RB is not
		 * discarding fragments -- it is not being handed any.
		 *
		 * One register is left that can route them away before the RB
		 * sees them: GRAS_SC_CONTROL.RENDER_MODE (bits 4..7) selects
		 * RB_RENDERING_PASS(0) / RB_TILING_PASS(1) / RB_RESOLVE_PASS(2),
		 * fd3 writes it on every batch, and this stream never has. If
		 * it resets to TILING_PASS, GRAS sends fragments to a binning
		 * path that was never set up, no bin data exists, and the target
		 * is never written -- with the draw retiring, the pipe executing
		 * every vertex and every fence landing.
		 *
		 * Two submissions, both on the clear-pass geometry, each with
		 * its own scan of its own freshly pattern-filled window:
		 *
		 *   run 0  + GRAS_SC_CONTROL = 0        one register
		 *   run 1  + the rest of fd3_emit_restore's unwritten set
		 *
		 *   run 0 red   GRAS_SC_CONTROL was it, and every `changed 0`
		 *               since b319 is explained.
		 *   run 1 red   one of the nine in the group, and the group is
		 *               small enough to split in one more boot.
		 *   both silent the fragment dies before GRAS: PA/SU primitive
		 *               setup is the only block left, and it is the one
		 *               this file has never re-read.
		 *
		 * Both boots must agree before any of those is written down.
		 */
		static const uint32_t kDw0[3] = { 64U, 68U, 76U };
		uint32_t hits, redAt, firstOff, firstVal;

		IOLog("OP2 GPU8916 C3Y: b361: clear-pass geometry in both runs (1:1 "
		    "vp, clip_cntl=0x%08x, 4092 px). run 0 adds "
		    "GRAS_SC_CONTROL=0 (RENDER_MODE RB_RENDERING_PASS), run 1 adds "
		    "the rest of fd3_emit_restore's unwritten set. "
		    "tgtPhys=0x%08x me_init=%u\n",
		    A306_D4_CLIP_CLEARPASS, tgtBase, A306_RUN_ME_INIT);

		for (uint32_t r = 0; r < 2U; r++) {
			uint32_t ticks[4];
			uint32_t fenceDw0 = kDw0[r];
			uint32_t fenceVal0 = A306_D4_BASE + 400U + r * 4U;
			uint32_t landed, w, idle, start, rpBefore, rpAfter;

			op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
			IODelay(100);
			op2_barrier();
			idle = op2_gpu_idle(fGPU, 100);

			/*
			 * b359 -- the window is re-filled before every run and
			 * scanned after every run, so each rung's answer is its
			 * own. One shared 64 KiB window is enough because the
			 * rungs are mutually exclusive readings, not a
			 * cumulative ladder: at most one of them can write.
			 */
			for (uint32_t i = 0; i < A306_D4_WINDOW_DW; i++) {
				lad[i] = A306_TGT_PATTERN;
			}
			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();

			start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
			if (start == ~0U) {
				IOLog("OP2 GPU8916 C3Y: b361 run %u: no room "
				    "in the ring - stopping\n", r);
				break;
			}

			/*
			 * `step` is the variable now, and NumIndices is not:
			 * one point per run, so a rung that changes the
			 * geometry cannot be confused with one that changes
			 * the cost. See the b359 note on BUF_BASE.
			 */
			w = op2_c3_sysmem_stream(ring + start, statusPhys, r,
			    1U, tgtBase, fenceDw0, fenceVal0);

			landed = op2_c3_timed_run(fGPU, st32, ring, start + w,
			    fenceDw0, fenceVal0, ticks);
			rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);

			/*
			 * Ticks, not microseconds: 19,200 ticks per ms means
			 * one tick is 52.1 ns, and the log carries the raw
			 * count so a reader can see the timebase's real
			 * resolution instead of a rounded conversion.
			 */
			IOLog("OP2 GPU8916 C3Y: b361 run %u (%s): "
			    "fences %u/4 rptr %u->%u w=%u me=0x%08x\n",
			    r,
			    (r == 0U) ? "GRAS_SC_CONTROL=0" :
			     "GRAS_SC_CONTROL + the rest",
			    landed, rpBefore, rpAfter, w,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));
			/*
			 * A fence that never landed is ~0U, and a subtraction
			 * across that would print a huge number that reads as
			 * "very slow" when it means "never". Every one of these
			 * is printed as a signed tick count with -1 for absent,
			 * so no line in this log can be misread in the one
			 * direction that matters.
			 */
			{
				int32_t t0 = (ticks[0] == ~0U) ? -1 :
				    (int32_t)ticks[0];
				int32_t t1 = (ticks[1] == ~0U) ? -1 :
				    (int32_t)ticks[1];
				int32_t t2 = (ticks[2] == ~0U) ? -1 :
				    (int32_t)ticks[2];
				int32_t t3 = (ticks[3] == ~0U) ? -1 :
				    (int32_t)ticks[3];
				int32_t d21 = (t1 < 0 || t2 < 0) ? -1 : (t2 - t1);
				int32_t d32 = (t2 < 0 || t3 < 0) ? -1 : (t3 - t2);

				IOLog("OP2 GPU8916 C3Y: b361 run %u: t(F0)=%d "
				    "t(F1)=%d t(F2)=%d t(F3)=%d ticks "
				    "(f2-f1=%d f3-f2=%d) idle=%u\n", r,
				    t0, t1, t2, t3, d21, d32, idle);
			}

			/*
			 * b359 -- this run's own scan, before the next run
			 * re-fills the window. `changed` is what the rung
			 * answers; `red` at dw 0 is the prediction the
			 * viewport makes (XOFFSET 31.5 / XSCALE 32 puts NDC
			 * -31/32 on the centre of pixel 0), so a red at any
			 * other dword is a different finding, not a near miss.
			 */
			op2_flush_dcache((vm_offset_t)lad, A306_D4_TGT_STRIDE);
			op2_barrier();
			op2_c3_sysmem_scan(lad, A306_D4_WINDOW_DW, &hits,
			    &redAt, &firstOff, &firstVal);
			IOLog("OP2 GPU8916 C3Y: b361 run %u target: changed %u "
			    "red %d%s%u=0x%08x\n", r, hits,
			    (redAt == ~0U) ? -1 : (int)redAt,
			    (hits != 0U) ? " first " : "",
			    (hits != 0U) ? firstOff : 0U,
			    (hits != 0U) ? firstVal : 0U);
			if (hits != 0U && gOP2C3Y.firstPixel == ~0U) {
				gOP2C3Y.firstPixel = r;
			}

			if (landed != 4U) {
				/*
				 * b350 -- the witness, taken in the blocked
				 * state rather than during a healthy draw.
				 *
				 * b346 sampled these bits while a draw was in
				 * flight and got zero, which was ambiguous
				 * until b349: a blocked submission is a state
				 * in which the pipe is provably holding work,
				 * so silence here is not "the pipe is idle",
				 * it is "these bits do not report the pipe".
				 * 2,000 reads, no packets, no delays.
				 */
				uint32_t pipeOr = 0, cpOr = 0;

				for (uint32_t i = 0; i < 2000U; i++) {
					uint32_t st = op2_rd(fGPU,
					    A3XX_RBBM_STATUS);

					pipeOr |= st & A306_RBBM_PIPE_BUSY;
					cpOr |= st & A306_RBBM_CP_BUSY;
				}
				IOLog("OP2 GPU8916 C3Y: b358 run %u: not "
				    "4/4 - fault=0x%08x int0=0x%08x "
				    "ahb=0x%08x rbbm=0x%08x\n", r,
				    op2_rd(fGPU, A3XX_CP_HW_FAULT),
				    op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS),
				    op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS),
				    op2_rd(fGPU, A3XX_RBBM_STATUS));
				IOLog("OP2 GPU8916 C3Y: b358 run %u: witness "
				    "2000 samples, pipe_busy_or=0x%05x "
				    "cp_busy_or=0x%05x\n", r, pipeOr >> 15,
				    cpOr);
			}
		}

		/*
		 * b359 -- nothing is scanned here. Each run scanned its own
		 * window above, which is what makes run 0 and run 1 two
		 * measurements instead of one shared silence.
		 */
		(void)hits; (void)redAt; (void)firstOff; (void)firstVal;
	}

	IOLog("OP2 GPU8916 C3Y: ladder: %u steps, targets 0x%08x + %u KiB "
	    "each, predicted pixel dw %u\n",
	    A306_D4_STEPS, tgtBase, (unsigned)(A306_D4_TGT_STRIDE / 1024U),
	    (unsigned)A306_D4_CENTRE_DW);
	/*
	 * Say what the base now contains, in the log, so a boot cannot be read
	 * as "the ladder ran" without also saying "with a VFD configured".
	 * b324 is the reason: its page draw was read as a verdict on the
	 * backend while the vertex-fetch block was still set to zero.
	 */
	IOLog("OP2 GPU8916 C3Y: VFD group in every step: ctl 0x%08x/0x%08x "
	    "fetch 0x%08x@0x%08x decode 0x%08x thresh 0x%08x\n",
	    A306_D4_VS_FETCH ? A306_D4_VFD_CTL0_FETCH : A306_D4_VFD_CTL0,
	    A306_D4_VFD_CTL1,
	    A306_D4_VS_FETCH ? A306_D4_VFD_FETCH_ATTR : A306_D4_VFD_FETCH,
	    (A306_D4_VS_FETCH && gOP2C3VbPhys != 0U) ?
		gOP2C3VbPhys : statusPhys,
	    A306_D4_VS_FETCH ? A306_D4_VFD_DECODE_ATTR : A306_D4_VFD_DECODE,
	    A306_D4_VFD_THRESH);
	/*
	 * b337: no timestamps. b336 put a CP_MEM_WRITE behind a CACHE_FLUSH_TS
	 * and it wedged the CP with no draw in the stream at all, so the probe
	 * was measuring its own packet order. One event packet per submission
	 * (the barrier) and four fences is what is left, and it is enough.
	 */
	IOLog("OP2 GPU8916 C3Y: probe: fences only -- F0 primer, F1 state, "
	    "F2 draw, F3 barrier; one CACHE_FLUSH, no timestamp events\n");

	/*
	 * b372 -- the wedge flag, and the reason this image is bootable.
	 *
	 * A ladder step that cannot reach 4/4 has left the pipe holding work
	 * that never completes: F2 landed, so the CP accepted CP_DRAW_INDX,
	 * and F3 behind the CACHE_FLUSH barrier did not, so the pipe never
	 * went idle. The CP is parked. It is not merely slow -- nothing that
	 * is submitted after it will ever be fetched.
	 *
	 * Before this flag the page draw was queued anyway, on the theory
	 * that a second submission costs nothing if the first is already
	 * lost. That theory is what this project has been paying for since
	 * b328: there is exactly one trustworthy submission per boot, and
	 * appending to a parked CP is not free -- b367 lost the page draw
	 * 4/4 -> 0/4 and reset the kernel four times in thirty seconds by
	 * putting two packets in front of it.
	 *
	 * So: a wedged ladder stops the experiment. Everything below the
	 * failing step has already been read back and logged -- that is why
	 * each step is measured before the next is built -- and the one thing
	 * worse than an incomplete measurement is a measurement that takes
	 * the boot with it.
	 */
	uint32_t wedged = 0U;

	for (uint32_t step = 0; step < (A306_D4_RUN_LADDER ? A306_D4_STEPS : 0U); step++) {
		uint32_t tgtPhys = tgtBase + step * A306_D4_TGT_STRIDE;
		uint32_t fenceDw0 = A306_D4_FENCE_DW0 + step * 4U;
		uint32_t fenceVal0 = A306_D4_BASE + 1U + step * 4U;
		uint32_t hits, redAt, firstOff, firstVal;
		uint32_t landed, w, idle, start, rpBefore, rpAfter;

		/*
		 * Halt, let the ME go quiet, then append at the write
		 * pointer. The halt is not what makes a submission work --
		 * 2c submits exactly this way -- it removes the one race
		 * that would make a failure ambiguous: the previous step's
		 * stream still draining while this one is being measured.
		 *
		 * rpBefore is read here and rpAfter after the fences, so the
		 * pair answers a question the fences cannot: rptr == wptr
		 * means the CP fetched the whole stream and the *fence write*
		 * is what failed; rptr still short means it never fetched it.
		 */
		op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
		IODelay(100);
		op2_barrier();
		idle = op2_gpu_idle(fGPU, 100);

		start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: step %u: no room in the ring "
			    "- stopping\n", step);
			break;
		}

		/*
		 * b339: the single rung is the real draw. The no-draw
		 * structural control has done its job three times over (4/4 in
		 * b337 and b338, both boots) and cannot be afforded here --
		 * it would push the page draw to submission three, which is
		 * the position that always fails.
		 */
		w = op2_c3_sysmem_stream(ring + start, statusPhys, step,
		    A306_D4_MANY_POINTS, tgtPhys, fenceDw0, fenceVal0);

		landed = op2_c3_sysmem_run(fGPU, st32, ring, start + w,
		    fenceDw0, fenceVal0);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		gOP2C3Y.attempted = step + 1U;
		gOP2C3Y.landed[step] = landed;

		op2_flush_dcache((vm_offset_t)(lad + step * A306_D4_WINDOW_DW),
		    A306_D4_TGT_STRIDE);
		op2_c3_sysmem_scan(lad + step * A306_D4_WINDOW_DW,
		    A306_D4_WINDOW_DW, &hits, &redAt, &firstOff, &firstVal);
		gOP2C3Y.hits[step] = hits;
		gOP2C3Y.redAt[step] = redAt;

		IOLog("OP2 GPU8916 C3Y: step %u/%u %s: idle=%u at=%u rptr "
		    "%u->%u wptr=%u w=%u fences %u/4 changed %u red %d\n",
		    step, A306_D4_STEPS, kOP2D4What[step], idle, start,
		    rpBefore, rpAfter, op2_rd(fGPU, AXXX_CP_RB_WPTR), w,
		    landed, hits, (redAt == ~0U) ? -1 : (int)redAt);
		IOLog("OP2 GPU8916 C3Y: step %u: fault=0x%08x int0=0x%08x "
		    "ahb=0x%08x rbbm=0x%08x me=0x%08x\n",
		    step, op2_rd(fGPU, A3XX_CP_HW_FAULT),
		    op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS),
		    op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS),
		    op2_rd(fGPU, A3XX_RBBM_STATUS),
		    op2_rd(fGPU, AXXX_CP_ME_CNTL));

		/*
		 * b337: fences only. There is no timestamp in the stream any
		 * more, so nothing here reads one, and no conclusion depends on
		 * an event whose implementation the reference never establishes.
		 */
		op2_flush_dcache((vm_offset_t)st32, 512);
		if (landed == 4U) {
			IOLog("OP2 GPU8916 C3Y: step %u: 4/4 -- the draw "
			    "retired\n", step);
		} else if (landed == 3U) {
			IOLog("OP2 GPU8916 C3Y: step %u: F2 landed and F3 did "
			    "not - the CP walked past the draw and died at the "
			    "barrier, so the pipe is holding work that never "
			    "completes (me=0x%08x)\n", step,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));
		} else if (landed == 2U) {
			IOLog("OP2 GPU8916 C3Y: step %u: F2 did not land - the "
			    "CP stopped before the fence behind "
			    "CP_DRAW_INDX (me=0x%08x)\n", step,
			    op2_rd(fGPU, AXXX_CP_ME_CNTL));
		}

		if (hits != 0U) {
			IOLog("OP2 GPU8916 C3Y: step %u first dw %u=0x%08x "
			    "(predicted %u)\n", step, firstOff, firstVal,
			    (unsigned)A306_D4_CENTRE_DW);
		}

		/*
		 * Any change in a window the CPU filled with a pattern is
		 * proof the pipe wrote there, so it stops the ladder -- but the
		 * two cases are logged apart. A hit that is not the shader's
		 * colour means something rendered, just not what 2b's fragment
		 * program says, which is a different bug from "nothing at all".
		 *
		 * A step that never reported is the one that broke the pipe,
		 * and every step below it has already been read back and
		 * logged -- which is the whole reason each one is measured
		 * before the next is built.
		 */
		if (hits != 0U) {
			gOP2C3Y.firstPixel = step;
			if (redAt != ~0U) {
				IOLog("OP2 GPU8916 C3Y: FIRST PIXEL at step "
				    "%u -- %s\n", step, kOP2D4What[step]);
			} else {
				IOLog("OP2 GPU8916 C3Y: FIRST CHANGE at step "
				    "%u -- %s, but not the shader's colour\n",
				    step, kOP2D4What[step]);
			}
			break;
		}
		if (landed != 4U) {
			if (landed == 0U) {
				/*
				 * Now a real fork, because the pointer pair
				 * separates the two cases: a fully consumed
				 * stream means the CP read every dword and the
				 * fence write itself failed, which is a
				 * different bug from a stream it never
				 * touched.
				 */
				IOLog("OP2 GPU8916 C3Y: step %u: no fence at "
				    "all - %s (rptr %u->%u wptr=%u, "
				    "idle=%u)\n", step,
				    (rpAfter == start + w) ?
				    "the CP consumed the whole stream, so the "
				    "fence write is what failed" :
				    "the CP never consumed the stream",
				    rpBefore, rpAfter,
				    op2_rd(fGPU, AXXX_CP_RB_WPTR), idle);
			} else if (landed == 1U) {
				IOLog("OP2 GPU8916 C3Y: step %u: F0 landed "
				    "and F1 did not - this step's own state "
				    "group stopped the pipe\n", step);
			} else if (landed == 2U) {
				/*
				 * The state retired and the fence that sits
				 * between CP_DRAW_INDX and everything after it
				 * did not. So the CP did not merely fail to
				 * drain the pipe -- it never got past the
				 * draw packet at all. That is a different
				 * fault from "the pipe has work outstanding",
				 * and it is the branch b334 could not see
				 * because its only post-draw evidence was
				 * PS_DONE_TS.
				 */
				IOLog("OP2 GPU8916 C3Y: step %u: the state "
				    "landed and the fence immediately after "
				    "CP_DRAW_INDX did not - the CP is stuck "
				    "*at* the draw, not past it "
				    "(me=0x%08x)\n", step,
				    op2_rd(fGPU, AXXX_CP_ME_CNTL));
			} else {
				/*
				 * F2 landed, so the CP walked past the draw
				 * and past both stage events; F3 sits behind
				 * the CACHE_FLUSH barrier and did not. The
				 * barrier waits for the pipe to go idle, so
				 * the pipe is holding work that never
				 * completes. This is the clean form of
				 * b334's conclusion, now resting on a
				 * CP-side write instead of on PS_DONE_TS.
				 */
				IOLog("OP2 GPU8916 C3Y: step %u: the CP "
				    "walked past the draw (F2) and died at "
				    "the barrier (F3) - the pipe is holding "
				    "work that never completes "
				    "(me=0x%08x)\n", step,
				    op2_rd(fGPU, AXXX_CP_ME_CNTL));
			}
			IOLog("OP2 GPU8916 C3Y: nothing after step %u was "
			    "attempted\n", step);
			/*
			 * b372: and nothing after it is *submitted* either.
			 * The break is what used to end the ladder; the flag
			 * is what now ends the experiment, because the page
			 * draw sits below this loop and used to run
			 * unconditionally.
			 */
			wedged = 1U;
			break;
		}
	}

	/*
	 * b372 -- the guard. Refuse every further submission once the pipe is
	 * holding work that will never complete.
	 *
	 * The page draw below is a *second* submission. On a parked CP it is
	 * not a measurement, it is load: the ring keeps its write pointer,
	 * the CP never fetches, and the boot spends its remaining time in a
	 * driver that thinks it is waiting for a fence rather than in a
	 * kernel that could have gone on to mount a root. That is the
	 * difference between "the experiment failed" and "the image loops",
	 * and it is the only thing in this build that has to be right.
	 *
	 * Returning false is the same answer the function already gave in
	 * this situation -- the `firstPixel == ~0` path below -- reached one
	 * submission earlier and with the reason stated instead of inferred.
	 */
	if (wedged) {
		IOLog("OP2 GPU8916 C3Y: WEDGED at step %u -- the pipe is "
		    "holding work that never completes, so the page draw and "
		    "the confirmation are both SKIPPED. No second submission "
		    "is made onto a parked CP.\n", gOP2C3Y.attempted - 1U);
		IOLog("OP2 GPU8916 C3Y: the ladder used %u points; 1 retires "
		    "4/4 and 65536 never drains (b368), so this boot is the "
		    "threshold question: does %u?\n",
		    A306_D4_MANY_POINTS, A306_D4_MANY_POINTS);
		return false;
	}

	/*
	 * THE PAGE DRAW -- the address question, asked where we can hear the
	 * answer.
	 *
	 * Every rung above retires with `changed 0` in a 64 KiB pattern-filled
	 * target, and there are exactly two ways that can be true: the RB
	 * writes somewhere we are not looking, or no fragment ever reaches the
	 * RB. A bigger scan does not separate them -- if BUF_BASE is read as
	 * the XML's `(addr>>5)<<4` rather than as a raw address, the write
	 * lands at half the address, which is nowhere near the allocation and
	 * is not something any scan of ours can reach.
	 *
	 * So render into the status page instead. It is 4 KiB, it is
	 * pattern-filled, and it is the one region this driver has *proved*
	 * the GPU writes (every fence is a write there, landing exactly where
	 * asked). The vertex sits at NDC -31/32 so the point lands on pixel
	 * (0,0) of a 64x64 target, i.e. dword 0 of the base -- so with the
	 * base at statusPhys + 1024 the pixel belongs at dword 256.
	 *
	 *   red at 256        BUF_BASE is a raw address and the RB writes; the
	 *                     bug is in the allocation or the scan, not the pipe
	 *   any other change  the RB writes at BUF_BASE but not where the
	 *                     viewport says -- a mapping bug, and the dword says
	 *                     which mapping
	 *   nothing at all    the RB did not write here either. Combined with
	 *                     four silent 64 KiB targets, that is strong
	 *                     evidence for "no fragment reached the RB", which
	 *                     moves the question from the render backend to the
	 *                     vertex path -- and the next experiment is the
	 *                     shader's inputs, not another register.
	 */
	{
		/*
		 * b374/b377: the target is the ladder buffer's offset 64 KiB.
		 * See A306_D4_WIDE_BYTES for why that covers every encoding
		 * this test claims.
		 */
		const uint32_t tgtPhys = tgtBase + A306_D4_WIDE_BASE_OFF;
		const uint32_t winDw = A306_D4_WIDE_BASE_OFF / 4U;
		const uint32_t fenceDw0 = A306_D4_PAGE_FENCE_DW;
		const uint32_t fenceVal0 = A306_D4_BASE + 200U;
		uint32_t hits, redAt, firstOff, firstVal;
		uint32_t allHits, allRed, allOff, allVal, outside;
		uint32_t landed, w, idle, start, rpBefore, rpAfter;

		op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
		IODelay(100);
		op2_barrier();
		idle = op2_gpu_idle(fGPU, 100);
		start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: page draw: no room in the "
			    "ring\n");
			goto pageDone;
		}

		/*
		 * b360: step 0, not 1. The page draw's whole point is that a
		 * pixel landing in a region the GPU demonstrably writes is
		 * unambiguous, and step 0 is now the run that covers the target
		 * with a 4092 px point -- so if any configuration can put a
		 * pixel in this page, it is that one. With step 1's 1.0 px and
		 * the 0.5,0.5 constant the point lands on pixel 47, i.e. dword
		 * 3055 of the target, which is 2,799 dwords past the end of
		 * A306_D4_PAGE_SCAN_DW. That would have been a silent zero.
		 *
		 * b374: ONE index, not A306_D4_MANY_POINTS. The first attempt
		 * used 1,024 indices for maximum write pressure and the boot
		 * died after the ladder step without ever reaching this block's
		 * log -- i.e. the second submission wedged, exactly the shape
		 * b367 paid for. A single 4092 px point already writes 16 KiB,
		 * which is 4,096 times more than a 64 KiB scan needs to notice,
		 * so the pressure was never worth the risk. One point is also
		 * the configuration b372 proved retires 4/4 as a second
		 * submission.
		 */
		/*
		 * b377: arm the control before the stream is built, because
		 * the stream reads gOP2C3TargetProbeDw while it is being
		 * written (5090). It was left indeterminate here before --
		 * set only by one ladder step and reset by another -- so the
		 * wide scan had no control at all.
		 */
		gOP2C3TargetProbeDw = A306_D4_WIDE_CTRL_DW;

		/*
		 * b391 -- print the point size from the same constant the
		 * stream uses, so the log cannot disagree with the packet.
		 * b390's own comment claimed 1.0 px while the driver wrote
		 * 4092; that is the mistake this line exists to prevent.
		 *
		 * The size is `fixed radix=4`, so it is printed as
		 * whole.frac with integer arithmetic -- kernel printf has
		 * no %f, and a float format here would be a silent lie at
		 * exactly the place this line is meant to stop lying.
		 */
		/*
		 * b393 -- the fragment program no longer reads a constant.
		 *
		 * b392 answered its question: with SP_FS_MRT[0].REGID=4 the
		 * store followed the register, so the RB reads the field and
		 * r0 is what it stores. MRT0 is back at 0 here.
		 *
		 * b393 RESULT: the second branch fired. 0 of 4,096 target
		 * dwords were 0xffffffff and the store was 0x00ff0000 again
		 * (00ff0000 x4, ff000000 x4, 32-byte period, row 40 equal to
		 * row 0). An immediate program that reads nothing at all
		 * changed nothing, so the instruction stream is not what
		 * authors the value.
		 *
		 * b394 RESULT: the bind block wedges HLSQ, and b344's 2/4
		 * was never the ME_INIT. b394 put the program in the drawing
		 * submission (with the restart bits) and got `fences 2/4`,
		 * `changed 1` (the control dword only), `pipe_busy_or=0`,
		 * HLSQ the only block set. So the program cannot be moved
		 * forward into the draw submission as emitted, and b344's
		 * identical 2/4 -- taken before CP_ME_INIT -- was this, not
		 * the missing ME_INIT.
		 *
		 * b395 RESULT: not the invalidate. Omitting
		 * CP_INVALIDATE_STATE changed nothing -- `fences 4/4`,
		 * `changed 4097`, `0x00ff0000`, 0 of 4,096 dwords
		 * 0xffffffff. So the ordering hypothesis is closed on both
		 * sides: b394 closed "move the program forward", b395 closed
		 * "move the invalidate back". Every FS register offset was
		 * re-checked against a3xx.xml at the same time and all eight
		 * are correct.
		 *
		 * b396 RESULT: THE FS RUNS. With the program at offset 0 of
		 * its own page and SHADEROBJOFFSET 0, all 4,096 target
		 * dwords were 0xffffffff -- the RGBA8 of the (1,1,1,1) the
		 * immediate program writes, `fences 4/4`, `outside 0`. So
		 * the FS executes at OBJ_START + FIRSTEXECINSTROFFSET and
		 * SHADEROBJOFFSET is not the address the fetch uses: from
		 * b343 to b395 the FS's OBJ_START pointed at a page whose
		 * offset 0 holds the VS program, and the FS never produced a
		 * colour. That is why 0x00ff0000 was stable across seven
		 * boots and two programs.
		 *
		 * b397 RESULT: `mov r0, c0` stored 0x00ff0000 again, 4+4
		 * with a 32-byte period -- the register-file pattern, not a
		 * constant. b396's immediate program on the same page at the
		 * same offset had stored 0xffffffff over all 4,096 dwords,
		 * so the FS does execute this page; it is the CONSTANT FETCH
		 * that stops it.
		 *
		 * b398 RESULT: DST_OFF 64 changed nothing -- and 64 was the
		 * wrong number for a reason worth writing down. 64 units is
		 * dword 128 = vec4 32, the middle of the VS's half, because
		 * fd3's regid is in DWORDS (ir3_const.h bounds it by
		 * constlen * 4, and constlen is vec4). The FS's first
		 * constant is dword 512, so the upload belongs at DST_OFF
		 * 256.
		 *
		 * b399 RESULT: DST_OFF 256 changed nothing either --
		 * `fences 4/4`, `changed 4097`, `outside 0`, and the same
		 * 0x00ff0000 / 0xff000000 32-byte alternation. With 0, 64
		 * and 256 all measured, the upload's PLACEMENT is excluded
		 * as a class. The remaining readings are "the FS does not
		 * complete a constant-source instruction" and "it completes
		 * it and the write goes nowhere".
		 *
		 * b401 RESULT: 0x00ffffff UNIFORM over all 4,096 dwords --
		 * `fences 4/4`, `changed 4097`, `outside 0`, 1,130,496
		 * samples. Byte 3 went 0xff -> 0x00 on every pixel, so the
		 * constant move COMMITS, writes its destination, and returns
		 * ZERO. It is not a no-op, and the stale-value reading of
		 * b400 is retired with it.
		 *
		 * That is only possible if the read lands where nothing was
		 * written. The constant RAM is 1,024 dwords and the only
		 * nonzero entries in it are the VS's c0..c3 at 0..15 and the
		 * FS's c0..c3 at 512..527. A read at the FS's declared base of
		 * 128 (dword 512) cannot be zero, and DST_OFF 0, 64 and 256
		 * have all been measured.
		 *
		 * b402 -- POINT THE BASE AT ENTRY 0, CHANGE NOTHING ELSE. The
		 * FS then reads the VS's c0 = (0.5, 0.5, 0.0, 1.0), data this
		 * driver put in that RAM itself. Byte 3 is r0.w = c0.x:
		 *
		 *   0x80/0x7f  the FS reads entry 0: the read path works and
		 *              the FS's OWN upload at entry 128 is invisible.
		 *   0x00       the FS returns zero for data known to be in
		 *              RAM: the base is not the fault.
		 *   0x40       it read the FS's own c0 with a base of 0: a
		 *              contradiction, and its own branch.
		 */
		/*
		 * b420: this banner was one IOLog of about a thousand characters
		 * and IOLog cut it at roughly 250, so none of the predictions
		 * ever reached the log. The argument is in the comment above the
		 * load; the banner is short, and the field dump is its own call
		 * so that a long argument can never again eat the diagnostics.
		 */
		IOLog("OP2 GPU8916 C3Y: b423 THE VS CONSTANT BLOCK BY SS_INDIRECT "
		    "-- b420's fix applied to the vertex stage. w=141, expected "
		    "the pixel to move from dw 0 to dw 1007 or 3055.\n");
		IOLog("OP2 GPU8916 C3Y: b423 fields: DST_OFF %u, base %u vec4, "
		    "const page 0x%08x, FS page 0x%08x, CONSTFOOTPRINT %u, "
		    "MRT[0].REGID=%u (r%u.%u), point size 0x%08x, %u points, "
		    "DEST 0x%08x (reg 0x%08x). scan %u KiB, control 0x%08x "
		    "at +%u\n",
		    (unsigned)A306_FS_CONST_DSTOFF,
		    (unsigned)A306_FS_CONST_BASE_VEC4,
		    (unsigned)gOP2ConstPhys,
		    (unsigned)fShaderFsPhys,
		    (unsigned)A306_CONSTFOOTPRINT,
		    (unsigned)A306_D4_MRT0_REGID,
		    (unsigned)(A306_D4_MRT0_REGID >> 2),
		    (unsigned)(A306_D4_MRT0_REGID & 3U),
		    (unsigned)A306_D4_POINT_SIZE_VAL,
		    (unsigned)A306_D4_POINTS_HALF,
		    tgtPhys, A306_BUF_BASE(tgtPhys),
		    (unsigned)(A306_D4_WIDE_BYTES / 1024U),
		    A306_D4_WIDE_CTRL_VAL,
		    (unsigned)(A306_D4_WIDE_CTRL_DW * 4U));
		/*
		 * b386 -- A306_D4_MANY_POINTS, not A306_D4_RECT_FULL.
		 *
		 * b385 answered its question and the answer was not the
		 * one either branch expected: the immediate rectlist, as
		 * the first and only submission, wrote the sample counter
		 * (8 of 16 dwords) and every written dword was ZERO. So
		 * the rectlist produces no fragments at all.
		 *
		 * That retroactively voids the rectlist as an instrument.
		 * b362, b383 and b384 all used it, all retired 4/4, and
		 * all reported `changed 0` -- and "the RB will not store"
		 * was the conclusion drawn from a draw that never made a
		 * fragment to store. A 4/4 fence says the CP walked past
		 * the draw packet; it says nothing about pixels.
		 *
		 * The draw that HAS been measured producing fragments is
		 * this one: CP_DRAW_INDX, auto-indexed, vertex placed by
		 * the shader from constants. As the ladder's step 0 it
		 * produced 1,097,728 samples for 1,024 points. It has
		 * never been measured as the PAGE draw with a clean
		 * counter -- b380 and b382 used it, but as submission two
		 * behind the ladder, so their counter reading belonged to
		 * the ladder and their `changed 0` was never attributable.
		 *
		 * With the ladder off, this boot is the first time the
		 * point draw's own sample count and its own target write
		 * are read in the same submission. Expected: a nonzero
		 * counter (the ladder's rate was ~1,072 samples per point,
		 * so 1,024 points is ~1.1 M) and, on every previous boot,
		 * `changed 0`.
		 */
		/*
		 * b391 -- 512 points. Per pixel, or per point?
		 *
		 * b390 ran with ONE index and the answer was not any of the
		 * three branches it pre-registered: the sample counter read
		 * 0 and the window changed exactly 1 dword, which was the
		 * CP control at +49152. Zero data dwords. So a 1-index draw
		 * produces no fragments at all -- a fact about 1-index
		 * draws, and it cannot discriminate anything about the
		 * write.
		 *
		 * Worse, b390's premise was wrong and the wrong premise was
		 * written into its own comment: "GRAS_SU_POINT_SIZE is 1.0
		 * px (0x10, b373)". The driver writes 0xffc0 = 4092 px
		 * (ptSize at :5205, unconditional; GRAS_SU_POINT_MINMAX
		 * 0xffc00010 agrees). 1.0 px was a b373 rung that b374
		 * deliberately reverted to 0xffc0 for write pressure.
		 *
		 * So a single point covers the whole 64x64 target, and
		 * b386's 4,096 dwords is exactly what ONE point should
		 * write. The "1,024 x 4 dwords = 16 bytes per point"
		 * arithmetic that b390 was built on is a coincidence: 64*64
		 * = 4,096 and 1,024 * 16 B = 16,384 B = the target size.
		 * Both models predict 4,096 at 1,024 points and no boot so
		 * far could separate them.
		 *
		 * The count separates them. Halve it:
		 *
		 *   2,048 dwords, rows 0..31 changed and rows 32..63 still
		 *   0xa5a5a5a5
		 *       the write is 16 bytes PER POINT at a 16-byte stride
		 *       from BUF_BASE. The RB is not storing fragments, and
		 *       the "colour" is a per-vertex quantity.
		 *
		 *   4,096 dwords, whole target, same 32-byte period
		 *       the write is PER PIXEL and independent of the point
		 *       count past one. Then b386/b387/b388 are a fragment
		 *       store whose VALUE is wrong, and the fault is the
		 *       value alone -- coverage, addressing and pitch are
		 *       already right.
		 *
		 * The row dump reads row 0 and row 40 for this one, so a
		 * half-covered target is visible as a boundary in the log
		 * rather than inferred from a count.
		 */
		w = op2_c3_sysmem_stream(ring + start, statusPhys,
		    0U, A306_D4_POINTS_HALF, tgtPhys, fenceDw0, fenceVal0);
		landed = op2_c3_sysmem_run(fGPU, st32, ring, start + w,
		    fenceDw0, fenceVal0);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		gOP2C3TargetProbeDw = ~0U;

		/*
		 * Log the fence before the scan, not after it. The scan walks
		 * 1M dwords and the verdict line used to sit behind it, so a
		 * slow scan and a wedged draw both showed up as "no line at
		 * all" -- the same failure mode wearing two meanings, which is
		 * the mistake this file keeps paying for. This line settles
		 * which one it is.
		 */
		IOLog("OP2 GPU8916 C3Y: wide draw: fences %u/4 rptr %u->%u "
		    "w=%u me=0x%08x fault=0x%08x ahb=0x%08x\n", landed,
		    rpBefore, rpAfter, w, op2_rd(fGPU, AXXX_CP_ME_CNTL),
		    op2_rd(fGPU, A3XX_CP_HW_FAULT),
		    op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS));

		/*
		 * b380 -- the counters, read before the memory scan so a slow
		 * scan cannot be mistaken for a silent ZPASS_DONE.
		 *
		 * fd3's count_samples() sums dwords 0, 4, 8 and 12 of the
		 * sixteen the RB leaves behind (one group per MRT, so 0 is
		 * MRT0). The absolute values are reported, not a delta --
		 * this driver has no earlier sample to subtract.
		 *
		 *   counters still 0xdeadbeef   ZPASS_DONE never wrote; the
		 *                               instrument failed, and nothing
		 *                               below this line is readable
		 *   counters written, all 0     fragments reached the RB and
		 *                               every one was killed by depth,
		 *                               stencil or the scissor
		 *   counters written, nonzero   fragments reached the RB and
		 *                               passed -- so the fault is the
		 *                               store, not the rasteriser
		 */
		if (A306_D4_SAMPLE_CNT) {
			uint32_t written = 0U, sum = 0U, firstNz = ~0U;
			uint32_t firstNzVal = 0U;

			for (uint32_t i = 0; i < A306_D4_SAMPLE_N; i++) {
				const uint32_t v = op2_c3_status_rd(st32,
					    A306_D4_SAMPLE_DW + i);

				if (v == A306_FILL) {
					continue;
				}
				if (written == 0U) {
					firstNz = i;
					firstNzVal = v;
				}
				written++;
			}
			/*
			 * b385 -- the sum was wrong, and it lied in the
			 * direction that matters.
			 *
			 * It added dwords 0, 4, 8 and 12, which is fd3's
			 * count_samples() layout (one group of four per
			 * MRT). But the RB only ever writes EIGHT of the
			 * sixteen here -- b385's readout is `written 8/16`,
			 * dwords 0..7 = 0 and 8..15 = 0xdeadbeef -- so
			 * dwords 8 and 12 were still the fill pattern and
			 * the sum was 2 x 0xdeadbeef = 0xbd5b7dde. That is
			 * nonzero, so the `sum != 0` branch printed
			 * "FRAGMENTS REACHED THE RB" over a counter whose
			 * every written dword was ZERO. A verdict line that
			 * fires on the fill pattern is worse than no line.
			 *
			 * So: sum only the dwords the RB actually wrote. A
			 * dword still equal to A306_FILL was never touched
			 * and cannot be evidence of anything.
			 */
			for (uint32_t i = 0; i < A306_D4_SAMPLE_N; i++) {
				const uint32_t v = op2_c3_status_rd(st32,
					    A306_D4_SAMPLE_DW + i);

				if (v != A306_FILL)
					sum += v;
			}

			IOLog("OP2 GPU8916 C3Y: SAMPLE counters: written %u/%u "
			    "first +%u=0x%08x sum=%u\n", written,
			    (unsigned)A306_D4_SAMPLE_N,
			    (firstNz == ~0U) ? ~0U : firstNz, firstNzVal,
			    sum);
			/*
			 * b381 -- all sixteen, raw. b380 read 1,097,728
			 * (0x0010c000) for one 4092 px point and that
			 * magnitude is not yet explained: the raw block says
			 * whether it is one counter with a fraction, four
			 * counters per MRT, or something else.
			 */
			IOLog("OP2 GPU8916 C3Y: SAMPLE raw: %08x %08x %08x "
			    "%08x %08x %08x %08x %08x\n",
			    st32[A306_D4_SAMPLE_DW + 0U],
			    st32[A306_D4_SAMPLE_DW + 1U],
			    st32[A306_D4_SAMPLE_DW + 2U],
			    st32[A306_D4_SAMPLE_DW + 3U],
			    st32[A306_D4_SAMPLE_DW + 4U],
			    st32[A306_D4_SAMPLE_DW + 5U],
			    st32[A306_D4_SAMPLE_DW + 6U],
			    st32[A306_D4_SAMPLE_DW + 7U]);
			IOLog("OP2 GPU8916 C3Y: SAMPLE raw2: %08x %08x %08x "
			    "%08x %08x %08x %08x %08x\n",
			    st32[A306_D4_SAMPLE_DW + 8U],
			    st32[A306_D4_SAMPLE_DW + 9U],
			    st32[A306_D4_SAMPLE_DW + 10U],
			    st32[A306_D4_SAMPLE_DW + 11U],
			    st32[A306_D4_SAMPLE_DW + 12U],
			    st32[A306_D4_SAMPLE_DW + 13U],
			    st32[A306_D4_SAMPLE_DW + 14U],
			    st32[A306_D4_SAMPLE_DW + 15U]);

			if (written == 0U) {
				IOLog("OP2 GPU8916 C3Y: ZPASS_DONE did not write "
				    "the counters -- the sample instrument "
				    "failed this boot, and no fragment "
				    "conclusion can be drawn from it.\n");
			} else if (sum == 0U) {
				IOLog("OP2 GPU8916 C3Y: the sample counter "
				    "ran and read ZERO -- fragments reached "
				    "the RB and every one was killed before "
				    "the store. The fault is depth, stencil "
				    "or the scissor, not the write path.\n");
			} else {
				/*
				 * b420: this used to end "so the fault is
				 * the store itself", which was true when
				 * it was written and is a non-sequitur
				 * regardless -- a non-zero sample counter
				 * says fragments reached the RB, not that
				 * they were not stored. b420 stored them,
				 * and the old sentence printed directly
				 * above a window it had just written.
				 */
				IOLog("OP2 GPU8916 C3Y: FRAGMENTS REACHED THE "
				    "RB -- the sample counter read %u, so "
				    "the rasteriser and the clipper are "
				    "sound. This line says nothing about "
				    "the store; read the window below.\n",
				    sum);
				gOP2C3Y.pagePixel = true;
			}
		}

		op2_flush_dcache((vm_offset_t)fLadVirt, A306_D4_WIDE_BYTES);
		/*
		 * Two scans, and they answer different questions. The window
		 * scan is the measurement, and its offsets stay
		 * window-relative so `red 0` means exactly what it means in
		 * every ladder step. The whole-buffer scan exists only to
		 * catch a write that missed the window by a little; it is
		 * reported as `outside` rather than folded into `changed`,
		 * because folding them is how a stray hit becomes a verdict.
		 */
		op2_c3_sysmem_scan((const uint32_t *)fLadVirt + winDw,
		    A306_D4_WINDOW_DW, &hits, &redAt, &firstOff, &firstVal);
		op2_c3_sysmem_scan((const uint32_t *)fLadVirt,
		    A306_D4_WIDE_DW, &allHits, &allRed, &allOff, &allVal);
		outside = allHits - hits;

		IOLog("OP2 GPU8916 C3Y: WIDE draw into 0x%08x (%u KiB scan, "
		    "base at +%u): idle=%u at=%u rptr %u->%u fences %u/4 "
		    "window changed %u first +%u=0x%08x outside %u "
		    "first +%u=0x%08x\n",
		    tgtPhys, (unsigned)(A306_D4_WIDE_BYTES / 1024U),
		    (unsigned)A306_D4_WIDE_BASE_OFF, idle, start, rpBefore,
		    rpAfter, landed, hits,
		    (firstOff == ~0U) ? ~0U : firstOff * 4U, firstVal,
		    outside,
		    (allOff == ~0U) ? ~0U : allOff * 4U, allVal);

		/*
		 * b391 -- row 0 and row 40, not four lines of row 0.
		 *
		 * b388's four lines of row 0 named the period: four dwords
		 * of 0x00ff0000, four of 0, every 32 bytes, identical in
		 * every row. That question is answered, so row 0 no longer
		 * needs 64 dwords.
		 *
		 * What is not answered is whether the write is per pixel or
		 * per point, and 512 points makes that visible as a
		 * boundary: a 16-bytes-per-point write fills 8,192 bytes =
		 * rows 0..31 and leaves rows 32..63 as fill. Row 40 is
		 * inside the region that must still be 0xa5a5a5a5 if the
		 * write is per point, and inside the region that must carry
		 * the same 32-byte period if it is per pixel. One boot, and
		 * the answer is a value in the log rather than an inference
		 * from a total.
		 */
		for (uint32_t r = 0U; r < 2U; r++) {
			const uint32_t rowDw = r ? 40U * A306_TGT_W : 0U;

			for (uint32_t q = 0U; q < 4U; q++) {
				const uint32_t o = rowDw + q * 16U;

				IOLog("OP2 GPU8916 C3Y: b423 row%2u[%2u..%2u]: "
				    "%08x %08x %08x %08x %08x %08x %08x %08x "
				    "%08x %08x %08x %08x %08x %08x %08x %08x\n",
				    r ? 40U : 0U, q * 16U, q * 16U + 15U,
				    lad[winDw + o + 0U], lad[winDw + o + 1U],
				    lad[winDw + o + 2U], lad[winDw + o + 3U],
				    lad[winDw + o + 4U], lad[winDw + o + 5U],
				    lad[winDw + o + 6U], lad[winDw + o + 7U],
				    lad[winDw + o + 8U], lad[winDw + o + 9U],
				    lad[winDw + o + 10U], lad[winDw + o + 11U],
				    lad[winDw + o + 12U], lad[winDw + o + 13U],
				    lad[winDw + o + 14U], lad[winDw + o + 15U]);
			}
		}

		if (lad[winDw + A306_D4_WIDE_CTRL_DW] != A306_D4_WIDE_CTRL_VAL) {
			IOLog("OP2 GPU8916 C3Y: WIDE CONTROL MISSING -- "
			    "0x%08x is not at +%u of the window, it holds "
			    "0x%08x. The scan is not looking at the memory "
			    "the GPU was pointed at, so `changed %u` says "
			    "NOTHING about the RB this boot.\n",
			    A306_D4_WIDE_CTRL_VAL,
			    (unsigned)(A306_D4_WIDE_CTRL_DW * 4U),
			    lad[winDw + A306_D4_WIDE_CTRL_DW], hits);
		} else if (hits > 1U || outside != 0U) {
			IOLog("OP2 GPU8916 C3Y: THE RB WROTE -- %u dwords in "
			    "the window (first +%u=0x%08x) and %u outside "
			    "it (first +%u=0x%08x), base PACKED as "
			    "0x%08x for 0x%08x.\n",
			    hits, (firstOff == ~0U) ? ~0U : firstOff * 4U,
			    firstVal, outside,
			    (allOff == ~0U) ? ~0U : allOff * 4U, allVal,
			    A306_BUF_BASE(tgtPhys), tgtPhys);
			gOP2C3Y.pagePixel = true;
		} else {
			IOLog("OP2 GPU8916 C3Y: nothing was written in %u "
			    "KiB around a base set at +%u -- and the control "
			    "dword landed at +%u, so the window is live and "
			    "the scan is honest.\n",
			    (unsigned)(A306_D4_WIDE_BYTES / 1024U),
			    (unsigned)A306_D4_WIDE_BASE_OFF,
			    (unsigned)(A306_D4_WIDE_CTRL_DW * 4U));
		}

		/*
		 * THE CONSTANT PATH, IN ONE PLACE.
		 *
		 * SUPERSEDED BY b420 -- READ THE CONCLUSION BELOW AS HISTORY, NOT
		 * AS CURRENT STATE. Every boot in this table used SS_DIRECT, so
		 * the table explains why the transport was excluded, and its final
		 * entry (b410) credits SPCONSTFULLUPDATE with a closure that b419
		 * then disproved. The answer was SS_INDIRECT (b420), and b421
		 * verified SWIZ and CONST. The table is kept because it is the
		 * record of how the wrong path was eliminated.
		 *
		 * Measured, in order, each boot changing one thing:
		 *
		 *   b397/b399  all-constant program, DST_OFF 0 / 256 -> register file:
		 *              the FS did not execute, so these tested nothing
		 *   b400       read FIRST, immediates after -> 0xffffff00: the FS
		 *              completes a constant-source instruction
		 *   b401       read LAST into r0.w -> 0x00ffffff: the move commits and
		 *              returns ZERO (byte 3 went 0xff -> 0x00 on every pixel)
		 *   b402       base 0, but drawState() rewrote 128 -> a disagreement,
		 *              not a base of 0
		 *   b403       upload next to the draw -> WEDGED the draw
		 *   b404       CONSTFOOTPRINT 3 -> 5 -> 0x00ffffff
		 *   b405       CACHE mode, differing copies -> the page program.
		 *              Retired: fd3_program.c:486 makes BUFFER the uploading
		 *              mode and CACHE the OBJ_START mode, the reverse of the
		 *              premise, so the answer was fixed before it booted.
		 *   b406       DST_OFF 0 with base 128 -> 0x00ffffff, byte for byte
		 *              b404 with 256. Both readings of the field now fail in
		 *              the configuration each makes consistent.
		 *   b407       base 0, both registers agreeing -> 0x00ffffff. Entry 0
		 *              is empty too, so constant RAM is empty from BOTH stages.
		 *   b408       BUFFER mode, DIFFERENT program in block 6 -> the page
		 *              program. No uploaded copy has ever been executed, while
		 *              all eight state fences land: the CP walks the uploads.
		 *   b409       cleared SPSHADERRESTART and SPCONSTFULLUPDATE from the
		 *              two post-upload HLSQ writes -> WEDGED the draw
		 *              (fences 2/4, counter never written, target untouched).
		 *
		 * So the uploads land and are then discarded, and the discard happens
		 * in the two HLSQ_CONTROL_0 writes that follow them -- the bits mean
		 * "the program/constants were just written", and fd3 asserts them
		 * BEFORE its uploads, in one batch, never after.
		 *
		 * b409 removed both bits at once and lost the draw, which says the SP
		 * needs a kick at draw time. b410 keeps the kick and drops only the
		 * constant reload:
		 *
		 *   bit 9  SPSHADERRESTART    kept   -- starts the SP
		 *   bit 29 SPCONSTFULLUPDATE  dropped -- reloads the constant cache
		 *
		 *   0x40ffffff  c0.x ARRIVED. SPCONSTFULLUPDATE was the flush, the
		 *               uploads survive to the draw, and the constant path is
		 *               closed. The same explanation covers the instruction
		 *               buffer that b408 showed was never executed.
		 *   0x00ffffff  the draw ran and the constants are still empty: bit 29
		 *               is not the flush either. Then the uploads must be
		 *               re-issued inside the draw submission, after the kick,
		 *               which is what fd3 does and what b403 attempted.
		 *   0xa5a5a5a5  the draw did not run at all: bit 29 is load-bearing
		 *               too, and the only remaining order is upload-after-kick
		 *               inside the draw submission.
		 *   other       a constant arrived but not c0.x: the flush was the
		 *   uniform     fault and only the entry is wrong; byte 3 names it.
		 *   not         the FS did not execute -- the register file.
		 *   uniform
		 */
		{
			const uint32_t tgtDw = A306_TGT_W * A306_TGT_H;
			const uint32_t v0 = lad[winDw + 0U];
			uint32_t same = 0U;
			uint32_t i;

			for (i = 0U; i < tgtDw; i++) {
				if (lad[winDw + i] == v0) {
					same++;
				}
			}
			if (same == tgtDw && v0 == 0xa5a5a5a5U) {
				IOLog("OP2 GPU8916 C3Y: b423 THE DRAW DID NOT "
				    "RUN -- the whole %u-dword target is still the "
				    "0xa5a5a5a5 fill, so the store never happened "
				    "and NO verdict about constants can be read "
				    "from this boot. Whatever sits in front of "
				    "CP_DRAW_INDX stopped it. Read w in the "
				    "wide-draw line above before blaming the "
				    "packet: w=138 is this boot's pre-registered length. "
				    "Read the wide-draw line, not this sentence.\n", same);
			} else if (same == tgtDw) {
				/*
				 * b421 -- DECOMPOSED, not matched against one remembered
				 * dword. Three of these branches used to test `v0` against
				 * a value from a previous experiment, so changing the
				 * program silently moved the boot into a branch describing
				 * something else. The bytes are read instead:
				 *
				 *   byte 2 (B) = r0.z = c0.z   want 0xbf (0.75, SWIZ 2)
				 *   byte 3 (A) = r0.w = c1.x   want 0x80 (0.5,  CONST 1)
				 *
				 * 0xff in a byte means that lane still holds its
				 * immediate 1.0 -- the const move did not execute. 0x00
				 * means it executed and read zero. Those are different
				 * faults and this line keeps them apart.
				 */
				const uint32_t bz = (v0 >> 16) & 0xffU;
				const uint32_t ba = (v0 >> 24) & 0xffU;

				IOLog("OP2 GPU8916 C3Y: b423 STILL UNIFORM -- "
				    "0x%08x over all %u dwords, so the point "
				    "size did NOT take and one 4092-px point "
				    "still covers the target. No position can "
				    "be read from this boot. c0.z -> byte2 "
				    "0x%02x (want 0xbf, SWIZ=2); c1.x -> byte3 0x%02x "
				    "(want 0x80, CONST=1). %s\n",
				    v0, same, bz, ba,
				    (bz == 0xbfU && ba == 0x80U) ?
				    "BOTH FIELDS CORRECT -- the block is addressable "
				    "beyond entry 0 and the transport is general." :
				    (bz == 0xbfU) ?
				    "c0.z landed and c1.x did NOT -- SWIZ is right and "
				    "CONST (the vec4 stride) is wrong." :
				    (ba == 0x80U) ?
				    "c1.x landed and c0.z did NOT -- CONST is right and "
				    "SWIZ is wrong." :
				    "NEITHER field landed -- read the two bytes: 0xff "
				    "means the move did not run, 0x00 means it read "
				    "zero.");
			} else {
				/*
				 * b422 -- SPATIAL. The point is 1.0 px, so the target no
				 * longer carries one uniform value and WHERE the changed
				 * dwords are IS the measurement: it is the first readout
				 * this driver has ever had of the vertex position the VS
				 * actually produced.
				 *
				 * Viewport translate 31.5, scale +/-32, dword = row*64+col:
				 *
				 *   NDC ( 0.5,    0.5)   -> (47,15) = dw 1007  YSCALE -32
				 *   NDC ( 0.5,    0.5)   -> (47,47) = dw 3055  YSCALE +32
				 *   NDC ( 0.0,    0.0)   -> (31,31) = dw 2015  either
				 *   NDC (-.96875,-.96875) -> ( 0,62) = dw 3968  YSCALE -32
				 *   NDC (-.96875,-.96875) -> ( 0, 0) = dw    0  YSCALE +32
				 *
				 * 1007/3055 mean the VS read kVsConst, which is (0.5,0.5).
				 * 2015 means its c0 read as ZERO -- the FS's b396-b419 fault
				 * in the other stage, which the 4092-px point could never
				 * have shown. 3968/0 mean a stale constant.
				 */
				uint32_t spHits = 0U, spFirst = 0U, spLast = 0U;
				uint32_t spVal = 0U;

				for (i = 0U; i < tgtDw; i++) {
					if (lad[winDw + i] != 0xa5a5a5a5U) {
						if (spHits == 0U) {
							spFirst = i;
							spVal = lad[winDw + i];
						}
						spLast = i;
						spHits++;
					}
				}
				IOLog("OP2 GPU8916 C3Y: b423 SPATIAL -- %u of %u "
				    "dwords written. first dw %u (row %u, col %u) "
				    "= 0x%08x, last dw %u. %s\n",
				    spHits, tgtDw, spFirst, spFirst / A306_TGT_W,
				    spFirst % A306_TGT_W, spVal, spLast,
				    (spFirst == 1007U) ?
				    "MOVED to NDC (0.5,0.5) with YSCALE -32: the VS "
				    "read kVsConst by SS_INDIRECT. The VS constant "
				    "path is the FS's, and SS_DIRECT was its fault "
				    "too." :
				    (spFirst == 3055U) ?
				    "MOVED to NDC (0.5,0.5) with YSCALE +32: the VS "
				    "read kVsConst by SS_INDIRECT. The VS constant "
				    "path is the FS's, and SS_DIRECT was its fault "
				    "too." :
				    (spFirst == 0U) ?
				    "STILL AT THE CORNER. The indirect load did not "
				    "move the vertex, so the VS has a fault the FS "
				    "never had: read w first (141 = both loads in "
				    "the stream), then the VS block's DST_OFF, its "
				    "CONSTLEN, and whether the VS program reads c0." :
				    (spFirst == 2015U) ?
				    "NDC (0,0): the VS c0 read as ZERO." :
				    (spFirst == 3968U) ?
				    "NDC (-31/32,-31/32) with YSCALE -32: a stale "
				    "constant." :
				    "not a pre-registered position -- read row and "
				    "col above.");
			}
		}

		/*
		 * b379 -- and then ask the SMMU, because a dropped
		 * transaction is the one explanation that is invisible to
		 * every instrument used so far. See
		 * op2_smmu_cb_after_draws().
		 */
		op2_smmu_cb_after_draws();

		/*
		 * b381 -- does RB_MODE_CONTROL.GMEM_BYPASS exist on this
		 * chip?
		 *
		 * b380 settled the rasteriser: the RB's own sample counter
		 * moved, so fragments reach it. The store is what fails, and
		 * the one field in the store path that has never been shown
		 * to be implementable is bit 7. b366 tried to probe this
		 * register with 0x8081 and got a "wrong" readback -- but
		 * 0x8081 sets bit 0, which is not a defined field, so that
		 * probe proved nothing about bit 7 and this project has been
		 * assuming the bypass works ever since.
		 *
		 * The test is the one this project trusts: two exact,
		 * disjoint values in a defined-field-only pattern, and the
		 * readback has to track. 0x8080 = GMEM_BYPASS | MARB |
		 * MRT(0); 0x8000 is the same with the bit cleared.
		 *
		 *   bit 7 tracks   the bypass is real, and the store's fault
		 *                  is elsewhere
		 *   bit 7 stuck 0  the RB cannot bypass GMEM on this chip.
		 *                  Every fragment has been landing in GMEM
		 *                  and the target could never have changed --
		 *                  which is why fd3's architecture is GMEM
		 *                  plus RB_COPY_RESOLVE, and why the resolve
		 *                  run is worth finishing rather than parking.
		 *
		 * It runs last, restores 0x8080, and announces itself before
		 * the first write: this is the pipe window, and a probe whose
		 * failure mode is a bus hang has to print before the touch.
		 */
		{
			const uint32_t on = A306_RB_MODE_BYPASS;
			const uint32_t off = A306_RB_MODE_BYPASS & ~(1U << 7);
			uint32_t rOn, rOff, rOn2;

			IOLog("OP2 GPU8916 C3Y: probing RB_MODE_CONTROL.GMEM_BYPASS"
			    " with 0x%08x and 0x%08x\n", on, off);

			op2_wr(fGPU, 0x20c0U * 4U, on);
			op2_barrier();
			rOn = op2_rd(fGPU, 0x20c0U * 4U);
			op2_wr(fGPU, 0x20c0U * 4U, off);
			op2_barrier();
			rOff = op2_rd(fGPU, 0x20c0U * 4U);
			op2_wr(fGPU, 0x20c0U * 4U, on);
			op2_barrier();
			rOn2 = op2_rd(fGPU, 0x20c0U * 4U);

			IOLog("OP2 GPU8916 C3Y: GMEM_BYPASS readback on=0x%08x "
			    "off=0x%08x on2=0x%08x\n", rOn, rOff, rOn2);

			if (((rOn >> 7) & 1U) == 1U && ((rOff >> 7) & 1U) == 0U &&
			    ((rOn2 >> 7) & 1U) == 1U) {
				IOLog("OP2 GPU8916 C3Y: GMEM_BYPASS EXISTS and "
				    "tracks -- the bypass is not the fault, "
				    "and the store is wrong somewhere else.\n");
			} else {
				IOLog("OP2 GPU8916 C3Y: GMEM_BYPASS DOES NOT "
				    "TRACK -- bit 7 does not follow the write, "
				    "so the RB cannot bypass GMEM on this chip "
				    "and every fragment this driver has ever "
				    "produced landed in GMEM. The target could "
				    "never have changed. fd3's architecture -- "
				    "render to GMEM, then RB_COPY_RESOLVE -- is "
				    "the only one available.\n");
			}
		}
pageDone:
		;
	}

	if (gOP2C3Y.firstPixel == ~0U && gOP2C3Y.pagePixel) {
		/*
		 * The ladder found nothing but the page did, so there is no
		 * step index to repeat -- returning here keeps the
		 * confirmation from drawing with a made-up one.
		 */
		return true;
	}
	if (gOP2C3Y.firstPixel == ~0U) {
		IOLog("OP2 GPU8916 C3Y: no step produced a pixel. The ladder "
		    "rules out the five register groups it added; what is left "
		    "is the shader (2b's upload), the target's format, or the "
		    "draw packet itself.\n");
		return false;
	}

	/*
	 * The confirmation. Same code, same state, different address, and the
	 * prediction written down before the measurement: row 31, column 31.
	 *
	 * The step used is max(winner, 1) so the viewport is always at the
	 * pixel centre -- for step 0 that is the one variable added, and for
	 * every other step it is already there. It is deliberately not the last
	 * step: the point of the confirmation is reproducibility, and adding an
	 * untested register to it would make a failure ambiguous again.
	 */
	{
		/*
		 * b359 -- reproduce the rung that produced the pixel, not
		 * "the next one after 0". `firstPixel` is ~0 when nothing
		 * ever landed, and ~0 used to fall through here as a step
		 * index; it is bounded now, because `step` also selects
		 * BUF_BASE's encoding and an out-of-range step would have
		 * turned the confirmation into the bundle by accident.
		 */
		uint32_t step = (gOP2C3Y.firstPixel < 3U) ?
		    gOP2C3Y.firstPixel : 1U;
		uint32_t tgtPhys = tgtBase + A306_D4_STEPS *
		    A306_D4_TGT_STRIDE;
		uint32_t fenceDw0 = A306_D4_FENCE_DW0 + A306_D4_STEPS * 4U;
		uint32_t fenceVal0 = A306_D4_BASE + 1U + A306_D4_STEPS * 4U;
		uint32_t hits, redAt, firstOff, firstVal;
		uint32_t landed, w, idle, start, rpBefore, rpAfter;

		op2_wr(fGPU, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
		IODelay(100);
		op2_barrier();
		idle = op2_gpu_idle(fGPU, 100);
		start = op2_gpu_ring_append(fGPU, 8U * 96U, &rpBefore);
		if (start == ~0U) {
			IOLog("OP2 GPU8916 C3Y: confirm: no room in the ring\n");
			return true;
		}

		w = op2_c3_sysmem_stream(ring + start, statusPhys, step, 1U,
		    tgtPhys, fenceDw0, fenceVal0);
		landed = op2_c3_sysmem_run(fGPU, st32, ring, start + w,
		    fenceDw0, fenceVal0);
		rpAfter = op2_rd(fGPU, AXXX_CP_RB_RPTR);
		gOP2C3Y.confirmLanded = landed;

		op2_flush_dcache((vm_offset_t)(lad + A306_D4_STEPS *
		    A306_D4_WINDOW_DW), A306_D4_TGT_STRIDE);
		op2_c3_sysmem_scan(lad + A306_D4_STEPS * A306_D4_WINDOW_DW,
		    A306_D4_WINDOW_DW, &hits, &redAt, &firstOff, &firstVal);
		gOP2C3Y.confirmHits = hits;
		gOP2C3Y.confirmRedAt = redAt;

		IOLog("OP2 GPU8916 C3Y: confirm (step %u at 0x%08x): idle=%u "
		    "at=%u rptr %u->%u fences %u/4 changed %u "
		    "first %u=0x%08x red %d, predicted %u\n",
		    step, tgtPhys, idle, start, rpBefore, rpAfter, landed,
		    hits, firstOff, firstVal,
		    (redAt == ~0U) ? -1 : (int)redAt,
		    (unsigned)A306_D4_CENTRE_DW);

		if (redAt == A306_D4_CENTRE_DW) {
			IOLog("OP2 GPU8916 C3Y: CONFIRMED -- a second target "
			    "at a different address, the pixel at the "
			    "predicted dword. BUF_BASE is a raw address and "
			    "the viewport is at the pixel centre.\n");
			return true;
		}
		if (redAt != ~0U) {
			IOLog("OP2 GPU8916 C3Y: rendered, but at dw %u not "
			    "%u -- the state is right and the mapping is "
			    "not\n", redAt, (unsigned)A306_D4_CENTRE_DW);
			return true;
		}
		IOLog("OP2 GPU8916 C3Y: the step that worked did not repeat "
		    "at a second address - the first hit was a coincidence or "
		    "the target address matters in a way BUF_BASE does not "
		    "explain\n");
	}

	return true;
}

/*
 * RBBM_STATUS names *which* block is busy, which is the cheapest way to see
 * how far into the 3D pipe a packet got. Bit 0 is "always on", i.e. idle;
 * the rest are per-block busy flags from a3xx.xml's a3xx_rbbm_status enum.
 * Written by hand rather than with snprintf so this file keeps no dependency
 * the rest of it does not already have.
 */
static const char *
op2_gpu8916_busy_names(uint32_t v, char *buf, size_t len)
{
	static const char *const n[32] = {
		[1] = "ME", [2] = "PFP", [14] = "NRT", [15] = "VBIF",
		[16] = "TSE", [17] = "RAS", [18] = "RB", [19] = "PC_DCALL",
		[20] = "PC_VSD", [21] = "VFD", [22] = "VPC", [23] = "UCHE",
		[24] = "SP", [25] = "TPL1", [26] = "MARB", [27] = "VSC",
		[28] = "ARB", [29] = "HLSQ", [30] = "NOHC", [31] = "BUSY",
	};
	size_t o = 0;

	if (len == 0) {
		return buf;
	}
	buf[0] = '\0';
	for (unsigned i = 0; i < 32; i++) {
		const char *p;

		if ((v & (1U << i)) == 0 || n[i] == NULL) {
			continue;
		}
		if (o != 0 && o + 1 < len) {
			buf[o++] = ',';
		}
		for (p = n[i]; *p != '\0' && o + 1 < len; p++) {
			buf[o++] = *p;
		}
		buf[o] = '\0';
	}
	return buf;
}

/*
 * Stage C3, first step: an indirect buffer, and the cheapest honest test of
 * whether the 3D front end is alive.
 *
 * Deliberately NOT a draw. A draw needs HLSQ state uploads, shaders, VSC/GRAS/
 * RB/PC setup and a render target -- hundreds of register writes, every one of
 * them a chance to hang the pipe with no way to tell which one did it. So this
 * boot adds exactly two new things, and each answers one question:
 *
 *   1. CP_INDIRECT_BUFFER  -- does the CP follow a pointer and parse a second
 *      buffer? Proven by memory writes that only exist inside that buffer.
 *
 *   2. CP_EVENT_WRITE(CACHE_FLUSH_TS) -- does the CP complete a flush
 *      handshake with UCHE? This is the first packet in the whole port that
 *      requires a 3D block to answer, which makes it the real C3 threshold.
 *
 * CP_WAIT_FOR_IDLE is left out on purpose. It retires only when the engine
 * reports idle, and we do not yet know that it ever will; a wait packet that
 * never retires would block the ring and destroy the evidence from (1) and (2)
 * in the same boot. One new variable at a time.
 *
 * Results are logged the moment they are known, not batched at the end: if the
 * flush wedges the CP, the log still has the IB result.
 */
bool
OP2GPU8916::drawProbe(void)
{
	gOP2C3.ran = true;

	/*
	 * An IB on a ring that C2 could not prove says nothing -- a missing
	 * write would have two possible causes and no way to separate them.
	 */
	if (!gOP2C2.scratchOk || !gOP2C2.magicSeen) {
		IOLog("OP2 GPU8916 C3: C2 did not prove the ring (exec=%u mem=%u) "
		    "- not submitting an IB\n",
		    gOP2C2.scratchOk ? 1 : 0, gOP2C2.magicSeen ? 1 : 0);
		return false;
	}

	IOPhysicalAddress ibPhys = 0;
	IOPhysicalAddress stPhys = 0;
	fIbVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE, &ibPhys);
	fC3Virt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE, &stPhys);
	if (fIbVirt == NULL || fC3Virt == NULL) {
		IOLog("OP2 GPU8916 C3: contiguous alloc failed (ib=%p st=%p)\n",
		    fIbVirt, fC3Virt);
		return false;
	}
	fIbPhys = ibPhys;
	fC3Phys = stPhys;
	gOP2C3.allocated = true;
	gOP2C3.ibPhys = (uint32_t)ibPhys;
	gOP2C3.statusPhys = (uint32_t)stPhys;

	/*
	 * Pattern pre-fill, for the reason C2 taught: a zeroed page cannot tell
	 * "the GPU wrote 0" from "the GPU wrote nothing", and that blind spot
	 * hid a real packet bug for three boots.
	 */
	uint32_t *st = (uint32_t *)fC3Virt;
	for (uint32_t i = 0; i < PAGE_SIZE / 4; i++) {
		st[i] = A306_C3_FILL;
	}
	memset(fIbVirt, 0xaa, PAGE_SIZE);

	volatile uint32_t *ib = (volatile uint32_t *)fIbVirt;
	uint32_t sp = (uint32_t)stPhys;
	uint32_t n = 0;

	/*
	 * b355 -- CP_ME_INIT, first in the buffer, costing the ring nothing.
	 *
	 * b352 delivered it inline at ring[0] (18 dwords) and it retired;
	 * b353 delivered it through an indirect buffer at ring[0..2] (3
	 * dwords) and it executed. Both boots then lost the 2b state stage,
	 * and b354 -- same three-dword buffer, packet removed -- lost it too.
	 * So the packet was never the problem: any change to the ring's end
	 * pointer before 2b is, because 2b's fixed 16-dword sacrificial head
	 * is only correct when the ring ends at 11.
	 *
	 * This buffer is already submitted by a three-dword ring packet at
	 * ring[5..7], and its dword count is a field in that packet. Growing
	 * it from 15 to 36 dwords therefore costs the ring exactly zero, and
	 * the ring stays byte-for-byte b350's: C2 at ring[0..4], this buffer
	 * at ring[5..7], end pointer 11. 2b then rewinds 11 -> 16 and its
	 * head is correct again.
	 *
	 * Execution order is what the hypothesis needs: CP_ME_INIT runs
	 * before the 3D reachability sweep and before 2b uploads any state,
	 * so every draw in this boot happens with the ME initialised.
	 *
	 * The witness is the packet that follows it. A CP_MEM_WRITE of
	 * A306_ME_INIT_WIT into the C3 status page lands only if the ME
	 * executed CP_ME_INIT and kept going -- C3's own scratch write
	 * ("pre") sits after it and cannot land if this does not.
	 */
	if (A306_RUN_ME_INIT) {
		n = op2_cp_me_init(ib, n);
		ib[n++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
		ib[n++] = sp + A306_ME_INIT_WIT_DW * 4U;
		ib[n++] = A306_ME_INIT_WIT;
	}

	/* 1. register-only: the ME executed a packet inside the IB. */
	ib[n++] = (0U << 30) | (0U << 16) | A3XX_CP_SCRATCH_REG0_DW;
	ib[n++] = A306_C3_SCRATCH;

	/* 2. the IB was parsed and reached memory. */
	ib[n++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ib[n++] = sp + 0;
	ib[n++] = A306_C3_PRE;

	/*
	 * 3. the threshold: the CP must flush, get an ack from UCHE, then write.
	 *    Payload is event, address, value -- the same shape the reference
	 *    uses for its fence (CP_EVENT_WRITE, 3).
	 */
	ib[n++] = cp_type3_packet(CP_EVENT_WRITE_OP, 3);
	ib[n++] = CP_EVENT_CACHE_FLUSH_TS;
	ib[n++] = sp + 8;
	ib[n++] = A306_C3_FLUSH;

	/* 4. did the flush retire, or did the CP stop there? */
	ib[n++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ib[n++] = sp + 4;
	ib[n++] = A306_C3_POST;

	/* 5. and once more, so "stopped at the flush" is its own fact. */
	ib[n++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ib[n++] = sp + 12;
	ib[n++] = A306_C3_ALIVE;

	gOP2C3.ibDwords = n;
	op2_flush_dcache((vm_offset_t)fIbVirt, PAGE_SIZE);
	op2_flush_dcache((vm_offset_t)fC3Virt, PAGE_SIZE);

	/*
	 * Append after C2 rather than rewinding the ring: rewinding means
	 * writing CP_RB_RPTR while the ME is running, and a wrong RPTR is a
	 * silent corruption of the one structure everything else depends on.
	 * gOP2C2.wptrAfter is where C2 published, and C2's memory write landing
	 * proves the CP consumed all of it.
	 */
	uint32_t tail = gOP2C2.wptrAfter;
	if (tail == 0 || tail + 6 > A306_RB_DWORDS) {
		IOLog("OP2 GPU8916 C3: no room after C2 (wptr=%u) - skipping\n",
		    tail);
		return false;
	}
	gOP2C3.ringTail = tail;

	volatile uint32_t *ring = (volatile uint32_t *)fRingVirt;
	uint32_t r = tail;

	ring[r++] = cp_type3_packet(CP_INDIRECT_BUFFER_OP, 2);
	ring[r++] = (uint32_t)ibPhys;
	ring[r++] = n;                    /* dwords, not bytes */

	/*
	 * After the IB, not before it: this write is the ring's own witness
	 * that the CP returned from the indirect buffer and kept going. If the
	 * IB's words land and this one does not, the CP never came back.
	 */
	ring[r++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
	ring[r++] = sp + 16;
	ring[r++] = A306_C3_RINGTAIL;

	op2_flush_dcache((vm_offset_t)fRingVirt, A306_RB_BYTES);

	IOLog("OP2 GPU8916 C3: IB 0x%08x %u dw, status 0x%08x; submit at "
	    "ring[%u] -> WPTR %u\n",
	    gOP2C3.ibPhys, n, gOP2C3.statusPhys, tail, r);

	op2_ring_publish(fGPU, r, "ib");
	/* Plain 0, for the reason C2 documents: a masked clear leaves the ME
	 * halted while the PFP keeps fetching. */
	op2_wr(fGPU, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();

	/*
	 * Poll the last thing the submission writes. 300 ms is generous: the
	 * whole IB is a handful of CP operations and no 3D work.
	 */
	for (uint32_t i = 0; i < 300; i++) {
		op2_flush_dcache((vm_offset_t)fC3Virt, 64);
		if (st[4] == A306_C3_RINGTAIL) {
			break;
		}
		IODelay(1000);
	}

	op2_flush_dcache((vm_offset_t)fC3Virt, 64);
	gOP2C3.pre = st[0];
	gOP2C3.post = st[1];
	gOP2C3.flush = st[2];
	gOP2C3.alive = st[3];
	gOP2C3.ringTailWord = st[4];
	gOP2C3.scratch = op2_rd(fGPU, A3XX_CP_SCRATCH_REG0);
	gOP2C3.rptr = op2_rd(fGPU, AXXX_CP_RB_RPTR);
	gOP2C3.wptr = op2_rd(fGPU, AXXX_CP_RB_WPTR);
	gOP2C3.rbStatus = op2_rd(fGPU, A3XX_RBBM_STATUS);
	gOP2C3.hwFault = op2_rd(fGPU, A3XX_CP_HW_FAULT);
	gOP2C3.intStatus = op2_rd(fGPU, A3XX_RBBM_INT_0_STATUS);
	gOP2C3.ahbError = op2_rd(fGPU, A3XX_RBBM_AHB_ERROR_STATUS);

	/* Logged before the UCHE probe: a reset below must not lose this. */
	IOLog("OP2 GPU8916 C3: scratch=0x%08x pre=0x%08x flush=0x%08x "
	    "post=0x%08x alive=0x%08x ringtail=0x%08x (fill=0x%08x)\n",
	    gOP2C3.scratch, gOP2C3.pre, gOP2C3.flush, gOP2C3.post,
	    gOP2C3.alive, gOP2C3.ringTailWord, A306_C3_FILL);
	/*
	 * b355: the word CP_ME_INIT's own witness packet writes, first in
	 * the same indirect buffer. It landing means the ME executed the init
	 * and carried on into C3's own probe; it missing while `pre` lands is
	 * impossible (pre comes after), and both missing means the init
	 * stopped the ME where nothing had stopped it before.
	 */
	if (A306_RUN_ME_INIT) {
		op2_flush_dcache((vm_offset_t)fC3Virt, PAGE_SIZE);
		IOLog("OP2 GPU8916 C3: b355 me_init witness %u = 0x%08x "
		    "(want 0x%08x) -> %s\n", A306_ME_INIT_WIT_DW,
		    st[A306_ME_INIT_WIT_DW], A306_ME_INIT_WIT,
		    (st[A306_ME_INIT_WIT_DW] == A306_ME_INIT_WIT) ?
		    "CP_ME_INIT EXECUTED" : "CP_ME_INIT DID NOT EXECUTE");
	}
	IOLog("OP2 GPU8916 C3: RPTR=%u WPTR=%u HW_FAULT=0x%08x INT0=0x%08x "
	    "AHB_ERR=0x%08x\n",
	    gOP2C3.rptr, gOP2C3.wptr, gOP2C3.hwFault, gOP2C3.intStatus,
	    gOP2C3.ahbError);
	{
		char busy[96];

		IOLog("OP2 GPU8916 C3: RBBM_STATUS=0x%08x [%s]\n",
		    gOP2C3.rbStatus,
		    op2_gpu8916_busy_names(gOP2C3.rbStatus, busy,
		    sizeof(busy)));
	}

	if (gOP2C3.scratch == A306_C3_SCRATCH && gOP2C3.pre == A306_C3_PRE &&
	    gOP2C3.ringTailWord == A306_C3_RINGTAIL) {
		IOLog("OP2 GPU8916 C3: the CP follows an indirect buffer and "
		    "returns from it - IB addressing and dword sizing are right\n");
	} else if (gOP2C3.pre == A306_C3_PRE) {
		IOLog("OP2 GPU8916 C3: the IB executed but the CP did not come "
		    "back to the ring (ringtail=0x%08x)\n",
		    gOP2C3.ringTailWord);
	} else {
		IOLog("OP2 GPU8916 C3: nothing from inside the IB landed - the "
		    "CP did not parse it\n");
	}

	if (gOP2C3.flush == A306_C3_FLUSH) {
		IOLog("OP2 GPU8916 C3: CACHE_FLUSH_TS retired - the CP completed "
		    "a flush handshake with UCHE, so the 3D front end answers\n");
	} else if (gOP2C3.post == A306_C3_POST) {
		IOLog("OP2 GPU8916 C3: the flush did NOT retire but the CP kept "
		    "running - the event was dropped, not fatal\n");
	} else {
		IOLog("OP2 GPU8916 C3: the CP stopped at the flush (post=0x%08x "
		    "alive=0x%08x) - CACHE_FLUSH_TS wedges this pipe, as it did "
		    "on the reference's a4xx before 3D init\n",
		    gOP2C3.post, gOP2C3.alive);
	}

	/*
	 * The CPU-side UCHE invalidate. Weaker evidence than the flush -- it
	 * proves the block answers register writes, not that the CP can talk
	 * to it -- but independent, and it is the mechanism a3xx actually uses
	 * for cache maintenance (fd3_emit_cache_flush), so it has to work
	 * before any draw can.
	 */
	gOP2C3.ucheInv0Before = op2_rd(fGPU, A3XX_UCHE_CACHE_INVALIDATE0);
	gOP2C3.ucheInv1Before = op2_rd(fGPU, A3XX_UCHE_CACHE_INVALIDATE1);
	op2_wr(fGPU, A3XX_UCHE_CACHE_INVALIDATE0, 0);
	op2_wr(fGPU, A3XX_UCHE_CACHE_INVALIDATE1,
	    A3XX_UCHE_INV1_OPCODE_INVALIDATE | A3XX_UCHE_INV1_ENTIRE_CACHE);
	IODelay(100);
	gOP2C3.ucheInv0After = op2_rd(fGPU, A3XX_UCHE_CACHE_INVALIDATE0);
	gOP2C3.ucheInv1After = op2_rd(fGPU, A3XX_UCHE_CACHE_INVALIDATE1);
	gOP2C3.ucheModeCtl = op2_rd(fGPU, A3XX_UCHE_CACHE_MODE_CTL);
	IOLog("OP2 GPU8916 C3: UCHE inv0 0x%08x -> 0x%08x, inv1 0x%08x -> "
	    "0x%08x, mode_ctl=0x%08x\n",
	    gOP2C3.ucheInv0Before, gOP2C3.ucheInv0After,
	    gOP2C3.ucheInv1Before, gOP2C3.ucheInv1After,
	    gOP2C3.ucheModeCtl);

	return gOP2C3.pre == A306_C3_PRE && gOP2C3.ringTailWord == A306_C3_RINGTAIL;
}

/*
 * Stage C3 step 2, prerequisite: which 3D blocks actually answer?
 *
 * Before pushing a draw through VSC/GRAS/RB/HLSQ/SP, it is worth knowing which
 * of them are reachable at all. A draw that hangs says nothing about *where*,
 * and we have no hang recovery yet (that is C4). This sweep answers the
 * question without drawing anything.
 *
 * The probe is a write of a distinctive value followed by a read back, on one
 * register per block. Chosen so the probe itself is harmless:
 *
 *   - most blocks expose PERFCOUNTER0_SELECT, which exists only to choose what
 *     a counter counts. Writing it cannot affect rendering.
 *   - VSC and TPL1 have no perfcounter select in the control window, so they
 *     use a real config register instead (VSC_BIN_SIZE, TPL1_TP_VS_TEX_OFFSET).
 *     The original value is restored afterwards.
 *
 * RBBM goes first as a POSITIVE CONTROL. RBBM is known alive -- stage A reads
 * its identity registers -- so if RBBM's own probe does not read back, the
 * technique is wrong and every other "dead" verdict must be thrown away rather
 * than believed. A null result that cannot be distinguished from a broken
 * instrument is how b285/b286 wasted two boots.
 *
 * The control is CP_SCRATCH_REG0, not a perfcounter select, because b295
 * showed why: perfcounter select registers implement only their low bits, so
 * writing 0x5a5a0001 reads back 0x00000001. An equality test against the full
 * 32-bit write therefore reports every healthy block as dead -- which is
 * exactly what b295 did, for all eleven of them. The tell was that each read
 * back the *low half of what was written*: a dead block cannot echo anything.
 *
 * So the test is now width-agnostic: write three different small values and
 * require the readback to take more than one of them. That works for a 1-bit
 * field and for a full 32-bit register alike, and it cannot be satisfied by a
 * register that ignores writes.
 */
struct op2_pipe_block {
	const char *name;
	uint32_t    dw;      /* register offset in DWORDS */
};

static const struct op2_pipe_block kPipeBlocks[] = {
	{ "VSC",  0x0c01U },   /* VSC_BIN_SIZE                                */
	{ "PC",   0x0c48U },
	{ "GRAS", 0x0c88U },
	{ "RB",   0x0cc6U },
	{ "HLSQ", 0x0e00U },
	{ "SP",   0x0ec4U },
	{ "VFD",  0x0e44U },
	{ "VPC",  0x0e64U },
	{ "UCHE", 0x0e84U },
	{ "TP",   0x0f04U },
	/*
	 * The pipe window (dwords >= 0x2000, bytes >= 0x8000) is deliberately
	 * absent. b295 read TPL1 dw 0x2340 and survived a full boot; b296 and
	 * b297 both reset the SoC at the same entry with a different write
	 * sequence (5, 2, 0 instead of one value). So the hazard there is
	 * value- or sequence-dependent and not understood, and it is not worth
	 * more boots: the draw programs those registers through the CP as
	 * type-0 packets, which is how freedreno does it, so the CPU never
	 * needs this aperture. Revisit only with a dedicated run.
	 */
};

static struct {
	bool     ran;
	bool     controlOk;    /* CP_SCRATCH_REG0 took a full 32-bit value    */
	uint32_t alive;        /* one bit per entry in kPipeBlocks            */
	uint32_t total;
	uint32_t rbbmAfter;
} gOP2C4;

bool
OP2GPU8916::pipeProbe(void)
{
	const uint32_t count = sizeof(kPipeBlocks) / sizeof(kPipeBlocks[0]);

	gOP2C4.ran = true;
	gOP2C4.total = count;
	gOP2C4.alive = 0;

	/*
	 * Control first. CP_SCRATCH_REG0 is full-width and already proven
	 * writable by C2's execution probe, so it tests the instrument, not
	 * the pipe.
	 */
	{
		uint32_t save = op2_rd(fGPU, A3XX_CP_SCRATCH_REG0);

		op2_wr(fGPU, A3XX_CP_SCRATCH_REG0, 0xa5a5c3c3U);
		op2_barrier();
		gOP2C4.controlOk =
		    (op2_rd(fGPU, A3XX_CP_SCRATCH_REG0) == 0xa5a5c3c3U);
		op2_wr(fGPU, A3XX_CP_SCRATCH_REG0, save);
	}
	IOLog("OP2 GPU8916 C4: control CP_SCRATCH_REG0 %s\n",
	    gOP2C4.controlOk ? "read back a full 32-bit value" :
	    "did NOT read back - the probe method is void");

	IOLog("OP2 GPU8916 C4: 3D block reachability sweep, %u blocks\n", count);

	for (uint32_t i = 0; i < count; i++) {
		uint32_t off = kPipeBlocks[i].dw * 4;
		uint32_t before;
		uint32_t r5, r2, r0;
		bool tracks;

		/*
		 * Announce before touching anything in the pipe window
		 * (dwords >= 0x2000, bytes >= 0x8000). b296 died with the
		 * console cut mid-line, which cannot tell "the last line was
		 * truncated" from "the next access killed it" -- so the line
		 * before the touch is what makes the culprit nameable.
		 */
		if (kPipeBlocks[i].dw >= 0x2000U) {
			IOLog("OP2 GPU8916 C4: touching pipe window %s dw 0x%04x\n",
			    kPipeBlocks[i].name, kPipeBlocks[i].dw);
		}

		before = op2_rd(fGPU, off);

		/*
		 * Three writes, three reads. If the block is not answering,
		 * all three read the same thing (usually 0) and there is
		 * nothing to track.
		 */
		op2_wr(fGPU, off, 0x5U);
		op2_barrier();
		r5 = op2_rd(fGPU, off);
		op2_wr(fGPU, off, 0x2U);
		op2_barrier();
		r2 = op2_rd(fGPU, off);
		op2_wr(fGPU, off, 0x0U);
		op2_barrier();
		r0 = op2_rd(fGPU, off);
		op2_wr(fGPU, off, before);      /* leave the block as we found it */

		tracks = (r5 != r2) || (r2 != r0);
		if (tracks) {
			gOP2C4.alive |= (1U << i);
		}
		IOLog("OP2 GPU8916 C4: %s dw 0x%04x was=0x%08x "
		    "w5->0x%x w2->0x%x w0->0x%x %s\n",
		    kPipeBlocks[i].name, kPipeBlocks[i].dw, before,
		    r5, r2, r0, tracks ? "REACHABLE" : "no readback");
	}

	gOP2C4.rbbmAfter = op2_rd(fGPU, A3XX_RBBM_STATUS);
	{
		char busy[96];

		IOLog("OP2 GPU8916 C4: sweep done, %u/%u reachable, RBBM_STATUS="
		    "0x%08x [%s]\n",
		    (uint32_t)__builtin_popcount(gOP2C4.alive), count,
		    gOP2C4.rbbmAfter,
		    op2_gpu8916_busy_names(gOP2C4.rbbmAfter, busy,
		    sizeof(busy)));
	}

	/*
	 * The control decides whether the rest means anything.
	 */
	if (!gOP2C4.controlOk) {
		IOLog("OP2 GPU8916 C4: control failed - do not read the "
		    "verdicts above\n");
		return false;
	}

	return gOP2C4.alive == ((1U << count) - 1U);
}

/*
 * Re-print the result every minute, for the reason in gOP2GPUResult's
 * comment: the ring keeps its tail, so this is the only way the numbers are
 * still in the log when the capture happens at the cap.
 */
static void
op2_gpu8916_report_thread(__unused void *param, __unused wait_result_t wr)
{
	for (;;) {
		IOSleep(60000);
		if (!gOP2GPUResult.ran) {
			continue;
		}
		IOLog("OP2 GPU8916 alive: powered=%u gdscr=0x%08x clk=%u/%u "
		    "hwv=0x%08x rel=0x%08x cfg=0x%08x status=0x%08x hi_busy=%u "
		    "ahb_err=0x%08x\n",
		    gOP2GPUResult.powered ? 1 : 0, gOP2GPUResult.gdscr,
		    gOP2GPUResult.clockSrc, gOP2GPUResult.clockDiv,
		    gOP2GPUResult.hwVersion, gOP2GPUResult.hwRelease,
		    gOP2GPUResult.hwConfig, gOP2GPUResult.status,
		    (gOP2GPUResult.status & RBBM_STATUS_ALWAYS_ON) ? 1 : 0,
		    gOP2GPUResult.ahbError);
		if (gOP2GPUResult.hwInited) {
			IOLog("OP2 GPU8916 B: inited=1 prot=%u/%u ucode_bad=%u/%u "
			    "qthresh=0x%08x cpdbg=0x%08x me=0x%08x hwfault=0x%08x\n",
			    gOP2GPUResult.protOk, gOP2GPUResult.protWant,
			    gOP2GPUResult.ucodeBad, gOP2GPUResult.ucodeWant,
			    gOP2GPUResult.qthresh, gOP2GPUResult.cpDebug,
			    gOP2GPUResult.meCntlAfter, gOP2GPUResult.hwFault);
		} else {
			IOLog("OP2 GPU8916 B: inited=0 fail=%u me=0x%08x "
			    "(0=none 1=soft reset 2=ME not halted)\n",
			    gOP2GPUResult.failCode, gOP2GPUResult.meCntlAfter);
		}
		if (gOP2TZ.ran) {
			IOLog("OP2 GPU8916 TZ: avail=%u rc=%d ver=0x%08x rc=%d "
			    "ptbl=%u/%u rc=%d\n",
			    gOP2TZ.avail, gOP2TZ.rcAvail, gOP2TZ.ver,
			    gOP2TZ.rcVer, gOP2TZ.ptblSize, gOP2TZ.ptblStatus,
			    gOP2TZ.rcPtbl);
		}
		if (gOP2TZ.secRan) {
			IOLog("OP2 GPU8916 SEC: pool=0x%08x/%u init_rc=%d "
			    "init_ret=%u sec0=%d/%u sec1=%d/%u\n",
			    gOP2TZ.poolPhys, gOP2TZ.poolSize, gOP2TZ.rcInit,
			    gOP2TZ.initRet, gOP2TZ.rcSec[0], gOP2TZ.secRet[0],
			    gOP2TZ.rcSec[1], gOP2TZ.secRet[1]);
		}
		if (gOP2TZ.cbRan) {
			IOLog("OP2 GPU8916 CB: sctlr0=0x%08x sctlr1=0x%08x "
			    "ttbr0_0=0x%08x ttbr0_1=0x%08x fsr0=0x%08x fsr1=0x%08x\n",
			    gOP2TZ.cbSctlr[0], gOP2TZ.cbSctlr[1],
			    gOP2TZ.cbTtbr0[0], gOP2TZ.cbTtbr0[1],
			    gOP2TZ.cbFsr[0], gOP2TZ.cbFsr[1]);
		}
		if (gOP2C2.ran) {
			IOLog("OP2 GPU8916 C2: alloc=%u ring=0x%08x status=0x%08x "
			    "rb=0x%08x/0x%08x me=0x%08x exec=%u scratch=0x%08x "
			    "mem=%u word=0x%08x rptr=%u wptr=%u fault=0x%08x "
			    "vbif=0x%08x/0x%08x/0x%08x\n",
			    gOP2C2.allocated ? 1 : 0, gOP2C2.ringPhys,
			    gOP2C2.statusPhys, gOP2C2.rbBase, gOP2C2.rbCntl,
			    gOP2C2.meCntlAfter, gOP2C2.scratchOk ? 1 : 0,
			    gOP2C2.scratchValue, gOP2C2.magicSeen ? 1 : 0,
			    gOP2C2.statusWord, gOP2C2.rptrAfter,
			    gOP2C2.wptrAfter, gOP2C2.hwFault,
			    gOP2C2.vbifClkon, gOP2C2.vbifGateOffWr,
			    gOP2C2.vbifArbCtl);
		}
		if (gOP2C3.ran) {
			IOLog("OP2 GPU8916 C3: ib=0x%08x/%u dw tail=%u "
			    "scratch=0x%08x pre=0x%08x flush=0x%08x "
			    "post=0x%08x alive=0x%08x ringtail=0x%08x "
			    "rptr=%u wptr=%u rbbm=0x%08x fault=0x%08x\n",
			    gOP2C3.ibPhys, gOP2C3.ibDwords, gOP2C3.ringTail,
			    gOP2C3.scratch, gOP2C3.pre, gOP2C3.flush,
			    gOP2C3.post, gOP2C3.alive, gOP2C3.ringTailWord,
			    gOP2C3.rptr, gOP2C3.wptr, gOP2C3.rbStatus,
			    gOP2C3.hwFault);
		}
		if (gOP2C4.ran) {
			IOLog("OP2 GPU8916 C4: pipe reachable=%u/%u mask=0x%03x "
			    "rbbm=0x%08x\n",
			    (uint32_t)__builtin_popcount(gOP2C4.alive),
			    gOP2C4.total, gOP2C4.alive, gOP2C4.rbbmAfter);
		}
		if (gOP2C3S.ran) {
			IOLog("OP2 GPU8916 C3S: ring[%u..%u] fences %u/%u "
			    "alive=0x%08x hlsqctl=0x%08x vsfs=0x%08x "
			    "spcfg=0x%08x vssh=0x%08x vsc=0x%08x fssh=0x%08x "
			    "fsc=0x%08x rptr=%u rbbm=0x%08x fault=0x%08x\n",
			    gOP2C3S.ringStart, gOP2C3S.ringEnd, gOP2C3S.landed,
			    A306_S2_FENCES, gOP2C3S.fences[0], gOP2C3S.fences[1],
			    gOP2C3S.fences[2], gOP2C3S.fences[3],
			    gOP2C3S.fences[4], gOP2C3S.fences[5],
			    gOP2C3S.fences[6], gOP2C3S.fences[7],
			    gOP2C3S.rptr, gOP2C3S.rbStatus, gOP2C3S.hwFault);
		}
	}
}

static void
op2_gpu8916_start_reporter(void)
{
	thread_t th = THREAD_NULL;
	if (kernel_thread_start(op2_gpu8916_report_thread, NULL,
	    &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		IOLog("OP2 GPU8916: reporter thread failed; the result will "
		    "only be in the log's early part\n");
	}
}

bool
OP2GPU8916::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}

	gOP2GPU8916Instance = this;

	/*
	 * b588 -- the draw lock exists before anything can draw. It is allocated
	 * here and nowhere else so the pointer itself is never raced: `start()`
	 * runs before any method call and before the framebuffer's first vsync,
	 * and both draw paths refuse to run without an instance.
	 */
	if (gOP2DrawLock == NULL) {
		gOP2DrawLock = IOLockAlloc();
		IOLog("OP2 GPU8916 F4b-2b: b588 DRAW LOCK %s -- one draw at a "
		    "time, plugin and framebuffer together\n",
		    (gOP2DrawLock != NULL) ? "allocated" : "FAILED TO ALLOCATE");
	}

	/*
	 * op2_gpu is a bitmask: 1 = run the probe, +2 = RBBM tuning/CP_PROTECT,
	 * +4 = VBIF. Parsed here so both programBlock() and hwInit() read one
	 * value, and so a test costs an argument change rather than a rebuild.
	 */
	fFlags = 0;
	PE_parse_boot_argn("op2_gpu", &fFlags, sizeof(fFlags));
	IOLog("OP2 GPU8916: op2_gpu=0x%x (probe=%u tune=%u vbif=%u tz=%u "
	    "sec=%u cb=%u ring=%u state=%u draw=%u point=%u sysmem=%u ib=%u "
	    "pipe=%u)\n",
	    fFlags, (fFlags & OP2_GPU_FLAG_ON) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_TUNE) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_VBIF) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_TZ) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_SEC) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_CB) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_RING) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_STATE) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_DRAW) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_POINT) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_SYSMEM) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_IB) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_PIPE) ? 1 : 0);

	/*
	 * b621 -- the marker stays HERE, and for b618's reason: an identity line
	 * that only prints when the experiment succeeds is not an identity check.
	 * It is unconditional and comes up at init, before any draw.
	 *
	 * b624 -- THE BUILD CHANGES NOTHING THE GPU DOES. b623 established that
	 * the varying set wedges the pipe and that l[0] is not zero without it;
	 * what is unanswered is whether the value VARIES ACROSS THE BAND or is
	 * constant within a draw. The photograph says no gradient, and a
	 * photograph is a witness of presence, not of a level. So b624 adds a
	 * READER: the band probe prints the dword at the left edge, the middle
	 * and the right edge of every row it samples. Flat gives three equal
	 * numbers; a ramp gives three different ones. Same draw, same program,
	 * same state -- the state line below is b623's, unchanged, because the
	 * varying set is unchanged.
	 */
	IOLog("OP2 GPU8916 F4b-2b: b626 CTRL-COLUMNS -- the varying set is b623's "
	    "and the FS reads l[8]; the control histogram now carries row0 and "
	    "rowmid left/mid/right\n");

	fGCC = (volatile uint32_t *)ml_io_map(GCC_OXILI_PHYS, GCC_OXILI_SIZE);
	fBimc = (volatile uint32_t *)ml_io_map(GCC_BIMC_PHYS, GCC_BIMC_SIZE);
	fGccTop = (volatile uint32_t *)ml_io_map(GCC_TOP_PHYS, GCC_TOP_SIZE);
	fGPU = (volatile uint32_t *)ml_io_map(ADRENO_PHYS, ADRENO_SIZE);
	if (fGCC == NULL || fBimc == NULL || fGccTop == NULL || fGPU == NULL) {
		IOLog("OP2 GPU8916: mmio map failed (gcc=%p bimc=%p top=%p "
		    "gpu=%p)\n", fGCC, fBimc, fGccTop, fGPU);
		return false;
	}
	IOLog("OP2 GPU8916: GCC oxili @0x%llx, kgsl_3d0 @0x%llx mapped\n",
	    GCC_OXILI_PHYS, ADRENO_PHYS);

	if (!powerOnGDSC()) {
		/*
		 * Leave the GPU untouched: nothing below is safe. Still start
		 * the timer, so "the domain never came up" is visible in the
		 * captured tail and not just in a line from t=2 s.
		 */
		gOP2GPUResult.ran = true;
		op2_gpu8916_start_reporter();
		return false;
	}

	/*
	 * AHB first: it is the clock the register interface itself runs on, so
	 * every read that follows depends on it. Then the core.
	 */
	bool ok = enableBranch(fGCC, GCC_OXILI_AHB_CBCR, "oxili_ahb");
	ok = enableBranch(fGCC, GCC_OXILI_GFX3D_CBCR, "oxili_gfx3d") && ok;

	reportClock();
	if (ok) {
		reportIdentity();
		bool b = hwInit();
		IOLog("OP2 GPU8916: stage B %s\n", b ? "complete" : "failed");
		/*
		 * C2 first, and OUTSIDE the TZ block (b496).
		 *
		 * The ring needs one thing from the secure world: a measurement
		 * of whether the GPU's context banks translate. That used to be
		 * expressed by nesting RING inside `if (fFlags & TZ)`, which made
		 * a boot flag that reads `ring=1` a lie whenever TZ was clear --
		 * and, because the nested guard had no `else`, printed nothing at
		 * all. ringStart() now obtains the measurement itself
		 * (ensureBypass()), so the flag means exactly what it says.
		 *
		 * Ordering is still load-bearing: everything below appends to this
		 * ring, so C2 must precede it.
		 */
		if (fFlags & OP2_GPU_FLAG_RING) {
			if (ringStart()) {
				/*
				 * b506 -- the draw from the kernel, before the
				 * plugin. See drawBootProbe() in the header:
				 * every draw that hangs runs inside the plugin,
				 * every draw ever measured producing fragments
				 * ran here, and this is the only way to vary
				 * that without varying the stream.
				 *
				 * b506's RESULT: it hangs here too, with no
				 * plugin in the process --
				 *
				 *   F4b BOOT: BEFORE THE PLUGIN fences 3/4
				 *       tail wait=0 zpass=0 flush=0
				 *       changed 0/4096 first 0xcdcdcdcd
				 *
				 * identical to the plugin's 41 submissions. So
				 * the plugin is exonerated and the difference
				 * from b380's fragment-producing ladder is
				 * somewhere else.
				 *
				 * b507 gates this on TZ being clear, because
				 * the one remaining candidate is the STATE
				 * ladder itself: stateProbe() lives inside the
				 * TZ block and behind OP2_GPU_FLAG_STATE, so a
				 * `metal=2` boot (0x41) can never reach the
				 * configuration that produced fragments. With
				 * TZ set, this probe must stand aside or it
				 * wedges the pipe before the ladder can run.
				 */
				if (!(fFlags & OP2_GPU_FLAG_TZ)) {
					(void)OP2GPU8916::drawBootProbe();
				}
			}
		}
		/*
		 * TZ after C2: the ring's results are already recorded, so if the
		 * secure world does something unexpected the earlier evidence
		 * survives.
		 */
		if (fFlags & OP2_GPU_FLAG_TZ) {
			op2_gpu8916_probe_tz();
			/* Only if ensureBypass() has not already done it. */
			if ((fFlags & OP2_GPU_FLAG_SEC) && !gOP2TZ.secRan) {
				op2_gpu8916_sec_setup();
			}
			if ((fFlags & OP2_GPU_FLAG_CB) && !gOP2TZ.cbRan) {
				/*
				 * The SMMU's own clocks before any context-bank
				 * read. Without them the read hangs the bus and
				 * the SoC resets -- measured on b283, where the
				 * log stopped mid-line at exactly this point.
				 * This lives here rather than in read_cb()
				 * because enableVoted() is a member and that
				 * function is file-static.
				 */
				if (enableVoted(GCC_VOTED_ENABLE,
				    GCC_SMMU_CFG_MASK, GCC_SMMU_CFG_HALT,
				    "smmu_cfg") &&
				    enableVoted(GCC_VOTED_ENABLE,
				    GCC_GFX_TCU_MASK, GCC_GFX_TCU_HALT,
				    "gfx_tcu")) {
					op2_gpu8916_read_cb();
				} else {
					IOLog("OP2 GPU8916: SMMU clocks not "
					    "running - NOT reading the context "
					    "banks\n");
				}
			}
			/*
			 * C3 depends on C2 having proved the ring, and says so
			 * itself rather than silently producing a null result.
			 */
			if (fFlags & OP2_GPU_FLAG_IB) {
				drawProbe();
			}
			/*
			 * Independent of C2/C3: this only reads and writes
			 * registers, so it is worth running even if the ring
			 * never came up.
			 */
			if (fFlags & OP2_GPU_FLAG_PIPE) {
				pipeProbe();
			}
			/*
			 * Appends to the C2 ring, so it runs after ringStart()
			 * and refuses if that submission did not land.
			 */
			if (fFlags & OP2_GPU_FLAG_STATE) {
				stateProbe();
			}
			/*
			 * 2c programs the draw state on top of 2b's upload
			 * chain, and refuses on its own if that did not retire.
			 */
			if (fFlags & OP2_GPU_FLAG_DRAW) {
				drawState();
			}
			/*
			 * 2d draws one point into system memory on top of 2c's
			 * target configuration, and refuses if that did not
			 * land.
			 */
			if (fFlags & OP2_GPU_FLAG_POINT) {
				drawPoint();
			}
			/*
			 * 2e is the same question asked as a ladder: seven draws,
			 * one register group apart, each read back before the
			 * next one runs. Its step 0 is 2d's stream verbatim, so
			 * it is not run on top of 2d.
			 */
			if (fFlags & OP2_GPU_FLAG_SYSMEM) {
				drawSysmem();
			}
		}
	} else {
		IOLog("OP2 GPU8916: a branch clock stayed halted - not reading the core\n");
	}

	gOP2GPUResult.ran = true;
	op2_gpu8916_start_reporter();

	setProperty("DeviceName", "Qualcomm Adreno 306");
	setProperty("ChipID", 0x03000600, 32);   /* vivo.dtb qcom,chipid */
	setProperty("GPUModel", "Adreno 306");
	setProperty("IOClass", "OP2GPU");        /* the name the userland looks up */
	registerService();
	IOLog("OP2 GPU8916: stage A %s, service published as OP2GPU\n",
	    ok ? "complete" : "incomplete");
	return true;
}

/*
 * F4, first increment -- A FILL THAT PROVES THE PLUMBING (docs/11 §8).
 *
 * The ladder's F4 test is "the fence completes, rptr advances, and a known
 * fill value appears in the surface". Everything in that sentence is a link in
 * a chain that has never been closed end to end:
 *
 *   userspace names a surface by id  (F3, b495: IOSurfaceGetID)
 *   the kernel resolves it to a phys (OP2Surface's memory descriptor)
 *   the CP writes through that phys  (the ring, C2)
 *   a fence retires                  (CP_MEM_WRITE into the status page)
 *   the CPU reads the same surface   (kernelAddress + invalidate)
 *
 * A draw would test all of that AND a shader, a state group, a geometry and a
 * rasteriser -- five more things that can fail, each of which would look like
 * "the fill did not land". So this submits the smallest stream that can move
 * bytes: single-word CP_MEM_WRITE packets, nothing else.
 *
 * WHY ONE WORD PER PACKET, which is three dwords of ring each:
 * `cp_type3_packet(CP_MEM_WRITE_OP, 2)` followed by (address, value) is the
 * shape every fence in this file uses, and those land on every boot -- it is
 * the one packet whose count field is proved against silicon. A multi-word
 * write would be three times cheaper in ring space and is NOT proved: the
 * count field's unit for this opcode is exactly the kind of thing that is
 * silent in both directions (see op2_c3_fence's note on dword vs byte
 * addressing). 2048 words therefore costs 6,156 ring dwords of a 16,384-dword
 * ring, and the wrap logic already handles the rest.
 *
 * The fences are the same four the draw ladder uses, at a dword window
 * (800..803) no other experiment touches -- fences live at 48..108, counters
 * at 384 -- so a stale value from an earlier boot-time test cannot be mistaken
 * for this submission's.
 */
#define A306_FILL_MAX_WORDS     2048U
#define A306_FILL_FENCE_DW      800U

static uint32_t gOP2FillSeq;

/*
 * Wait until the CP has walked everything already published.
 *
 * b497 measured what a fixed wait costs. op2_c3_wait_idle() polls
 * CP_ME_CNTL.BUSY for 20 ms -- the right bound for the draw ladder's ~100-dword
 * streams, and far too short for a multi-thousand-dword fill. So chunk 1 was
 * appended into a ring the CP was still walking: it reported `fences 0/4` and
 * its data never appeared, and chunk 2 then found no room and was refused. The
 * fill that DID land was the only one submitted to an idle CP.
 *
 * The bound therefore scales with the outstanding dwords, with a floor so an
 * empty ring is free. RPTR == WPTR is the right predicate: every submission
 * publishes WPTR after its packets are in place, so equality after a submit
 * means "walked".
 *
 * NOTE ON THE RATE (b499): the "~0.24 ms per word" this comment used to quote
 * came from b497, where the fence packets had been written out of range and the
 * published WPTR was far beyond the ring -- so the CP was chasing a bogus
 * pointer and the wait measured the bug, not the bus. With the cursor fixed,
 * b499 measured 256 words in 0.3-13 ms. The scaling below is therefore a
 * generous upper bound, which is the safe direction for a drain.
 */
static bool
op2_fill_drain(volatile uint32_t *gpu, uint32_t budgetMs)
{
	uint32_t i;

	if (budgetMs < 100U) {
		budgetMs = 100U;
	}
	for (i = 0; i < budgetMs; i++) {
		if (op2_rd(gpu, AXXX_CP_RB_RPTR) == op2_rd(gpu, AXXX_CP_RB_WPTR)) {
			return true;
		}
		IODelay(1000);
	}
	return false;
}

bool
OP2GPU8916::fillSurface(uint32_t id, uint32_t offset, uint32_t words,
    uint32_t pattern, FillResult *out)
{
	volatile uint32_t *gpu;
	uint32_t *ring, *st32, *kb;
	uint32_t statusPhys, tgt, need, start, at, landed, rp = 0;
	uint32_t i, bad = 0, fenceVal, pad = 0;
	uint64_t phys, t0, t1;
	IOPhysicalLength segLen = 0;
	OP2Surface *s;

	if (out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	if (gOP2GPU8916Instance == NULL || gOP2GPU8916Instance->fGPU == NULL) {
		IOLog("OP2 GPU8916 F4: no GPU instance - cannot submit\n");
		return false;
	}
	/*
	 * No ring, no submission -- but the ring is startable HERE.
	 *
	 * The boot flag is a convenience, not a requirement: a submit is the
	 * moment the ring is actually needed, so if it is not up yet, start it
	 * now and let the log say which path did. b496's failure was invisible
	 * precisely because nothing in this chain printed why it gave up.
	 */
	if (!gOP2C2.ran) {
		/*
		 * `ran` is the single authority: it means the CP is pointed at a
		 * ring that exists. ringStart()'s return value is its own
		 * self-proof (scratch + magic), which is a different question --
		 * if the proof failed the boot log says so, and the fences below
		 * will report this fill on its own terms rather than inheriting
		 * a verdict about two other packets.
		 */
		(void)gOP2GPU8916Instance->ringStart();
		if (!gOP2C2.ran) {
			IOLog("OP2 GPU8916 F4: ring is not up and cannot be "
			    "started - refusing the submit\n");
			return false;
		}
	}
	if (words == 0) {
		IOLog("OP2 GPU8916 F4: zero words is not a fill\n");
		return false;
	}
	if (words > A306_FILL_MAX_WORDS) {
		words = A306_FILL_MAX_WORDS;
	}

	s = op2_surface_copy(id);
	if (s == NULL) {
		IOLog("OP2 GPU8916 F4: no surface with id %u\n", id);
		return false;
	}
	if (s->memory == NULL) {
		IOLog("OP2 GPU8916 F4: surface %u has no memory descriptor\n", id);
		s->release();
		return false;
	}
	phys = (uint64_t)s->memory->getPhysicalSegment(0, &segLen);
	if (phys == 0 || offset + (uint64_t)words * 4U > segLen) {
		IOLog("OP2 GPU8916 F4: surface %u phys 0x%llx seg 0x%llx cannot "
		    "hold off %u + %u words\n", id, phys, (uint64_t)segLen,
		    offset, words);
		s->release();
		return false;
	}
	tgt = (uint32_t)phys + offset;

	gpu = gOP2GPU8916Instance->fGPU;
	ring = (uint32_t *)gOP2GPU8916Instance->fRingVirt;
	st32 = (uint32_t *)gOP2GPU8916Instance->fStatusVirt;
	statusPhys = (uint32_t)gOP2GPU8916Instance->fStatusPhys;
	if (ring == NULL || st32 == NULL || statusPhys == 0) {
		IOLog("OP2 GPU8916 F4: ring=%p status=%p phys=0x%08x - the ring "
		    "was never allocated\n", ring, st32, statusPhys);
		s->release();
		return false;
	}

	/* three dwords per word written, plus four fences of three */
	need = 3U * words + 12U;

	/*
	 * The CP must be caught up before this stream is appended, and the wait
	 * has to know how much work it is waiting for (see op2_fill_drain).
	 * A drain that fails is not fatal: the append below still either fits
	 * or refuses honestly, and the fences report the truth either way.
	 */
	(void)op2_c3_wait_idle(gpu);
	if (!op2_fill_drain(gpu, words / 2U)) {
		IOLog("OP2 GPU8916 F4: CP did not catch up within %u ms "
		    "(RPTR=%u WPTR=%u) - appending anyway\n", words / 2U,
		    op2_rd(gpu, AXXX_CP_RB_RPTR), op2_rd(gpu, AXXX_CP_RB_WPTR));
	}
	(void)op2_c3_ensure_room(gpu, ring, need, &pad);
	start = op2_gpu_ring_append(gpu, need, &rp);
	if (start == ~0U) {
		/* The append says "ring full" itself; do not pretend it ran. */
		IOLog("OP2 GPU8916 F4: ring full (need %u dwords, ring %u)\n",
		    need, A306_RB_CP_DWORDS);
		s->release();
		return false;
	}

	/*
	 * ONE ABSOLUTE CURSOR, and this is the b498 bug.
	 *
	 * op2_c3_fence(ring, w, ...) takes an index into `ring`, not an offset,
	 * and returns the next index. The first version of this loop wrote
	 *
	 *     w = op2_c3_fence(ring, start + w, ...)
	 *
	 * with `w` RELATIVE, so after the first call `w` held an absolute index
	 * and the second call added `start` to it again. With start == 0 that
	 * is correct by accident -- which is exactly why b497 landed chunk 0
	 * and nothing else, and why the fault looked like a timeout. With
	 * start == 6156 the third fence was written at 6156 + 18459 = 24615,
	 * i.e. 32 KB PAST the end of a 64 KB ring, and the published WPTR
	 * became 30777 on a 16384-dword ring. b498 then read back
	 * `RPTR=27008 WPTR=37061`, refused the next append as ring-full, and
	 * every later fill returned ok 0.
	 *
	 * A relative index and an absolute index differ only when the start is
	 * not zero, so a test whose first submission starts at 0 cannot see the
	 * difference. `at` is absolute from here to the end of the function.
	 */
	at = start;
	for (i = 0; i < words; i++) {
		ring[at++] = cp_type3_packet(CP_MEM_WRITE_OP, 2);
		ring[at++] = tgt + i * 4U;
		ring[at++] = pattern;
	}

	/*
	 * A unique value per submission. The status page is pre-filled with a
	 * pattern at ring start, so a constant here would match a stale dword
	 * and report a fence that never landed -- the one way to turn a wedged
	 * pipe into a clean verdict.
	 */
	fenceVal = 0x40000000U | ((gOP2FillSeq++ & 0x0fffffffU) << 2);
	for (i = 0; i < 4; i++) {
		at = op2_c3_fence(ring, at, statusPhys,
		    A306_FILL_FENCE_DW + i, fenceVal + i);
	}

	/*
	 * The cursor must not have left the ring. `need` was sized for exactly
	 * this stream, so a mismatch here is a packet-length bug, and it is
	 * worth a line of its own because the symptom downstream (WPTR past the
	 * ring, everything after it refused) says nothing about the cause.
	 */
	if (at != start + need) {
		IOLog("OP2 GPU8916 F4: stream is %u dwords but was sized %u "
		    "(start %u) - NOT submitting\n", at - start, need, start);
		s->release();
		return false;
	}

	t0 = mach_absolute_time();
	landed = op2_c3_sysmem_run(gpu, st32, ring, at,
	    A306_FILL_FENCE_DW, fenceVal);
	/*
	 * sysmem_run's poll is 300 samples of 1 ms -- a CONSTANT, while the work
	 * it waits for scales with `words`. Keep looking, with a bound that knows
	 * the size of the stream.
	 *
	 * b497 reported `fences 1/4` here and the obvious reading was "the last
	 * three were still in flight". b498/b499 showed the real cause was that
	 * the fences had been written 32 KB past the ring (see the cursor note
	 * above), so this wait was never going to see them. It is kept because a
	 * constant poll for a variable amount of work is wrong on its own terms,
	 * and b499 confirmed the four fences land inside it: the `landed < 4`
	 * diagnostic below never printed once.
	 */
	if (landed < 4U) {
		uint32_t extra = words / 2U, k;

		for (i = 0; i < extra && landed < 4U; i++) {
			op2_flush_dcache(
			    (vm_offset_t)(st32 + A306_FILL_FENCE_DW), 16);
			landed = 0;
			for (k = 0; k < 4U; k++) {
				if (st32[A306_FILL_FENCE_DW + k] ==
				    fenceVal + k) {
					landed++;
				}
			}
			if (landed < 4U) {
				IODelay(1000);
			}
		}
	}
	/*
	 * A fence count below 4 is a claim about four dwords, so print the
	 * dwords. Three answers are possible and they mean different things:
	 *
	 *   0xdeadbeef (A306_FILL)   the CP never wrote that fence -- it is
	 *                            still the ring-start prefill
	 *   the right value          the write landed and the COUNT was wrong,
	 *                            i.e. the bug is in this function
	 *   anything else            something wrote a different value there
	 *
	 * Without this line "fences 1/4" is compatible with all three, and b497
	 * spent a boot reading it as the first when it may have been the third.
	 */
	if (landed < 4U) {
		IOLog("OP2 GPU8916 F4: fences %u/4, want %u..%u, have "
		    "0x%08x 0x%08x 0x%08x 0x%08x (prefill 0x%08x)\n",
		    landed, fenceVal, fenceVal + 3U,
		    st32[A306_FILL_FENCE_DW], st32[A306_FILL_FENCE_DW + 1],
		    st32[A306_FILL_FENCE_DW + 2], st32[A306_FILL_FENCE_DW + 3],
		    A306_FILL);
	}
	t1 = mach_absolute_time();

	out->landed = landed;
	out->words  = words;
	out->phys   = phys;
	out->us     = op2_c3_ticks_to_us(t1 - t0);

	/*
	 * Read it back through the kernel's own mapping, invalidated first:
	 * the GPU wrote RAM behind the CPU's cache, so without the `dc civac`
	 * the CPU can answer from a stale line and report a fill that DID land
	 * as a fill that did not. That direction of error is the dangerous one
	 * -- it would send the next rung chasing a working path.
	 */
	kb = (uint32_t *)s->kernelAddress();
	if (kb != NULL) {
		uint32_t *at = (uint32_t *)((uintptr_t)kb + offset);

		op2_flush_dcache((vm_offset_t)at, (vm_size_t)words * 4U);
		for (i = 0; i < words; i++) {
			if (at[i] != pattern) {
				bad++;
			}
		}
		out->first = at[0];
	}
	out->wrong = bad;

	s->release();
	return true;
}

/*
 * F4b-1 -- THE SAME SURFACE, DRAWN INTO BY THE 3D PIPE
 * ---------------------------------------------------
 * F4a wrote into surface 2 with CP_MEM_WRITE, which is a fill: three dwords per
 * word, one address each, no geometry, no pitch, no target size. It proved the
 * plumbing and it says nothing about the RB. This asks the question a fill
 * cannot ask -- can the draw stream be pointed at a surface? -- and it is
 * deliberately the SAME stream that has drawn since b420, unchanged, with only
 * two things moved:
 *
 *   tgtPhys        the surface's physical address, resolved here from its id
 *   gOP2C3Geom     a box the size of `box` px at the SURFACE's byte pitch
 *
 * Everything else -- the vertex buffer, the shader pages, the state -- is what
 * the panel draw used in b476. The stream derives FBDIM, BUF_INFO's pitch,
 * BIN_WIDTH, both scissors and MRT0.BUF_BASE from those two inputs and from
 * nothing else, so "the pixels landed in a box at the surface's stride" is a
 * statement about the target and not about a new draw.
 *
 * WHY THE FOOTPRINT IS THE VERDICT, AND NOT THE COLOUR
 *
 * b392 showed the fragment program produces a per-pixel spread
 * (0000ff00, 000000ff, 0000ffff, ...), so there is no single value to test
 * for. What is exact is the SHAPE of the change:
 *
 *   a fill   changes the first N dwords contiguously, because that is what
 *            CP_MEM_WRITE does -- F4a's band is 2048 dwords, i.e. 1.6 rows
 *   a draw   changes box x box dwords at the surface's stride, and nothing
 *            outside that box
 *
 * So the read-back takes the box exactly, and takes a checksum over every dword
 * OUTSIDE the box. `outside` is the guard on the whole experiment: if the pitch
 * or the address were misdecoded the stream would write at the wrong stride,
 * the box would miss it, and a naive count would report 0 changed and call the
 * draw dead when it had in fact written somewhere real.
 *
 * NOTHING HERE READS THE PANEL. The target is the surface the plugin named, and
 * the surface is read through the kernel's own mapping of it.
 */
#define A306_DRAW_BOX_MAX      64U   /* gOP2DrawBefore is box*box dwords */
#define A306_DRAW_FENCE_DW     816U  /* clear of A306_FILL_FENCE_DW + 3  */
#define A306_DRAW_RING_DWORDS  1024U /* 8 x 96 was b476's bound; kept */

/*
 * 64 x 64 dwords is 16 KB and a kernel stack is 16 KB, so the before-image
 * lives here rather than on the stack. One draw per boot uses it.
 */
static uint32_t gOP2DrawBefore[A306_DRAW_BOX_MAX * A306_DRAW_BOX_MAX];

/*
 * b559 -- THE WINDOW MUST BE A BOX, NOT box*box DWORDS.
 *
 * b515 wrote the sentinel over the first box*box dwords "read LINEARLY --
 * exactly the range drawInto compares". That is a 64x64 window only when the
 * target is 64 dwords wide. The control page is (16384 bytes, 64 per row), so
 * the control draw has always been right. The ARM SWEEP's target is the
 * plugin's surface: 1242x2208 at pitch 5120 = 1280 dwords per row, so the
 * same 4096 dwords are 3.2 ROWS. The window therefore saw the box's top four
 * rows, the other sixty-one were never cleared, and they kept the grey from
 * before the flip -- which is the box the panel went on showing in b558 while
 * the log said `changed 0`.
 *
 * So the box is addressed by ROW now. `gOP2DrawStride` is the target's row
 * length in dwords; the sentinel writes box dwords per row for box rows, and
 * drawInto gathers the same footprint into a compact array so every loop
 * below keeps reading a contiguous `box * box`. For the control target the
 * stride is 64 and the gather is an identity copy, which is what makes the
 * control a bit-exact regression test for this change.
 */
static uint32_t gOP2DrawStride = A306_DRAW_BOX_MAX;   /* dwords per target row */
static uint32_t gOP2DrawBox[A306_DRAW_BOX_MAX * A306_DRAW_BOX_MAX];
static uint32_t gOP2StrideSaid;                       /* the window line, once */

/* Strided box -> compact box*box, in the order the extent loop already uses. */
static void
op2_draw_gather(const uint32_t *src, uint32_t box, uint32_t *dst)
{
	uint32_t r, c;

	for (r = 0; r < box; r++) {
		const uint32_t *row = src + (uint64_t)r * gOP2DrawStride;

		for (c = 0; c < box; c++) {
			dst[(uint64_t)r * box + c] = row[c];
		}
	}
}

/* Dwords the strided box occupies from the target's base -- the bound test. */
static uint32_t
op2_draw_need(uint32_t box)
{
	return (box - 1U) * gOP2DrawStride + box;
}

/*
 * One draw, into one address, measured. The caller owns whatever memory `meas`
 * describes; this function only writes to it through the GPU and reads it back.
 *
 * Split out of drawSurface() in b501 for one reason: the surface draw hangs the
 * pipe, and a hang cannot be attributed without a control. The same stream into
 * a page the driver owns -- and which the 3D pipe has written into since b382 --
 * is that control, and it is the same code path with a different address.
 */
static void
op2_draw_tail_sum(const uint32_t *px, uint32_t from, uint32_t total,
    uint32_t *sum, uint32_t *xr, uint32_t *nz)
{
	uint32_t i, s = 0, x = 0, n = 0;

	for (i = from; i < total; i++) {
		const uint32_t v = px[i];

		s += v;
		x ^= v;
		n += (v != 0U) ? 1U : 0U;
	}
	*sum = s;
	*xr = x;
	*nz = n;
}

/*
 * b525 -- THE RING'S OWN ACCOUNTING, BECAUSE b524 COULD NOT SEE THE WRAP.
 *
 * b524's pipe survived 23 draws and then died at the one stream that began at
 * ring offset 0, and the boot could not say what WPTR was before the wrap, what
 * the pad was, or whether `ensure_room` wrapped at all -- `gOP2C3Wraps` is only
 * printed by the fill path and `op2_c3_ring_wrap` logs nothing, so `start=0` was
 * the only evidence. This counter gates a compact per-draw ring line so the log
 * carries WPTR's progression rather than a single unexplained zero.
 */
static uint32_t gOP2DrawSeq;

/*
 * b528 -- HOW MANY DRAWS HAVE ENTERED, INCLUDING THE ONES THAT DIE EARLY.
 *
 * gOP2DrawSeq only advances on a draw that gets past the ring-full return, so
 * in b527 it stayed at 0 for the whole boot and every draw reported "draw 0"
 * or nothing at all. This counter advances on entry, which is what makes the
 * b528 ENTER line a real denominator rather than another once-printed line.
 */
static uint32_t gOP2DrawSeen;

/*
 * b532 -- DRIVE THE RING TO THE EDGE, INSTEAD OF WAITING FOR THE SWEEP TO.
 *
 * b531's own null result is the reason these exist. b531 called
 * op2_c3_ring_resync() from the wrap and was never asked: the whole 14-arm
 * sweep advanced WPTR from 6333 to 10635 and stopped 5,749 dwords short of
 * 16384, so `b531 WRAP` never printed. The premise behind the sweep -- "the
 * arm table is 28 draws and a cycle is 40+, so it always crosses the wrap" --
 * was inherited from b520's ring occupancy and is simply false in a boot that
 * starts at 6333.
 *
 * The fix is not to make the sweep longer. It is to CONSTRUCT the state the
 * experiment needs: fill the ring deliberately until `wptr + need` is past the
 * end, then let the very next draw take the wrap. `gOP2EdgeDone` makes the
 * fill one-shot, and `gOP2EdgeFilling` tells the per-draw instruments to stay
 * quiet so sixty filler submissions do not bury the arm table they precede.
 */
static uint32_t gOP2EdgeDone;
static uint32_t gOP2EdgeFilling;

/*
 * b536 -- HOW MANY BIND-ONLY SUBMISSIONS HAVE BEEN ISSUED.
 *
 * Capped, because `gOP2FsWhere` keeps the last arm's value for the rest of the
 * boot: without a cap, every control draw after the sweep would re-bind the FS
 * to arm 14's program and the control's own verdict would stop meaning what it
 * has meant since b497. The cap is four rather than two because a plugin
 * `-commit` runs once per process and the boot may load the plugin more than
 * twice; the line prints its own index, so a pass that is missing is visible
 * as a gap rather than as silence.
 */
static uint32_t gOP2BindOnlyN;

bool
OP2GPU8916::drawInto(uint32_t tgtPhys, uint32_t *meas, uint32_t measDwords,
    uint32_t box, const char *what, DrawResult *m)
{
	volatile uint32_t *gpu;
	uint32_t *ring, *st32;
	uint32_t statusPhys, need, start, w, landed, fenceVal, pad = 0, rp = 0;
	uint32_t wp0, rp0, wrapped;
	uint32_t region, i, k, changed = 0;
	uint32_t sumA, xrA, nzA, sumB, xrB, nzB;
	uint32_t minRow = ~0U, maxRow = 0, minCol = ~0U, maxCol = 0;
	uint64_t t0, t1;

	memset(m, 0, sizeof(*m));
	region = box * box;
	/*
	 * b559 -- THE BOUND IS THE STRIDED FOOTPRINT, not box*box. The box's
	 * last row starts at (box-1)*stride, so a target that holds box*box
	 * dwords but is wider than box dwords per row would be written past
	 * its end -- which is exactly b523's data abort in a new shape.
	 */
	if (measDwords < op2_draw_need(box)) {
		IOLog("OP2 GPU8916 F4b: %s target holds %u dwords, too small "
		    "for a %u box at stride %u (%u dwords)\n", what, measDwords,
		    box, gOP2DrawStride, op2_draw_need(box));
		return false;
	}

	gpu = gOP2GPU8916Instance->fGPU;
	ring = (uint32_t *)gOP2GPU8916Instance->fRingVirt;
	st32 = (uint32_t *)gOP2GPU8916Instance->fStatusVirt;
	statusPhys = (uint32_t)gOP2GPU8916Instance->fStatusPhys;
	if (ring == NULL || st32 == NULL || statusPhys == 0) {
		IOLog("OP2 GPU8916 F4b: %s: ring=%p status=%p phys=0x%08x - the "
		    "ring was never allocated\n", what, ring, st32, statusPhys);
		return false;
	}

	/*
	 * b540 -- SELECT AT INIT. One bind, before the first draw of the boot.
	 *
	 * The stream is the one b537 measured: op2_c3_shader_bind() plus four
	 * fences and nothing else, submitted on its own so it retires before
	 * the draw that follows it is built. The only thing that moved is
	 * WHEN -- from arm 15's pass, after fourteen arms had drawn, to the
	 * first drawInto of the boot, before anything has.
	 *
	 * WHAT EACH OUTCOME MEANS.
	 *
	 *   fences 4/4, box still 0xffffffff
	 *       the bind retires before the cache exists and the SP STILL does
	 *       not run the program. Then "the fetch is cached per address" is
	 *       not the whole story and the route is the SP's own store, not
	 *       any bind this driver can issue.
	 *   fences 4/4, box goes 0x80808080 / 0x40404040
	 *       the program loaded at INIT is the one the draws execute, and
	 *       F4b-2a closes on ordering rather than on a new packet.
	 *   fences 0/4
	 *       a bind with no draw does NOT always retire -- b537's 8/8 was
	 *       about where it ran, not about the packet, and that is a
	 *       different finding from the one this boot is looking for.
	 */
	/*
	 * b552 -- THE BIND WAITS FOR THE NAME.
	 *
	 * b551 showed the name reaches the kernel (prog 1 for fourteen arms,
	 * prog 2 for where 9) and arrives TOO LATE: the init bind had already
	 * named a page whose content was written before any name existed, so
	 * every arm executed index 0's program -- kIr3MovOne, uniform white.
	 * The SP takes the program ONCE and neither a new content (rewritten
	 * and flushed on every draw) nor a new address (128 in-draw re-binds)
	 * reaches it afterwards.
	 *
	 * So the one thing that decides the program is the page's content AT
	 * THE MOMENT OF THE FIRST FETCH. That moment is this bind. This boot
	 * therefore refuses to issue it until a name exists, and puts that
	 * name's program on the page immediately before declaring it.
	 *
	 * WHY THE WRITE IS NEEDED HERE AT ALL. drawPrepare() writes the same
	 * page, but it runs inside stateProbe(), which runs AFTER this block
	 * -- so on the first named draw the page still holds whatever the
	 * previous (unnamed) draw left, which is index 0's program.
	 *
	 * PREDICTION. The first named draw is an arm, and every arm but 9
	 * sends fo1, so the page becomes kIr3MovHalf and the entry is 0
	 * (b551). All four channels are then 0.5: the box goes 0x80808080 --
	 * which is exactly `expect` for fo1, so the arm table's own column
	 * becomes the prediction and should read MATCH.
	 *
	 * A boot that still shows 0xffffffff says the deferral did not take;
	 * a boot that shows 0x40404040 says the first named draw was fo2.
	 * Both are readable, and the DEFERRED BIND line names the program.
	 */
	if (!gOP2InitBound && !gOP2FsNamed) {
		gOP2WaitN++;
		/*
		 * b553 -- THE PROGRAM ON THE PAGE BEFORE ANY NAME EXISTS, said
		 * once. This boot's experiment is a constant, so the capture
		 * has to carry it: a verdict that reads "0x40404040" from an
		 * image still holding b552's initialiser would be a verdict
		 * about another build.
		 */
		if (gOP2WaitN == 1U) {
			IOLog("OP2 GPU8916 F4b-2a: b553 INITIAL PROG %u [%s] "
			    "expect %08x -- the page the FIRST draw fetches\n",
			    (unsigned)gOP2FsProg,
			    kOp2FsProgs[gOP2FsProg].name,
			    (unsigned)kOp2FsProgs[gOP2FsProg].expect);
		}
	}
	if (!gOP2InitBound && gOP2FsNamed) {
		uint32_t iNeed = 384U, iStart, iW, iLanded, iWrap, j;
		uint32_t iPad = 0;

		gOP2InitBound = true;
		if (gOP2ShaderFsVirt != NULL) {
			memcpy(gOP2ShaderFsVirt,
			    kOp2FsProgs[gOP2FsProg].prog, A306_INSTRLEN * 8U);
			op2_flush_dcache((vm_offset_t)gOP2ShaderFsVirt,
			    PAGE_SIZE);
		}
		IOLog("OP2 GPU8916 F4b-2a: b552 DEFERRED BIND after %u unnamed "
		    "draws, prog %u [%s], page virt %p phys 0x%08x\n",
		    (unsigned)gOP2WaitN, (unsigned)gOP2FsProg,
		    kOp2FsProgs[gOP2FsProg].name, gOP2ShaderFsVirt,
		    (unsigned)gOP2ShaderFsPhys);
		/*
		 * b541 -- THE PROGRAM AT THE BOUND ADDRESS, MADE UNIQUE.
		 *
		 * b540 measured that this bind changes what the FS produces
		 * (0xffffffff -> 0xffff0000, all 120 samples) and that the
		 * value is not any program in kOp2FsProgs. It could not say
		 * WHICH program, because at this moment the page at the FS
		 * offset holds kIr3MovOne -- the same program that produced
		 * 0xffffffff before -- so "the bind loaded the page" and "the
		 * bind loaded something else" both started from the same
		 * bytes and there was no way to tell them apart afterwards.
		 *
		 * So the bytes are made to say it. kIr3MovQuarter is 0.25,
		 * which stores as 0x40404040 -- a value that appears nowhere
		 * else in this boot: not in the fill (blue), not in the
		 * probe's output (0xffff0000 with its constants at zero), not
		 * in kIr3MovOne (white). The draw that follows this bind has
		 * already written its own program into this page, and this
		 * overwrites it, so the page holds 0.25 at the instant of the
		 * bind and nothing else does.
		 *
		 *   arms read 0x40404040   the bind loaded the page. Then
		 *                          F4b-2a closes on ordering, and the
		 *                          remaining work is to have the NAME
		 *                          decide what is in the page at the
		 *                          moment of this bind.
		 *   arms read 0xffff0000   the bind loaded something that is
		 *                          not the page, and the search moves
		 *                          to whatever else carries a program
		 *                          into the SP.
		 *   arms read their own    the fetch was never cached at all
		 *   0x80808080/0x40404040  and b539's "cached per address" is
		 *                          wrong -- a third outcome, and the
		 *                          one that would reopen the sweep.
		 */
		/*
		 * drawInto() is static, so the page comes through the
		 * instance pointer -- the same one the control draw uses a
		 * few dozen lines below.
		 */
		/*
		 * b543 -- THE PROGRAM, IN THE CAPTURE.
		 *
		 * b541's page plant is GONE. It answered its question (the bind
		 * does not load the page at the address it names) and left a
		 * kIr3MovQuarter where the shared page carried kIr3MovOne at
		 * offset 984 -- a second variable this boot would have carried
		 * without measuring it. One variable this round: the program.
		 *
		 * The two dwords printed are the ones that changed, read from
		 * the array itself, so "the build took" does not rest on a
		 * rebuild that might have failed.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b543 PROG kIr3FsProbeXY r0.z <- "
		    "c0.x (0x%08x %08x) r0.w <- c0.y (0x%08x %08x), in page + "
		    "block-6 upload + bind\n",
		    kIr3FsProbeXY[4], kIr3FsProbeXY[5],
		    kIr3FsProbeXY[6], kIr3FsProbeXY[7]);
		/*
		 * The OLD program is printed beside the new one, from its own
		 * array, so the capture carries both and neither can be
		 * confused with the other after the fact. It also keeps the
		 * symbol referenced: an unused static array would be dropped
		 * by the compiler, and "the old bytes are gone from the image"
		 * would then be a fact about the build rather than the change.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b543 PROG kIr3FsProbe (NOT uploaded) "
		    "r0.z <- c0.z (0x%08x %08x) r0.w <- c1.x (0x%08x %08x)\n",
		    kIr3FsProbe[4], kIr3FsProbe[5],
		    kIr3FsProbe[6], kIr3FsProbe[7]);
		/*
		 * b542 -- THE CONSTANTS, IN THE CAPTURE. The experiment is a
		 * value in this block, so "the change took" cannot rest on a
		 * rebuild that might have failed: it is printed here, from
		 * the array itself, on the one boot that reads it.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b542 CONST c0 0x%08x 0x%08x "
		    "0x%08x 0x%08x c1.x 0x%08x\n",
		    kFsConst[0], kFsConst[1], kFsConst[2], kFsConst[3],
		    kFsConst[4]);
		/*
		 * b544 -- THE INSTRUCTION COUNT, IN THE CAPTURE. This round's
		 * experiment IS a register value, so the boot has to say which
		 * value it wrote, from the same macro the three writes use --
		 * otherwise "the register moved" would rest on a rebuild that
		 * might have failed.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b545 FS LEN %u (b544 ran 1) "
		    "FS OFF %u (was %u) in SP_FS_CTRL_REG0\n",
		    (unsigned)A306_FS_LEN_NOW,
		    (unsigned)(128U - A306_INSTRLEN - A306_FS_OFF_SHIFT_B545),
		    (unsigned)(128U - A306_INSTRLEN));
	/*
	 * b550 -- THE DECLARED ADDRESS, IN THE CAPTURE.
	 *
	 * The program is a data array and the address is a register, so the
	 * boot must carry both: a verdict that reads "unchanged" from an
	 * image still holding b549's print would be a verdict about another
	 * build. The value printed is gOP2ShaderFsPhys -- the same global
	 * op2_c3_shader_bind() reads -- not a second computation of it.
	 */
	{
		const uint32_t fsPage = gOP2ShaderFsPhys;
		const uint32_t *pp = kOp2FsProgs[gOP2FsProg].prog;

		IOLog("OP2 GPU8916 F4b-2a: b550 FS OBJ_START = %s 0x%08x "
		    "(off 0), FS page 0x%08x\n",
		    (fsPage != 0U) ? "FS PAGE" : "SHARED (no FS page yet)",
		    (unsigned)((fsPage != 0U) ? fsPage : gOP2ShaderPhys),
		    (unsigned)fsPage);
		/*
		 * b552 -- THE PROGRAM, IN THE CAPTURE, READ FROM THE ARRAY THE
		 * WRITE USES. b551 settled the entry at 0, so the dwords
		 * printed are instructions 0 and 1 -- the two that execute --
		 * and not 2 and 3. `expect` is printed beside them because the
		 * prediction is now the table's own column.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b552 FS PROG name %u [%s] instr0 "
		    "%08x %08x instr1 %08x %08x expect %08x\n",
		    (unsigned)gOP2FsProg, kOp2FsProgs[gOP2FsProg].name,
		    pp[0], pp[1], pp[2], pp[3],
		    (unsigned)kOp2FsProgs[gOP2FsProg].expect);
	}
		IOLog("OP2 GPU8916 F4b-2a: b540 INIT-BIND STEP 1: room for %u "
		    "dwords, wptr %u rptr %u, first draw is (%s)\n", iNeed,
		    op2_rd(gpu, AXXX_CP_RB_WPTR),
		    op2_rd(gpu, AXXX_CP_RB_RPTR), what);
		iWrap = op2_c3_ensure_room(gpu, ring, iNeed, &iPad);
		iStart = op2_gpu_ring_append(gpu, iNeed, &rp);
		if (iStart == ~0U) {
			IOLog("OP2 GPU8916 F4b-2a: b540 INIT-BIND: ring full "
			    "(need %u) - NOT submitted\n", iNeed);
		} else {
			iW = op2_c3_shader_bind(ring + iStart, 0U,
			    gOP2ShaderPhys);
			for (j = 0U; j < 4U; j++) {
				iW = op2_c3_fence(ring + iStart, iW, statusPhys,
				    A306_D5_BIND_DW + j,
				    A306_D5_BIND_VAL + j);
			}
			IOLog("OP2 GPU8916 F4b-2a: b540 INIT-BIND STEP 2: "
			    "submitting %u dwords at %u\n", iW, iStart);
			iLanded = op2_c3_sysmem_run(gpu, st32, ring,
			    iStart + iW, A306_D5_BIND_DW, A306_D5_BIND_VAL);
			IOLog("OP2 GPU8916 F4b-2a: b540 INIT-BIND: %u dwords at "
			    "%u, fences %u/4, wrap %u, rptr %u wptr %u -- %s\n",
			    iW, iStart, iLanded, iWrap,
			    op2_rd(gpu, AXXX_CP_RB_RPTR),
			    op2_rd(gpu, AXXX_CP_RB_WPTR),
			    (iLanded == 4U)
			    ? "the program is in the SP's store before any "
			    "draw can cache a fetch of it"
			    : "the bind DID NOT retire before the first draw");
		}
	}

	/*
	 * b538 -- THE TRACE NOW SAYS WHICH DRAW IT IS, AND THE ANSWER TO
	 * "WHY DID b537 PRINT 29 ENTRIES" IS THAT IT WAS PRINTING SOMEONE
	 * ELSE'S DRAW.
	 *
	 * b537's version of this line tested `gOP2FsWhere == 14U` alone, and
	 * gOP2FsWhere is never cleared -- it holds the last arm's value for
	 * the rest of the boot. So every later draw printed it, including
	 * F4b-1's own (where 99). The proof is in b537's own log: line 5301's
	 * "ENTER (control)" is followed by "ARM where 99 prog 0", which is not
	 * arm 15 at all. 29 entries were read as 29 attempts at the bind when
	 * they were 15 arm-15 controls plus 14 F4b controls.
	 *
	 * `gOP2FsArm` is set by the KMD immediately before drawSurface() and
	 * cleared immediately after, so it is true only for the draw that
	 * actually belongs to a SHADED submission. Gating on it is the whole
	 * fix: the line can no longer fire on a draw that is not the arm's.
	 *
	 * THE SECOND ERROR THAT BLOCK MADE, AND IT IS THE ONE THAT COST A
	 * BOOT: it read "no ENTER (surface)" as "the control draw hung". The
	 * control draw had returned -- its readback line is two lines above
	 * the refusal in every one of the 29 cases. ENTER (surface) was
	 * absent because drawInto(surface) was never CALLED: the b524 guard
	 * returns before it, and it prints its own refusal. An inference from
	 * an absence is only valid once you have checked that the code that
	 * would have printed was reached.
	 */
	if (gOP2FsArm && gOP2FsWhere == 14U) {
		IOLog("OP2 GPU8916 F4b-2a: b538 arm15 drawInto ENTER (%s) wptr %u "
		    "rptr %u me 0x%08x\n", what,
		    op2_rd(gpu, AXXX_CP_RB_WPTR),
		    op2_rd(gpu, AXXX_CP_RB_RPTR),
		    op2_rd(gpu, AXXX_CP_ME_CNTL));
	}

	/*
	 * b532 -- FILL THE RING TO THE EDGE BEFORE THE SWEEP BEGINS.
	 *
	 * Three consecutive boots failed to test their own fix because the state
	 * the fix needed never came into existence: b529's predicate could never
	 * pass, b530's pointer never left the ring, and b531's ring never filled.
	 * A half-open state depends on what the boot did before it, so an
	 * experiment that needs one has to construct it. This constructs it.
	 *
	 * The fill is the draw that is already running -- same target, same
	 * program, same stream, same fence -- only with an 8x8 box so the
	 * measurement is 64 dwords instead of 4096. Nothing new is submitted:
	 * sixty of these have retired 4/4 in every boot since b524, so a failure
	 * in the fill cannot be blamed on a packet nobody has run before.
	 *
	 * It stops one draw SHORT of the wrap on purpose. The condition it tests
	 * is the one op2_c3_ensure_room tests, so when it breaks, the next
	 * draw's `ensure_room` takes the wrap -- and that draw is arm 0, which is
	 * the stream whose fate this experiment is actually asking about.
	 *
	 * The recursion is safe because gOP2EdgeDone is set before the first
	 * call, so the filler draws return through the same function without
	 * re-entering here.
	 */
	if (gOP2EdgeDone == 0U && measDwords >= 64U) {
		uint32_t i = 0, done = 0, w0, w1;
		DrawResult fillM;

		gOP2EdgeDone = 1U;
		gOP2EdgeFilling = 1U;
		w0 = op2_rd(gpu, AXXX_CP_RB_WPTR);
		for (i = 0; i < 160U; i++) {
			uint32_t here = op2_rd(gpu, AXXX_CP_RB_WPTR);

			if (here + A306_DRAW_RING_DWORDS > A306_RB_CP_DWORDS) {
				break;
			}
			if (!drawInto(tgtPhys, meas, measDwords, 8U,
			    "b532 fill", &fillM)) {
				IOLog("OP2 GPU8916 F4b-2a: b532 EDGE: fill draw "
				    "%u failed at wptr %u - stopping\n", i, here);
				break;
			}
			done++;
			if ((done % 10U) == 0U) {
				IOLog("OP2 GPU8916 F4b-2a: b532 fill %u wptr %u "
				    "rptr %u headroom %u\n", done,
				    op2_rd(gpu, AXXX_CP_RB_WPTR),
				    op2_rd(gpu, AXXX_CP_RB_RPTR),
				    A306_RB_CP_DWORDS -
				    op2_rd(gpu, AXXX_CP_RB_WPTR));
			}
			/*
			 * A wrap during the fill would reset WPTR and make the
			 * loop run for ever. It cannot happen while the test
			 * above breaks first, so this is a guard, not a path --
			 * and a guard that fires says so.
			 */
			if (gOP2C3Wraps != 0U) {
				IOLog("OP2 GPU8916 F4b-2a: b532 EDGE: a wrap was "
				    "taken DURING the fill (%u) - the fill "
				    "stopped early\n", gOP2C3Wraps);
				break;
			}
		}
		w1 = op2_rd(gpu, AXXX_CP_RB_WPTR);
		gOP2EdgeFilling = 0U;
		/*
		 * The fill spent the draw budget. Both counters are reset so the
		 * arm table that follows gets its own forty ring lines and its own
		 * twelve ENTER lines -- the same budget every earlier boot had, and
		 * the reason those lines exist at all. The fill's own progression
		 * is already on the record above.
		 */
		gOP2DrawSeq = 0U;
		gOP2DrawSeen = 0U;
		IOLog("OP2 GPU8916 F4b-2a: b532 EDGE: wptr %u -> %u in %u fill "
		    "draws, headroom %u need %u wraps %u - %s\n",
		    w0, w1, done, A306_RB_CP_DWORDS - w1, A306_DRAW_RING_DWORDS,
		    gOP2C3Wraps,
		    (w1 + A306_DRAW_RING_DWORDS > A306_RB_CP_DWORDS)
		    ? "the NEXT draw takes the wrap"
		    : "the fill ran out before the edge");
	}

	/*
	 * b528 -- THE RING'S STATE AT THE TOP OF THE DRAW, BEFORE ANY RETURN.
	 *
	 * b527's every draw died at "ring full", which returns from below this
	 * point, so the log could not say what WPTR was when the draw arrived
	 * -- only that it was already hopeless. This prints first and therefore
	 * survives every early return in the function, which is the whole
	 * reason it is here rather than next to the ring accounting further
	 * down. `me` and `rbbm` come along because "the CP has stopped
	 * consuming" and "the pipe is still busy" are different faults that
	 * look the same in a WPTR count.
	 *
	 * b532 keeps it quiet during the fill: those draws are the same one
	 * repeated, and twelve of them would use up the whole budget before the
	 * arm table -- the thing this line exists to explain -- was reached.
	 */
	if (gOP2DrawSeen < 12U && gOP2EdgeFilling == 0U) {
		IOLog("OP2 GPU8916 F4b: b528 ENTER draw %u (%s) wptr %u rptr %u "
		    "me 0x%08x rbbm 0x%08x\n", gOP2DrawSeen, what,
		    op2_rd(gpu, AXXX_CP_RB_WPTR),
		    op2_rd(gpu, AXXX_CP_RB_RPTR),
		    op2_rd(gpu, AXXX_CP_ME_CNTL),
		    op2_rd(gpu, A3XX_RBBM_STATUS));
	}
	gOP2DrawSeen++;

	/*
	 * The before-image, after an invalidate: the CPU may hold lines for
	 * this memory from whatever wrote it last, and a `before` read out of a
	 * stale line would attribute an old value to this draw.
	 */
	op2_flush_dcache((vm_offset_t)meas, (vm_size_t)measDwords * 4U);
	/*
	 * b559 -- THE BEFORE-IMAGE IS THE STRIDED BOX, gathered compact. `outside`
	 * stays a sum over the REAL target from the end of the box's footprint
	 * onward, so it still asks the question it was written for: did the draw
	 * write below the box, where a misdecoded pitch would put it. For the
	 * control the footprint ends exactly where box*box did, so this is
	 * bit-for-bit the old call.
	 */
	op2_draw_gather(meas, box, gOP2DrawBox);
	for (i = 0; i < region; i++) {
		gOP2DrawBefore[i] = gOP2DrawBox[i];
	}
	op2_draw_tail_sum(meas, op2_draw_need(box), measDwords,
	    &sumA, &xrA, &nzA);

	/*
	 * The CP_MEM_WRITE probe that has proved "the stream reached the
	 * target" since b418 would be a second author of a change inside the
	 * region, so it is off for this submission.
	 */
	gOP2C3TargetProbeDw = ~0U;

	(void)op2_c3_wait_idle(gpu);
	if (!op2_fill_drain(gpu, 32U)) {
		IOLog("OP2 GPU8916 F4b: %s: CP did not catch up (RPTR=%u "
		    "WPTR=%u) - appending anyway\n", what,
		    op2_rd(gpu, AXXX_CP_RB_RPTR), op2_rd(gpu, AXXX_CP_RB_WPTR));
	}
	/*
	 * b540 -- THE BIND-ALONE SUBMISSION HAS MOVED TO INIT.
	 *
	 * It lived here, gated on `gOP2FsArm && gOP2FsWhere == 14U`, and it was
	 * measured to death: b537 and b539 retired it 4/4 on its own fences 8
	 * times out of 8, at eight different ring offsets across three wraps,
	 * and the draw that followed it in the same pass still wrote
	 * 0xffffffff. So the submission boundary was never the problem -- the
	 * program had been fetched from that address long before the bind ran,
	 * and this GPU caches fetches per address (b436).
	 *
	 * The same bind, byte for byte, is now issued ONCE at the top of this
	 * function, before the first draw of the boot, where there is nothing
	 * cached to answer for it. The record of the route is docs/11
	 * §7.46-7.49; nothing is deleted from the argument, only from the path.
	 */

	/*
	 * b555 -- THE FLIP'S OWN BIND: THE SAME BIND, A DIFFERENT ADDRESS.
	 *
	 * The draws from here on declare page B in their own OBJ_START, and
	 * that is the declaration the SP reads immediately before it executes.
	 * This bind exists because b540/b552 established that the program is
	 * LOADED by a bind, so a boot that moved only the per-draw register
	 * could not tell "the latch is per boot" from "only a bind loads the
	 * store". Both writers now say page B, so a null here means the SP
	 * holds one program for the whole boot and no address reaches it.
	 *
	 * The submission is the init bind's, byte for byte: op2_c3_shader_bind
	 * plus four fences, issued on its own. That shape retired 4/4 at eight
	 * different ring offsets across three wraps in b537/b539 and once more
	 * in b552, so a failure here is attributable to the new address and not
	 * to a packet nobody has run.
	 *
	 * gOP2FsDeclStart is cleared in the same breath as the call: it is a
	 * one-shot for this bind, and an arm that issues its own bind (where 5,
	 * 7, 8, 9, 13) must keep the address b550 measured.
	 */
	if (gOP2FsFlipPending) {
		uint32_t j, iNeed2 = 384U, iStart2, iW2, iLanded2, iWrap2;
		uint32_t iPad2 = 0, rp2 = 0;

		gOP2FsFlipPending = false;
		iWrap2 = op2_c3_ensure_room(gpu, ring, iNeed2, &iPad2);
		iStart2 = op2_gpu_ring_append(gpu, iNeed2, &rp2);
		if (iStart2 == ~0U) {
			IOLog("OP2 GPU8916 F4b-2a: b555 FLIP BIND: ring full "
			    "(need %u) -- NOT submitted, so the draws will "
			    "declare page B without a bind behind it\n",
			    iNeed2);
		} else {
			/*
			 * b558 -- NO ADDRESS MOVES. The fragment stage keeps
			 * the page it has always been given; this bind exists
			 * to carry the VERTEX stage's mode pair, and its
			 * VS_OBJ_START is the shared page either way.
			 */
			gOP2FsDeclStart = (uint32_t)gOP2ShaderFsPhys;
			iW2 = op2_c3_shader_bind(ring + iStart2, 0U,
			    gOP2ShaderPhys);
			gOP2FsDeclStart = 0U;
			for (j = 0U; j < 4U; j++) {
				iW2 = op2_c3_fence(ring + iStart2, iW2,
				    statusPhys, A306_D5_BIND_DW + j,
				    A306_D5_BIND_VAL + j);
			}
			iLanded2 = op2_c3_sysmem_run(gpu, st32, ring,
			    iStart2 + iW2, A306_D5_BIND_DW, A306_D5_BIND_VAL);
			IOLog("OP2 GPU8916 F4b-2b: b558 FLIP BIND at arm draw "
			    "%u: OBJ_START 0x%08x, %u dwords at %u, fences "
			    "%u/4, wrap %u -- %s\n",
			    (unsigned)gOP2ArmN,
			    (unsigned)gOP2ShaderFsPhys,
			    iW2, iStart2, iLanded2, iWrap2,
			    (iLanded2 == 4U)
			    ? "the shared page, with the VS mode pair, is in the SP's store before the next draw"
			    : "the flip bind DID NOT retire");
			/*
			 * b556 -- READ THE REGISTER BACK. A null result is
			 * only about the mode if the mode landed, and "the
			 * write was ignored" and "the write arrived and the
			 * fetch still did not move" are different findings.
			 * SP_FS_CTRL_REG0 is a dword offset; op2_rd takes
			 * bytes, so it is scaled here rather than at the
			 * definition, which the packet writers use as-is.
			 */
			{
				const uint32_t c0 = op2_rd(gpu,
				    A3XX_SP_FS_CTRL_REG0 * 4U);

				const uint32_t v0 = op2_rd(gpu,
				    A3XX_SP_VS_CTRL_REG0 * 4U);

				IOLog("OP2 GPU8916 F4b-2b: b558 VSCTRL0 "
				    "readback 0x%08x: instrbuffer %s (bit1=%u) "
				    "cacheinvalid bit2=%u -- %s\n",
				    (unsigned)v0,
				    ((v0 & (1U << 1)) != 0U) ? "BUFFER" : "CACHE",
				    (unsigned)((v0 >> 1) & 1U),
				    (unsigned)((v0 >> 2) & 1U),
				    (((v0 & (1U << 1)) == 0U) &&
				    ((v0 & (1U << 2)) != 0U))
				    ? "the pair LANDED"
				    : "the pair did NOT land");
				IOLog("OP2 GPU8916 F4b-2a: b556 CTRL0 readback "
				    "0x%08x: instrbuffer %s (bit1=%u) "
				    "cacheinvalid bit2=%u -- %s\n",
				    (unsigned)c0,
				    ((c0 & (1U << 1)) != 0U) ? "BUFFER" : "CACHE",
				    (unsigned)((c0 >> 1) & 1U),
				    (unsigned)((c0 >> 2) & 1U),
				    (((c0 & (1U << 1)) == 0U) &&
				    ((c0 & (1U << 2)) != 0U))
				    ? "the pair LANDED"
				    : "the pair did NOT land");
			}
		}
	}

	need = A306_DRAW_RING_DWORDS;
	/*
	 * b525 -- INSTRUMENTATION ONLY. The same two calls, in the same order,
	 * with the same arguments; the only change is that their results are
	 * read and printed. `ensure_room`'s return was discarded, which is why
	 * b524 could not tell a wrap from a reset.
	 */
	wp0 = op2_rd(gpu, AXXX_CP_RB_WPTR);
	rp0 = op2_rd(gpu, AXXX_CP_RB_RPTR);
	wrapped = op2_c3_ensure_room(gpu, ring, need, &pad);
	start = op2_gpu_ring_append(gpu, need, &rp);
	if (start == ~0U) {
		IOLog("OP2 GPU8916 F4b: %s: ring full (need %u dwords, ring "
		    "%u)\n", what, need, A306_RB_CP_DWORDS);
		return false;
	}
	if (wrapped != 0U) {
		/*
		 * The wrap itself: where it was taken, how long the pad is, the
		 * pad's first dword, the RPTR the wrap saw, and the WPTR the
		 * append then read (0 if the wrap took).
		 *
		 * b525 -- AND THE PAD'S PARITY, which is the hypothesis this
		 * boot tests. With both pad variants compiled out, the pad is
		 * `pad` ZERO dwords, and a zero dword is a TYPE-0 packet --
		 * header then payload -- not a skip. Consecutive zeros therefore
		 * pair up: a pad of EVEN length ends its last packet at
		 * wptr+pad-1 = 4095 and the CP arrives at 0 on a boundary. A pad
		 * of ODD length leaves a TYPE-0 header at 4095 whose payload is
		 * ring[0], so the CP eats the first dword of the next stream and
		 * every packet after it is decoded one dword late. That would
		 * explain a live pipe dying at the one stream that began at
		 * offset 0 without any arm being at fault -- and it predicts an
		 * ODD pad at the fatal wrap. An EVEN pad refutes it and sends the
		 * search back to the draw.
		 */
		IOLog("OP2 GPU8916 F4b-2a: b526 WRAP draw %u (%s): at %u pad "
		    "%u odd %u zpad %u hdr 0x%08x last 0x%08x rptr %u -> "
		    "wptr %u start %u\n",
		    gOP2DrawSeq, what, gOP2C3WrapAt, gOP2C3WrapPad,
		    (unsigned)(gOP2C3WrapPad & 1U),
		    (unsigned)(gOP2C3WrapPad & ~1U), gOP2C3WrapHdr,
		    ring[A306_RB_CP_DWORDS - 1U],
		    gOP2C3WrapRptr, op2_rd(gpu, AXXX_CP_RB_WPTR), start);
	}
	/*
	 * The first forty draws, so WPTR's progression is on the record. Forty
	 * is past the 24 b524 died at with room to see it coming; after that
	 * only a wrap prints, so a dead ring does not bury the log.
	 *
	 * b532 -- EXCEPT DURING THE FILL, which is sixty draws of the same
	 * stream. Those have their own compact line every ten, and letting them
	 * through here would spend the forty-line budget on the filler and leave
	 * the arm table with no ring accounting at all. The wrap line above is
	 * deliberately NOT gated: if the fill somehow triggers the wrap, that is
	 * the most important line in the boot.
	 */
	if (gOP2DrawSeq < 40U && gOP2EdgeFilling == 0U) {
		IOLog("OP2 GPU8916 F4b-2a: b526 ring draw %u (%s): wptr %u "
		    "rptr %u need %u pad %u wrap %u start %u\n",
		    gOP2DrawSeq, what, wp0, rp0, need, pad, wrapped, start);
	}
	gOP2DrawSeq++;

	fenceVal = 0x50000000U | ((gOP2FillSeq++ & 0x0fffffffU) << 2);
	/*
	 * b505 -- THE DRAIN IS BACK, and b504 is withdrawn.
	 *
	 * b504 passed drain=0 to drop CP_WAIT_FOR_IDLE and read the result as
	 * "the CP is blocked at ZPASS_DONE". It was not: `drain == 0` returns
	 * from the builder at F2, before the wait, the event, the flush and F3.
	 * The stream went 138 -> 127 dwords -- the whole 11-dword tail -- and
	 * the fourth fence dword was still the prefill, which the log printed
	 * beside it (`have ... 0xdeadbeef (prefill 0xdeadbeef)`). So `fences
	 * 3/4` was a count of a fence that was never emitted, and b504 measured
	 * nothing about either packet.
	 *
	 * The experiment that actually separates them is the one that does not
	 * remove anything: probe=1 adds a fence after CP_WAIT_FOR_IDLE and
	 * another after ZPASS_DONE, so the CP's position inside the tail is
	 * read directly. See the note on `probe` in the builder.
	 */
	w = op2_c3_sysmem_stream_d(ring + start, statusPhys, 0U, gOP2C3Verts,
	    tgtPhys, A306_DRAW_FENCE_DW, fenceVal, 1U, 1U);

	/*
	 * The stream must fit in what was appended. `w` is relative to
	 * `ring + start` because that is the base it was given, so this is a
	 * comparison of like with like -- the b498 mistake was mixing the two.
	 */
	if (w > need) {
		IOLog("OP2 GPU8916 F4b: %s: stream is %u dwords but was sized "
		    "%u (start %u) - NOT submitting\n", what, w, need, start);
		return false;
	}

	t0 = mach_absolute_time();
	landed = op2_c3_sysmem_run(gpu, st32, ring, start + w,
	    A306_DRAW_FENCE_DW, fenceVal);
	/*
	 * b580 -- the ring position of THIS submission, recorded for the arm
	 * line. Read after the run so `landed` is the fence count and the WPTR
	 * is the one the submission left behind, not the one it found.
	 */
	gOP2C3RingStart  = start;
	gOP2C3RingW      = w;
	gOP2C3RingNeed   = need;
	gOP2C3RingWrap   = wrapped;
	gOP2C3RingLanded = landed;
	gOP2C3RingWp0    = wp0;
	gOP2C3RingRp1    = rp0;
	gOP2C3RingWp1    = op2_rd(gpu, AXXX_CP_RB_WPTR);
	gOP2C3RingSeq    = gOP2DrawSeq;
	/*
	 * sysmem_run's poll is 300 samples of 1 ms -- a CONSTANT, and b424
	 * already paid for reading that constant as a verdict. The wait below
	 * knows the size of the work it waits for (box*box/8 ms) and re-reads
	 * the four dwords instead of trusting the first answer.
	 */
	if (landed < 4U) {
		const uint32_t extra = (box * box) / 8U;

		for (i = 0; i < extra && landed < 4U; i++) {
			/* b505 -- 32 B, not 16: the ladder reads six dwords. */
			op2_flush_dcache(
			    (vm_offset_t)(st32 + A306_DRAW_FENCE_DW), 32);
			landed = 0;
			for (k = 0; k < 4U; k++) {
				if (st32[A306_DRAW_FENCE_DW + k] ==
				    fenceVal + k) {
					landed++;
				}
			}
			if (landed < 4U) {
				IODelay(1000);
			}
		}
	}
	t1 = mach_absolute_time();

	/*
	 * b581 -- THIS SUBMISSION'S OWN WALL TIME, recorded for the arm's
	 * timing line.
	 *
	 * The max is kept rather than the last value because an arm makes more
	 * than one submission (the pair arm draws twice, and each draw may
	 * pre-fill first); a stall in either is what the boot is looking for,
	 * and the last one would hide it whenever the stall was the earlier.
	 *
	 * Measured from t0, which is set immediately before
	 * op2_c3_sysmem_run(), so `dur` is the fence wait and the retry loop
	 * and nothing else -- not the stream build, which would swamp it and
	 * would vary with `w`.
	 */
	{
		const uint32_t dus = op2_c3_ticks_to_us(t1 - t0);

		if (dus > gOP2C3ArmDurUs) {
			gOP2C3ArmDurUs = dus;
		}
		gOP2C3ArmFence = fenceVal;
		gOP2C3ArmSubs++;
	}

	/*
	 * A short count is a claim about four dwords, so print the dwords. And
	 * print RPTR beside them: b500 read `fences 3/4` as "still running" when
	 * the CP was stopped, and only the next process's log showed RPTR frozen.
	 *
	 * RPTR is a FETCH pointer here, not a retirement pointer -- b501 showed
	 * it equal to WPTR on a submission whose last fence never landed, and
	 * then 81 dwords further on with the CP still stopped. So it says how
	 * far the CP has read, which is why the fence dwords, not RPTR, are the
	 * verdict and RPTR is the corroboration.
	 */
	if (landed < 4U) {
		IOLog("OP2 GPU8916 F4b: %s: fences %u/4, want %u..%u, have "
		    "0x%08x 0x%08x 0x%08x 0x%08x (prefill 0x%08x) "
		    "RPTR=%u WPTR=%u start=%u w=%u fault=0x%08x int0=0x%08x "
		    "me=0x%08x\n",
		    what, landed, fenceVal, fenceVal + 3U,
		    st32[A306_DRAW_FENCE_DW], st32[A306_DRAW_FENCE_DW + 1],
		    st32[A306_DRAW_FENCE_DW + 2], st32[A306_DRAW_FENCE_DW + 3],
		    A306_FILL, op2_rd(gpu, AXXX_CP_RB_RPTR),
		    op2_rd(gpu, AXXX_CP_RB_WPTR), start, w,
		    op2_rd(gpu, A3XX_CP_HW_FAULT),
		    op2_rd(gpu, A3XX_RBBM_INT_0_STATUS),
		    op2_rd(gpu, AXXX_CP_ME_CNTL));
	}

	/*
	 * The pipe's own status, printed whether or not the fences landed.
	 * `fences 4/4` says the CP walked past; it says nothing about whether
	 * the pipe finished, and RBBM_STATUS is the register that does.
	 *
	 * b505 -- PRINT THE FIELDS, NOT THE DWORD. b504 logged `rbbm
	 * 0xc0080001` and I read it as "the pipe reports itself busy", which
	 * was wrong: blockbusy is bits 1..15 and that value has none of them
	 * set. The set bits are 0 (ALWAYS_ON), 19 (the AHB field) and 30/31,
	 * which this driver does not decode at all. A register decoded by hand
	 * is a register read wrong -- so decode it here, and print the two high
	 * bits rather than hiding them.
	 */
	{
		const uint32_t rb = op2_rd(gpu, A3XX_RBBM_STATUS);
		char busy[160];

		op2_rbbm_busy_names(rb, busy, sizeof(busy));
		IOLog("OP2 GPU8916 F4b: %s: fences %u/4 rbbm 0x%08x busy %s "
		    "rptr %u wptr %u\n", what, landed, rb, busy,
		    op2_rd(gpu, AXXX_CP_RB_RPTR),
		    op2_rd(gpu, AXXX_CP_RB_WPTR));
	}

	/*
	 * b505 -- THE TAIL LADDER, and the reason this boot can name a packet.
	 *
	 * Three waiting packets sit between F2 and F3. probe=1 put a fence
	 * after the first and after the second, so their dwords say where the
	 * CP stopped:
	 *
	 *   wait 0            parked at CP_WAIT_FOR_IDLE -- the PIPE never went
	 *                     idle, so the draw is still holding it
	 *   wait 1, zpass 0   the pipe went idle and the blocker is the Z pass
	 *                     counter, which never arrives
	 *   wait 1, zpass 1   both retired, so it is CACHE_FLUSH
	 *   all three         the draw retired
	 */
	{
		uint32_t fa, fb, f3, wa, zb, fl;
		const char *where;

		/* The GPU wrote RAM behind the CPU's cache. */
		op2_flush_dcache((vm_offset_t)(st32 + A306_DRAW_FENCE_DW), 32);
		fa = st32[A306_DRAW_FENCE_DW + 4U];
		fb = st32[A306_DRAW_FENCE_DW + 5U];
		f3 = st32[A306_DRAW_FENCE_DW + 3U];
		wa = (fa == fenceVal + 4U) ? 1U : 0U;
		zb = (fb == fenceVal + 5U) ? 1U : 0U;
		fl = (f3 == fenceVal + 3U) ? 1U : 0U;

		if (fl != 0U) {
			where = "retired -- all three tail packets returned";
		} else if (wa == 0U) {
			where = "parked at CP_WAIT_FOR_IDLE: the PIPE never "
			    "went idle, so the draw is holding it";
		} else if (zb == 0U) {
			where = "parked at ZPASS_DONE: the pipe went idle "
			    "and the Z pass counter never arrived";
		} else {
			where = "parked at CACHE_FLUSH";
		}

		IOLog("OP2 GPU8916 F4b: %s: tail wait=%u zpass=%u flush=%u "
		    "have 0x%08x 0x%08x 0x%08x want 0x%08x 0x%08x 0x%08x "
		    "-- %s\n",
		    what, wa, zb, fl, fa, fb, f3,
		    fenceVal + 4U, fenceVal + 5U, fenceVal + 3U, where);

		m->tailWait  = wa;
		m->tailZpass = zb;
		m->tailFlush = fl;
	}

	m->landed = landed;
	m->total  = region;
	m->us     = op2_c3_ticks_to_us(t1 - t0);

	/*
	 * The read-back, invalidated first for the same reason fillSurface does
	 * it: the GPU wrote RAM behind the CPU's cache.
	 */
	op2_flush_dcache((vm_offset_t)meas, (vm_size_t)measDwords * 4U);
	op2_draw_gather(meas, box, gOP2DrawBox);
	for (i = 0; i < region; i++) {
		if (gOP2DrawBox[i] != gOP2DrawBefore[i]) {
			changed++;
		}
	}
	op2_draw_tail_sum(meas, op2_draw_need(box), measDwords,
	    &sumB, &xrB, &nzB);

	m->changed = changed;
	m->outside = (sumA != sumB || xrA != xrB || nzA != nzB) ? 1U : 0U;
	m->first   = gOP2DrawBox[0];
	/*
	 * b541 -- WHAT THE BOX CONTAINS, NOT JUST ITS FIRST DWORD.
	 *
	 * Every line this project has read back reports `first` = meas[0] and
	 * `changed` = how many dwords differ from the before-image. A box that
	 * is uniformly red and a box that is red at dword 0 and green at pixel
	 * 3000 print the same two numbers, so "the fragment shader wrote one
	 * colour" has never been a measurement -- it has been an inference.
	 * b540's panel read is what exposed it: the square was red with white
	 * and yellow pixels in it, and the log could not say whether those
	 * pixels were ours or the compositor's.
	 *
	 * Four buckets plus an overflow count, over the same region `changed`
	 * uses. Read-only: it changes what the log says, not what the GPU does.
	 * Gated on the first draws only, so a sweep cannot flood the capture.
	 */
	if (gOP2DrawSeen < 10U) {
		uint32_t hv[4] = { 0U, 0U, 0U, 0U }, hc[4] = { 0U, 0U, 0U, 0U };
		uint32_t hn = 0U, ho = 0U, k, b, seen = 0U;

		/*
		 * ONLY THE DWORDS THIS DRAW CHANGED. The first version of this
		 * counted the whole 4096-dword window, which always holds at
		 * least two values -- the box and the background it was drawn
		 * over -- so it could never say "one colour" and would have
		 * reported every box as varying. The box IS the set of changed
		 * dwords; that is what `changed` already counts.
		 */
		for (b = 0; b < region; b++) {
			if (gOP2DrawBox[b] == gOP2DrawBefore[b]) {
				continue;
			}
			seen++;
			for (k = 0; k < hn; k++) {
				if (hv[k] == gOP2DrawBox[b]) {
					break;
				}
			}
			if (k < hn) {
				hc[k]++;
			} else if (hn < 4U) {
				hv[hn] = meas[b];
				hc[hn] = 1U;
				hn++;
			} else {
				ho++;
			}
		}
		/*
		 * b626 -- THREE COLUMNS OF THE POPULATION THAT HAS VALUES.
		 *
		 * §7.165's differential: in one boot, with the SAME program, this
		 * 64x64 control draw produces four distinct dwords and the band
		 * produces one. The program is not the difference, the draw is.
		 * But a distinct COUNT cannot say whether those four values form a
		 * ramp across the box or a bimodal pattern -- and that is the
		 * question that decides whether the interpolator works at all.
		 *
		 * gOP2DrawBox is compacted row-major by op2_draw_gather, `box`
		 * dwords per row, so column x of row r is gOP2DrawBox[r*box + x].
		 * Left, middle and right of row 0, and of the middle row. A ramp
		 * gives six values that differ along each row; a bimodal pattern
		 * gives the same value at all three columns.
		 *
		 * This EXTENDS the existing IOLog instead of adding one: the call
		 * count on this path is part of what b603-b613 established must not
		 * change, and a print with more arguments is still one call.
		 */
		uint32_t c0 = 0U, cm = 0U, c1 = 0U, d0 = 0U, dm = 0U, d1 = 0U;
		if (box >= 2U) {
			const uint32_t mb = box / 2U;
			const uint32_t lb = box - 1U;

			c0 = gOP2DrawBox[0];
			cm = gOP2DrawBox[mb];
			c1 = gOP2DrawBox[lb];
			d0 = gOP2DrawBox[(uint64_t)mb * box];
			dm = gOP2DrawBox[(uint64_t)mb * box + mb];
			d1 = gOP2DrawBox[(uint64_t)mb * box + lb];
		}
		IOLog("OP2 GPU8916 F4b: %s histogram: %u distinct in %u changed "
		    "dwords -- 0x%08x x%u 0x%08x x%u 0x%08x x%u 0x%08x x%u "
		    "other %u r0 0x%08x 0x%08x 0x%08x rm 0x%08x 0x%08x "
		    "0x%08x\n",
		    what, hn, seen,
		    hv[0], hc[0], hv[1], hc[1], hv[2], hc[2], hv[3], hc[3], ho,
		    c0, cm, c1, d0, dm, d1);
	}
	/*
	 * The bounding box is reported in the GRID THE RB WRITES IN -- 64 dwords
	 * a row at kGeom64's pitch -- so a full square reads r0-63 c0-63.
	 */
	for (i = 0; i < region; i++) {
		const uint32_t rr = i / box, cc = i % box;

		if (gOP2DrawBox[i] == gOP2DrawBefore[i]) {
			continue;
		}
		if (rr < minRow) { minRow = rr; }
		if (rr > maxRow) { maxRow = rr; }
		if (cc < minCol) { minCol = cc; }
		if (cc > maxCol) { maxCol = cc; }
	}
	if (changed != 0U) {
		m->minRow = minRow;
		m->maxRow = maxRow;
		m->minCol = minCol;
		m->maxCol = maxCol;
	}

	return true;
}

/*
 * b506 -- THE DRAW BEFORE THE PLUGIN EXISTS. See the header for the argument;
 * this is the body.
 *
 * It goes through drawPrepare() and drawInto() exactly as the plugin's draw
 * does, with the same box and the same control page, so the two contexts are
 * compared with nothing else varying. `id` is not consulted: this probe only
 * ever draws into the page the driver owns, because at boot there is no
 * surface to name.
 */
bool
OP2GPU8916::drawBootProbe(void)
{
	DrawResult m;

	if (gOP2GPU8916Instance == NULL) {
		return false;
	}
	memset(&m, 0, sizeof(m));
	if (!gOP2GPU8916Instance->drawPrepare()) {
		IOLog("OP2 GPU8916 F4b BOOT: the pages a draw needs are not "
		    "there - the boot draw cannot run\n");
		return false;
	}
	gOP2DrawStride = A306_DRAW_BOX_MAX;   /* b559: the boot page is 64 wide */
	if (!drawInto((uint32_t)gOP2GPU8916Instance->fDrawTgtPhys,
	    (uint32_t *)gOP2GPU8916Instance->fDrawTgtVirt,
	    A306_DRAW_TGT_BYTES / 4U, A306_DRAW_BOX_MAX, "boot", &m)) {
		return false;
	}
	/*
	 * One line, and it is the comparison: `flush` is the whole answer. A
	 * retired tail here against a parked one from the plugin in the same
	 * boot names the plugin's registration as the variable.
	 */
	IOLog("OP2 GPU8916 F4b BOOT: BEFORE THE PLUGIN fences %u/4 tail wait=%u "
	    "zpass=%u flush=%u changed %u/%u first 0x%08x\n",
	    m.landed, m.tailWait, m.tailZpass, m.tailFlush,
	    m.changed, m.total, m.first);
	return true;
}

bool
OP2GPU8916::drawSurface(uint32_t id, uint32_t box, DrawResult *out)
{
	uint32_t *kb;
	uint32_t tgt, dpr, rows, total, region;
	uint64_t phys;
	IOPhysicalLength segLen = 0;
	OP2Surface *s;
	DrawResult ctl, m;

	if (out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	/*
	 * b588 -- REFUSE AN UNLOCKED DRAW.
	 *
	 * This function is not reentrant and never was: it owns the ring, the
	 * constant page, the FS program page, the vertex page, the scissor, the
	 * blend state, the draw stride and the geometry -- every one of them a
	 * file-scope global. b587 ran it from two threads and the kernel took a
	 * data abort in the namecache; §7.120 has the address arithmetic.
	 *
	 * So the check is here rather than in the callers. A caller that
	 * forgets cannot produce a race: it produces a refusal with its own
	 * line, and the draw is not submitted. The two legitimate entry points
	 * take gOP2DrawLock first.
	 */
	if (gOP2DrawLocked == 0U) {
		if (gOP2DrawUnlockedCalls++ == 0U) {
			IOLog("OP2 GPU8916 F4b-2b: b588 drawSurface(%u) entered "
			    "WITHOUT the draw lock -- REFUSING. Two draws in "
			    "this driver share the ring, the constant page and "
			    "the geometry; b587's panic came from exactly that\n",
			    (unsigned)id);
		}
		return false;
	}
	if (gOP2GPU8916Instance == NULL || gOP2GPU8916Instance->fGPU == NULL) {
		IOLog("OP2 GPU8916 F4b: no GPU instance - cannot draw\n");
		return false;
	}
	if (box == 0U || box > A306_DRAW_BOX_MAX) {
		box = A306_DRAW_BOX_MAX;
	}

	/*
	 * The ring, then the pages. Both are the same shape of precondition and
	 * both are obtained here rather than assumed: b496's lesson, and b500's
	 * is that stateProbe() is not a caller on a metal=2 boot, so the pages
	 * a draw needs do not exist until somebody asks for them.
	 */
	if (!gOP2C2.ran) {
		(void)gOP2GPU8916Instance->ringStart();
		if (!gOP2C2.ran) {
			IOLog("OP2 GPU8916 F4b: ring is not up and cannot be "
			    "started - refusing the draw\n");
			return false;
		}
	}
	/*
	 * b511 -- THE LAYOUT MUST MATCH THE TARGET.
	 *
	 * b510 retired every submission (4/4 fences, all three tail packets)
	 * and wrote nothing: `changed 0/4096` on the control AND on the
	 * surface. The cause was not the draw. The vertex page holds the bar
	 * at (27,600) -- panel coordinates, from when the target was the
	 * panel -- while the target geometry is 64x64, so every fragment was
	 * clipped before the rasteriser had anything to reject.
	 *
	 * Both submissions now use a quad covering the target's own first
	 * 64x64 pixels. The two readings then have exact predicted values:
	 *
	 *   control   64x64 at pitch 256   the whole 4096-dword window is the
	 *                                  box -> `changed 4096/4096`, every
	 *                                  dword 0xffffffff
	 *   surface   64x64 at the surface's pitch 5120 (1280 dwords/row)
	 *                                  -> rows 0..3 x cols 0..63 fall in the
	 *                                  window -> `changed 256/4096`
	 *
	 * 256 is the number that says "the pipe wrote 64 columns at the
	 * surface's own row stride", which is the only thing F4b-1 needs to
	 * show. A reading of 4096 on the surface would mean the pitch was
	 * ignored, and 0 would mean the draw still writes nothing.
	 *
	 * b559 -- AND 256 IS EXACTLY WHY THIS PARAGRAPH IS NOW WRONG ABOUT THE
	 * BOX. "rows 0..3 x cols 0..63 fall in the window" is a correct
	 * description of a 3.2-row window and a false one of a box: the other
	 * 61 rows were never in the window, never sentineled, and never read.
	 * b558's panel still showed a box while this window said `changed 0`,
	 * and the panel was right. From b559 the window is strided, so the
	 * surface reads `changed 4096/4096` for a full box like the control
	 * does -- and a surface reading of 256 is now the anomaly, not the
	 * baseline. The old number is kept here because every capture up to
	 * b558 must still be read against it.
	 */
	gOP2DrawQuad = 1U;
	if (!gOP2GPU8916Instance->drawPrepare()) {
		gOP2DrawQuad = 0U;
		IOLog("OP2 GPU8916 F4b: the shader or constant page could "
		    "not be allocated - refusing the draw\n");
		return false;
	}
	if (gOP2C3VbPhys == 0U || gOP2C3Verts == 0U) {
		IOLog("OP2 GPU8916 F4b: no vertex page (phys 0x%08x %u verts) "
		    "- nothing to draw from, refusing\n",
		    gOP2C3VbPhys, (unsigned)gOP2C3Verts);
		return false;
	}
	if (gOP2GPU8916Instance->fDrawTgtVirt == NULL) {
		IOLog("OP2 GPU8916 F4b: the control target was not allocated - "
		    "there is nothing to attribute a hang to, refusing\n");
		return false;
	}

	/*
	 * THE CONTROL FIRST, AND THE SURFACE ONLY IF IT RETIRED.
	 *
	 * b500 and b501 both ended in `fences 3/4` with the box untouched, and
	 * neither could say whether the draw or the surface was at fault: the
	 * same number means "this stream is broken" and "this memory hangs the
	 * pipe". The control separates them for the price of one 64x64 draw
	 * into 16 KB the driver owns.
	 *
	 * A wedged pipe cannot answer a second question, so when the control
	 * does not retire the surface draw is not attempted and `changed 0`
	 * below is NOT a statement about the surface. The log says which.
	 */
	/*
	 * b559 -- THE CONTROL DECLARES ITS OWN STRIDE. Its target is 16384 bytes
	 * at 64 dwords a row, so the gather is an identity copy and every
	 * number this line prints is bit-for-bit what it printed before the
	 * window became strided -- which is what makes the control a regression
	 * test for the change rather than a second experiment.
	 */
	gOP2DrawStride = A306_DRAW_BOX_MAX;
	if (!drawInto((uint32_t)gOP2GPU8916Instance->fDrawTgtPhys,
	    (uint32_t *)gOP2GPU8916Instance->fDrawTgtVirt,
	    A306_DRAW_TGT_BYTES / 4U, box, "control", &ctl)) {
		return false;
	}
	out->ctlLanded  = ctl.landed;
	out->ctlChanged = ctl.changed;
	out->ctlTotal   = ctl.total;
	out->ctlFirst   = ctl.first;
	/*
	 * b524 -- AND WHICH ARM THIS WAS, ON THE LINE ITSELF.
	 *
	 * Since b524 refuses a surface that cannot hold the box, the CONTROL
	 * draw is the only measurement an arm produces. Until now the control
	 * line did not say which arm it belonged to, so the arm's answer could
	 * only be recovered by counting lines backwards from the plugin's
	 * `arm N` -- positional attribution across two processes' interleaved
	 * output, which is exactly how b520's 140 arm lines were misread as
	 * "the sweep runs twice".
	 *
	 * This adds a field and changes nothing else: `arm 99` means the draw
	 * was not an arm (F4b-1's own draw, gOP2FsArm false), so a stale
	 * gOP2FsWhere from a previous sweep can never be mistaken for a live
	 * arm. The value printed is the one the submission used.
	 */
	if (gOP2FsArm) {
		IOLog("OP2 GPU8916 F4b: control into the driver's own page "
		    "0x%08x: fences %u/4 changed %u/%u outside %u first "
		    "0x%08x (prefill 0x%08x) ARM where %u prog %u\n",
		    (uint32_t)gOP2GPU8916Instance->fDrawTgtPhys,
		    ctl.landed, ctl.changed, ctl.total, ctl.outside,
		    ctl.first, A306_DRAW_TGT_PATTERN,
		    (unsigned)gOP2FsWhere, (unsigned)gOP2FsProg);
	} else {
		IOLog("OP2 GPU8916 F4b: control into the driver's own page "
		    "0x%08x: fences %u/4 changed %u/%u outside %u first "
		    "0x%08x (prefill 0x%08x) ARM where 99 prog 0\n",
		    (uint32_t)gOP2GPU8916Instance->fDrawTgtPhys,
		    ctl.landed, ctl.changed, ctl.total, ctl.outside,
		    ctl.first, A306_DRAW_TGT_PATTERN);
	}

	if (ctl.landed != 4U) {
		IOLog("OP2 GPU8916 F4b: NO SURFACE VERDICT -- the control draw "
		    "did not retire (%u/4 fences) into memory this driver owns "
		    "and the pipe has written before, so the draw itself is "
		    "what hangs and surface %u was never tested\n",
		    ctl.landed, id);
		return true;
	}

	s = op2_surface_copy(id);
	if (s == NULL) {
		IOLog("OP2 GPU8916 F4b: no surface with id %u\n", id);
		return false;
	}
	if (s->memory == NULL) {
		IOLog("OP2 GPU8916 F4b: surface %u has no memory descriptor\n",
		    id);
		s->release();
		return false;
	}
	phys = (uint64_t)s->memory->getPhysicalSegment(0, &segLen);
	if (phys == 0 || phys > 0xffffffffULL) {
		IOLog("OP2 GPU8916 F4b: surface %u phys 0x%llx is not "
		    "reachable with a 32-bit address - refusing\n", id, phys);
		s->release();
		return false;
	}
	tgt = (uint32_t)phys;

	dpr = s->bytesPerRow / 4U;
	rows = s->height;
	if (dpr == 0U || (uint64_t)rows * s->bytesPerRow > (uint64_t)s->allocSize) {
		rows = (dpr != 0U) ?
		    (uint32_t)((uint64_t)s->allocSize / s->bytesPerRow) : 0U;
	}
	total = rows * dpr;

	kb = (uint32_t *)s->kernelAddress();
	if (kb == NULL) {
		IOLog("OP2 GPU8916 F4b: surface %u has no kernel mapping - "
		    "cannot measure the result\n", id);
		s->release();
		return false;
	}

	/*
	 * b511 -- the surface's own geometry. The control above ran at the
	 * 64x64 default because its target IS 64x64 at pitch 256; this one
	 * has to describe the surface or the fragments land at a stride the
	 * surface does not have. The width and height stay at the box size
	 * because that is the region the measurement window can cover; the
	 * PITCH is what has to be true.
	 */
	gOP2DrawGeom.w = A306_DRAW_BOX_MAX;
	gOP2DrawGeom.h = A306_DRAW_BOX_MAX;
	/*
	 * b589 -- the geometry the RASTERISER is told about must be the
	 * geometry the vertex page holds. A band page with a 64x64 viewport
	 * would clip the band back to the box and the boot would read as "the
	 * band drew nothing", which is the b510 defect (layout and target
	 * disagreeing) in the other direction.
	 */
	if (gOP2FsArm == 0U && gOP2M3BandW != 0U && gOP2M3BandH != 0U) {
		gOP2DrawGeom.w = gOP2M3BandW;
		gOP2DrawGeom.h = gOP2M3BandH;
	}
	gOP2DrawGeom.pitch = s->bytesPerRow;
	gOP2C3Geom = &gOP2DrawGeom;

	/*
	 * b515 -- A SENTINEL IN THE MEASURED WINDOW, so each arm is its own
	 * statement.
	 *
	 * b514 submitted two draws into the same box and read `changed 0` for
	 * the second, because the first had already put 0xffffffff there and
	 * damage is `old \ new`. That zero was then read as "the program did
	 * not change", which happened to be true -- but it would have read the
	 * same way if the program HAD changed and the new value happened to
	 * match. With a sentinel that no arm can produce, `changed` is a count
	 * of dwords this submission wrote, and nothing else.
	 *
	 * The window is the first box*box dwords, read LINEARLY -- that is
	 * exactly the range drawInto compares (region = box * box), so the
	 * sentinel covers the measurement and nothing outside it.
	 *
	 * b524 -- BUT ONLY IF THE SURFACE IS THAT LARGE, AND THE CHECK WAS IN
	 * THE WRONG FUNCTION.
	 *
	 * The loop below assumed the surface held at least box*box dwords. It
	 * does not follow from anything: b523's surface held 128 dwords and
	 * the box was 64x64 = 4096, so this loop wrote 16 KB into a 512-byte
	 * buffer. The kernel took a data abort at exactly 0x80 bytes past the
	 * end of the mapping -- and the log says why, two lines earlier:
	 *
	 *   surface target holds 128 dwords, too small for a 64 box (4096)
	 *
	 * That refusal came from drawInto, which is called AFTER this loop. A
	 * guard that runs after the write cannot prevent the write. The check
	 * has to be here, against the same region drawInto compares, before
	 * the first store -- and a surface too small is then a REFUSED
	 * MEASUREMENT, which the verdict can read, instead of a dead kernel,
	 * which it cannot.
	 *
	 * `total` is the surface's own dword count (rows * bytesPerRow/4,
	 * clamped to allocSize above), so this is the same number drawInto
	 * will test -- it is not a second opinion, it is the same test moved
	 * in front of the thing it protects.
	 */
	region = box * box;
	/*
	 * b559 -- THE SENTINEL COVERS THE BOX, NOT THE FIRST box*box DWORDS.
	 *
	 * b515's window was the first 4096 dwords read linearly, and on this
	 * surface that is 3.2 ROWS of 1280: the box's top four rows and none of
	 * the other sixty. b558 showed what that costs -- `changed 0` after the
	 * flip, and the panel still showing a box, because the sixty rows the
	 * sentinel never reached kept the pre-flip grey. The reading was not
	 * wrong about the four rows; it was answering a question about four
	 * rows and being read as one about the box.
	 *
	 * So the footprint is strided now: box dwords per row for box rows, at
	 * the surface's own pitch. Same 4096 dwords, the right sixty-four rows.
	 * drawInto gathers exactly this footprint, so `changed` becomes a count
	 * over the whole box: a full box reads 4096/4096, not 256/4096.
	 */
	gOP2DrawStride = (dpr != 0U) ? dpr : A306_DRAW_BOX_MAX;
	if (gOP2FsArm && total < op2_draw_need(box)) {
		IOLog("OP2 GPU8916 F4b: b524 surface %u (%ux%u pitch %u) holds "
		    "%u dwords, too small for a %u box at stride %u (%u "
		    "dwords) - the sentinel was NOT written and the draw was "
		    "NOT submitted, refusing\n", id, s->width, s->height,
		    s->bytesPerRow, total, box, gOP2DrawStride,
		    op2_draw_need(box));
		gOP2DrawStride = A306_DRAW_BOX_MAX;
		gOP2C3Geom = &kGeom64;
		gOP2DrawQuad = 0U;
		s->release();
		return false;
	}

	/*
	 * b578 -- THREE PRE-FILL CASES, ONE PER ARM OF THE PAIR, AND THE
	 * REASON THERE ARE THREE RATHER THAN TWO.
	 *
	 *   odd  arm                 the whole box      draw 1 starts from a
	 *                                                constructed destination
	 *   even arm, blend OFF      the LEFT HALF only draw 2 starts from the
	 *                                                sentinel
	 *   even arm, blend ON       nothing            draw 2 starts from the
	 *                                                odd arm's pixels
	 *
	 * The middle case exists because of an ambiguity that has no colour
	 * answer. If the even arm skipped the sentinel everywhere, then "the
	 * texture state is stale, so draw 2 repeated draw 1's colour" and "draw
	 * 2 never landed" would BOTH leave the odd arm's colour on the left
	 * half, and no reading of the frame could separate them. With the left
	 * half reset to 0xa5a5a5a5 the three states are three colours:
	 *
	 *   left 0xa5a5a5a5   draw 2 produced no fragments
	 *   left 0xffff00ff   draw 2 landed and sampled page B -- the state did
	 *                     NOT update across the arm boundary
	 *   left 0x8000ff00   draw 2 landed and sampled page A -- it DID
	 *
	 * The blend rung cannot have that sentinel, because its destination must
	 * be the other quad's output; that is why the blend is the second rung
	 * and why its verdict is gated on the first one's answer.
	 */
	if (gOP2FsArm && gOP2Overlap) {
		/*
		 * b579 -- F5 TEST 4: TWO NAMES, ONE FRAME.
		 *
		 * The blend is OFF for the whole boot, and that is a change
		 * of question rather than a regression: b578 asked whether the
		 * composite is a mix, and a mix of two colours is a
		 * computation. This asks whether the NAME selects the program,
		 * and the answer has to be an identity -- one half is one
		 * program's colour and the other half is the other's. A blend
		 * would turn both into a third value and the reading would
		 * stop being checkable.
		 *
		 * The page is PINNED to B on both arms (see the draw branches
		 * below), so the texture cannot be the variable: same page,
		 * same slot, same descriptor, same geometry, and the only
		 * thing that differs between the two arms is 40 bytes of
		 * program on the FS's own page.
		 *
		 * The write is the b558 protocol, applied per arm: put the
		 * program where the stage already looks, flush it, declare
		 * CACHE + CACHEINVALID from the bind of its own, draw. b558
		 * measured that this changes which program the VERTEX stage
		 * executes; b579 asks the fragment stage the same question,
		 * which has never been answered -- b558's own readback
		 * (SP_FS_CTRL_REG0 BUFFER) says the FS never moved all boot.
		 *
		 * A STATE VARIABLE, not a flag: b563's rule. The want is
		 * compared against what is in the page, so a program already
		 * there is not rewritten and a change always re-arms.
		 *
		 * b582 -- ALWAYS THE PROBE, on both arms. The program was
		 * b579's variable and b579 answered it; here it must be a
		 * CONSTANT or a stale reading could be the program instead of
		 * the constant block. Both arms run the probe, so the one
		 * write below happens once at the first arm and never again,
		 * and the boot's only moving part is c0.z.
		 *
		 * b620 -- AND THAT CONSTANT WAS AN UNCONDITIONAL WRITER. b582
		 * bought "the program cannot be the variable" with a write that
		 * happens on the first arm draw of every boot, into the same page
		 * the plugin's declared program goes to. b619 measured the cost
		 * rather than arguing it:
		 *
		 *   b552 DEFERRED BIND ... prog 1 [ca_uber_fragment_lp0_cp0_fo1]
		 *        page virt 0xfffffff003446000 phys 0x91b45000
		 *   b579 PROG at arm draw 2: FS page 0x91b45000 <- kIr3FsProbe
		 *
		 * so the declared program was written, then overwritten, and the
		 * band's page read the probe's own output (0xff78ffff) in both
		 * b618 and b619. `gOP2C3Prog` is written in exactly one place --
		 * this block (:22140) -- and never by the declare, so it is 0 at
		 * the first arm draw, `wantProg` is 1, and the write always fires.
		 *
		 * The fix is not to write something else; it is to write NOTHING.
		 * With `wantProbe` false, `wantProg` is 0, which EQUALS
		 * `gOP2C3Prog` 0, so the guard below is false and the page keeps
		 * whatever the declare put there. One immediate, no call added or
		 * removed, no condition restructured -- the b608-b612 class that
		 * boots, unlike the b603/b606/b607/b613 class that does not.
		 */
		const bool wantProbe = false;
		const uint32_t wantProg = wantProbe ? 1U : 0U;

		gOP2BlendOn = false;
		if (wantProg != gOP2C3Prog && gOP2ShaderFsVirt != NULL) {
			const uint32_t *prog = (wantProg == 0U) ?
			    kIr3SamTex : kIr3FsProbe;

			memcpy(gOP2ShaderFsVirt, prog,
			    A306_INSTRLEN * 8U);
			op2_flush_dcache((vm_offset_t)gOP2ShaderFsVirt,
			    PAGE_SIZE);
			gOP2C3Prog = wantProg;
			gOP2C3ProgN++;
			/*
			 * The re-arm. Consumed where the bind is emitted, at
			 * the top of drawInto(), which is after this write
			 * and before this arm's draw declares its page.
			 */
			gOP2FsFlipPending = true;
			IOLog("OP2 GPU8916 F4b-2b: b579 PROG at arm draw %u: "
			    "FS page 0x%08x <- %s, %u write(s) so far. "
			    "Odd arms sample page B (0xffff00ff); this arm "
			    "must give %s, and the frame must carry BOTH\n",
			    (unsigned)gOP2ArmN,
			    (unsigned)gOP2ShaderFsPhys,
			    (wantProg == 0U) ? "kIr3SamTex" : "kIr3FsProbe",
			    (unsigned)gOP2C3ProgN,
			    (wantProg == 0U) ? "0xffff00ff" : "0xffbfffff");
		}
	}
	{
		/*
		 * How much of the box the sentinel covers this arm: the whole
		 * box on the odd arm, the left half on an unblended even arm,
		 * nothing on a blended one.
		 */
		const uint32_t fillW = !gOP2FsArm ? 0U :
		    (!gOP2C3PairSecond ? box :
		    (gOP2BlendOn ? 0U : A306_OVERLAP_SPLIT));

		if (fillW > 0U) {
			uint32_t rr, cc;

			if (gOP2StrideSaid++ == 0U) {
				/*
				 * Integers only: a kext has no floating point
				 * here, and %.2f would either fail to link or
				 * fault in the printf. The row count is printed
				 * as hundredths.
				 */
				IOLog("OP2 GPU8916 F4b-2b: b559 WINDOW %ux%u at "
				    "stride %u = %u dwords from the base; b515 "
				    "read %u LINEARLY = %u.%02u rows here\n",
				    box, box, gOP2DrawStride,
				    op2_draw_need(box), region,
				    (dpr != 0U) ? (region / dpr) : 0U,
				    (dpr != 0U) ?
				    (((region % dpr) * 100U) / dpr) : 0U);
			}
			/*
			 * b578 -- `fillW`, not `box`: the sentinel covers the
			 * whole box on the odd arm and only the left half on an
			 * unblended even arm. The flush stays the full footprint
			 * because the stride is the surface's, and a partial row
			 * flush is not a thing this dcache operation does.
			 */
			for (rr = 0; rr < box; rr++) {
				uint32_t *row =
				    kb + (uint64_t)rr * gOP2DrawStride;

				for (cc = 0; cc < fillW; cc++) {
					row[cc] = 0xa5a5a5a5U;
				}
			}
			op2_flush_dcache((vm_offset_t)kb,
			    (vm_size_t)op2_draw_need(box) * 4U);
		}
	}

	/*
	 * b567 -- F5 TEST 3b: TWO QUADS THAT OVERLAP.
	 *
	 * b566 proved the RB reads the destination and applies both factors. The
	 * composite F5 asks for is the same mechanism with a PARTIAL overlap: two
	 * quads, one covering the whole box and one covering only its left half,
	 * so ONE FRAME carries three regions -- the first quad alone, the
	 * overlap, and nothing else. If the overlap is the second quad's colour
	 * the RB replaced it; if it is a mix, the composite is real.
	 *
	 * Neither a second vertex page nor a second program is needed:
	 *
	 *   the overlap   GRAS_SC_SCREEN_SCISSOR (0x2074) is written from
	 *                 gOP2C3ScissorW on every draw, so the second draw is
	 *                 clipped to x < 32 with one global -- no vertex moves,
	 *                 and b435's "a new address" rule does not apply to a
	 *                 scissor at all.
	 *   the colour    mip[0] follows gOP2TexB, which drawPrepare() writes
	 *                 from a flag, so the two draws differ by ONE DWORD in
	 *                 the mip table -- the b565 mechanism, unchanged.
	 *
	 * The destination of draw 2 is draw 1's output, which is constructed here
	 * and not inherited: the pre-fill above puts 0xa5a5a5a5 in the box, draw 1
	 * overwrites it opaquely, and draw 2 blends into that.
	 *
	 * THE PREDICTION IS COMPUTED PER CHANNEL, NOT TYPED. Draw 1 is page B
	 * (magenta, alpha 1.0). Draw 2 is page A, whose (4,8) texel is green at
	 * alpha 0x80, so with the blend off the left half is 0x8000ff00 and with
	 * it on it is
	 *
	 *   R = 0*(128/255) + 255*(127/255) = 127   (0x7f)
	 *   G = 255*(128/255) + 0*(127/255) = 128   (0x80)
	 *   B = 0*(128/255) + 255*(127/255) = 127   (0x7f)
	 *
	 * i.e. 0x??7f807f. Both RGB terms are exact -- 255 divides -- so the
	 * RGB cannot depend on the RB's rounding; alpha's product does not, which
	 * is why the verdict masks it. Averaging the packed DWORDS instead
	 * (0.5*0x8000ff00 + 0.5*0xffff00ff) would have predicted 0xbf7f807f and
	 * a wrong 0xc0ff80ff before that: a dword is four channels, not a number.
	 *
	 * 0x8000ff00 -- the second quad's colour -- is exactly the "last quad
	 * wins" the test has to exclude, and it is the same green page A's texel
	 * has in rung 1, so a boot where the second draw never lands reads as
	 * "left half unchanged from rung 1" and not as a pass.
	 */
	/*
	 * b594 -- AND THE PAIR IS AN ARM'S DRAW, SO IT IS GATED ON THE ARM.
	 *
	 * This was `if (gOP2Overlap)` and that one condition is the whole of
	 * b590..b593's 32 px. `gOP2Overlap` is STICKY: it turns on at the first
	 * arm past A306_OVERLAP_ARM (:4197) and is never cleared, because the
	 * F5 test owns every draw for the rest of the boot. But the M3 band is
	 * not an arm -- it draws from the framebuffer's vsync workloop on
	 * `gOP2FsArm == 0` -- so it entered this block and was drawn as the
	 * test's SECOND quad, with `gOP2C3ScissorW = A306_OVERLAP_SPLIT` (32)
	 * set two lines below. The band has never had a draw of its own.
	 *
	 * b593 measured it rather than inferred it. For the band's submission,
	 * with the vertex page holding 1242.0 (0x449b4000), fbdim 0x004004da
	 * and the window scissor 0x00ff04d9 both correct, the screen scissor
	 * came out 0x00ff001f -- x2 = 31, not 1241 -- and
	 * `br = (ScissorX + sw - 1) | ((sh - 1) << 16)` says `sw` was 32.
	 * sw is `gOP2C3ScissorW ? gOP2C3ScissorW : gOP2C3Geom->w`, and
	 * gOP2C3Geom->w was 1242 in the same submission, so the override was
	 * set -- by this block, for this draw.
	 *
	 * That also explains, exactly, what b591 and b592 could not: b591's
	 * clear at the end of the pair is correct hygiene and is KEPT, but it
	 * cannot help the band because the band re-sets the global one line
	 * after entering. b592 saw the clear move the CONTROL (2048 -> 4096,
	 * since the control runs before this block) and not the band, and
	 * concluded the scissor was excluded. The truth is narrower and was
	 * one line away: the band was never clipped by inherited state, it was
	 * clipped by its own draw, because its own draw was the wrong draw.
	 *
	 * The gate matches the one the F5 name test above already uses
	 * (`gOP2FsArm && gOP2Overlap`, :21218): both are arm experiments, and
	 * an arm is the only thing either can mean. With it, the band falls to
	 * the plain `surface` branch below with gOP2DrawGeom 1242x256 and the
	 * override at 0, so the screen scissor is 1241 like the window one.
	 */
	if (gOP2Overlap && gOP2FsArm) {
		/*
		 * b578 -- THE PAIR: ONE DRAW PER ARM, TWO ARMS PER FRAME.
		 *
		 * b577 closed the within-arm question. Slot 14 pointed at page
		 * A for draw 2, the descriptor was byte-identical to draw 1's
		 * (INDX pinned 14, identity swizzle), and draw 2 still sampled
		 * page B. The table is latched for a second draw exactly as the
		 * descriptor is -- the whole texture state is captured once per
		 * ARM. But b565 moved the same entry ACROSS arms and the colour
		 * followed, so the state does update at an arm boundary.
		 *
		 * So the composite moves across the boundary instead of trying
		 * to break the latch:
		 *
		 *   odd  arm   pre-fill, then draw 1: whole box from page B
		 *   even arm   NO pre-fill, then draw 2: left half from page A
		 *
		 * The even arm's right half is the odd arm's own output, never
		 * repainted. That is the control, and it is also the proof that
		 * the surface persists between arms -- if it did not, the right
		 * half would not be page B's magenta.
		 */
		const bool second = gOP2C3PairSecond;
		uint32_t mipb1 = 0U;

		if (!second) {
			/*
			 * Draw 1: the whole box from page B, no blend. The
			 * pre-fill has already run (it is skipped only on the
			 * second arm), so this paints over 0xa5a5a5a5 and the
			 * frame starts from a constructed destination.
			 */
			gOP2BlendOn = false;
			gOP2C3ScissorX = 0U;
			gOP2C3ScissorW = 0U;
			gOP2TexB = true;
			gOP2C3DescSwiz = 0U;
			if (!gOP2GPU8916Instance->drawPrepare() ||
			    !drawInto(tgt, kb, total, box, "pair A", &m)) {
				gOP2C3ScissorW = 0U;
				gOP2DrawStride = A306_DRAW_BOX_MAX;
				gOP2C3Geom = &kGeom64;
				gOP2DrawQuad = 0U;
				s->release();
				return false;
			}
			mipb1 = (gOP2ConstVirt != NULL) ?
			    *(const uint32_t *)((uintptr_t)gOP2ConstVirt +
			    A306_TEX_PAGE_MIP_B) : 0U;
			/*
			 * b578 -- carried to the even arm, which prints it.
			 */
			gOP2C3MipBPrev = mipb1;
		} else {
			/*
			 * Draw 2: the left half. b579 -- PAGE B, the same
			 * page the odd arm sampled. In b578 this arm moved
			 * the page to A and that was the variable; here the
			 * page must NOT move, or a colour change could be
			 * the texture instead of the program.
			 */
			gOP2C3ScissorX = 0U;
			gOP2C3ScissorW = A306_OVERLAP_SPLIT;
			gOP2TexB = true;
			gOP2C3DescSwiz = 0U;
			if (!gOP2GPU8916Instance->drawPrepare() ||
			    !drawInto(tgt, kb, total, box, "pair B", &m)) {
				gOP2C3ScissorW = 0U;
				gOP2DrawStride = A306_DRAW_BOX_MAX;
				gOP2C3Geom = &kGeom64;
				gOP2DrawQuad = 0U;
				s->release();
				return false;
			}
			mipb1 = (gOP2ConstVirt != NULL) ?
			    *(const uint32_t *)((uintptr_t)gOP2ConstVirt +
			    A306_TEX_PAGE_MIP_B) : 0U;
		}
		/*
		 * b591 -- THE SCISSOR IS CLEARED, AND b592/b594 NARROWED WHAT THAT
		 * BUYS. Read this before trusting the paragraph's original claim.
		 *
		 * `gOP2C3ScissorW` is set to A306_OVERLAP_SPLIT (32) for the
		 * second draw above and was cleared ONLY on the failure path, so
		 * on the success path it outlived its draw. Clearing it here is
		 * correct hygiene and it stays: a draw must not leave state the
		 * next draw did not ask for.
		 *
		 * It is NOT the fix for the M3 band, and b592 measured that: with
		 * this line in place the band still wrote 32 px of a 1242-px quad,
		 * while the CONTROL draw into the driver's own 64x64 page went
		 * from `changed 2048/4096` to `4096/4096`. One clear, one draw
		 * moved, one did not.
		 *
		 * b593 explained the dissociation. The control runs BEFORE the
		 * pair block and the band ran INSIDE it -- `gOP2Overlap` is sticky,
		 * the block had no arm test, and the band draws on
		 * `gOP2FsArm == 0`. So the band's own submission re-set this global
		 * one line after entering, and no clear at the leak could reach a
		 * draw that sets it again. The real fix is the block's gate
		 * (`gOP2Overlap && gOP2FsArm`, b594), which is what keeps a draw
		 * that is not an arm out of a pair that is two arms by definition.
		 */
		gOP2C3ScissorW = 0U;
		/*
		 * b580 -- THE ARM'S OWN RING POSITION, printed for EVERY arm.
		 *
		 * This is the whole of b580's change: no mechanism, no colour,
		 * no geometry. `start` is where the draw's stream began in the
		 * 16,384-dword ring, `w` how long it was, `wrap` whether the
		 * append padded past the end, `landed` the fences, and `wp`/
		 * `rp` the pointers the append saw. `arm` and `seq` are both
		 * printed because the arm number is the sweep's and the draw
		 * sequence is the machine's -- the anomaly has a period of
		 * about 30 DRAWS, which is a different clock from 30 arms.
		 *
		 * Kept on its own line on purpose: the REGIONS line already
		 * carries eight fields and IOLog cuts at about 250 characters,
		 * so a field added there would be a field the verdict silently
		 * reads as absent.
		 */
		IOLog("OP2 GPU8916 F4b-2b: b580 ARM arm %u pair %u seq %u "
		    "start %u w %u need %u wrap %u landed %u "
		    "wp %u->%u rp %u\n",
		    (unsigned)gOP2ArmN,
		    (unsigned)(second ? 1U : 0U),
		    (unsigned)gOP2C3RingSeq,
		    (unsigned)gOP2C3RingStart,
		    (unsigned)gOP2C3RingW,
		    (unsigned)gOP2C3RingNeed,
		    (unsigned)gOP2C3RingWrap,
		    (unsigned)gOP2C3RingLanded,
		    (unsigned)gOP2C3RingWp0,
		    (unsigned)gOP2C3RingWp1,
		    (unsigned)gOP2C3RingRp1);
		/*
		 * b581 -- WHEN, on its own line for the reason above: b580's
		 * line is already about 200 characters and IOLog cuts near
		 * 250, so four more fields would have fallen off the end and
		 * the verdict would have read them as absent.
		 *
		 * `gap` is 0 on the first arm that prints, because there is no
		 * previous line to measure from. That is not a measurement of
		 * zero and the verdict must exempt it rather than average it in
		 * -- the same distinction §7.106 paid for with arm 2's mipb0.
		 */
		{
			const uint64_t nowT = mach_absolute_time();
			const uint32_t gap  = (gOP2C3ArmPrevT != 0ULL) ?
			    op2_c3_ticks_to_us(nowT - gOP2C3ArmPrevT) : 0U;

			gOP2C3ArmPrevT = nowT;
			IOLog("OP2 GPU8916 F4b-2b: b581 T arm %u pair %u "
			    "seq %u gap %u us dur %u us fv 0x%08x subs %u\n",
			    (unsigned)gOP2ArmN,
			    (unsigned)(second ? 1U : 0U),
			    (unsigned)gOP2C3RingSeq,
			    (unsigned)gap,
			    (unsigned)gOP2C3ArmDurUs,
			    (unsigned)gOP2C3ArmFence,
			    (unsigned)gOP2C3ArmSubs);
		}
		/*
		 * b567 -- THE THREE REGIONS OF ONE FRAME, NAMED.
		 *
		 * `first` is dword 0 of the box -- row 0, col 0 -- which is in
		 * the LEFT half, so the draw line above cannot say anything
		 * about the right half at all. The whole test is "these two
		 * halves disagree", so both have to be printed or the verdict
		 * would be reading one region and claiming two.
		 *
		 * Col 31 and col 32 are both printed because they are the two
		 * sides of the scissor edge: if the clip is off by one the pair
		 * is where it shows, and a single probe at col 32 would report
		 * "the right half is magenta" for a box clipped at 33.
		 *
		 * Read AFTER draw 2, so the left half is draw 1's output blended
		 * with draw 2's, which is the thing being measured.
		 *
		 * b578 -- AND ONLY ON THE SECOND ARM OF THE PAIR. The odd arm
		 * paints the whole box and is not a frame of the composite; a
		 * line from it would put 0xffff00ff on both halves into the
		 * verdict as if the page had failed.
		 */
		if (second) {
			/*
			 * Indices from `box`, not from the macro: the gather is
			 * box dwords a row, so a caller that drew a smaller box
			 * would make a macro-derived index read the next arm's
			 * memory. Clamped, so the line is always four dwords of
			 * THIS box even when the split is outside it.
			 */
			const uint32_t *r0 = gOP2DrawBox;
			const uint32_t last = (box > 0U) ? (box - 1U) : 0U;
			const uint32_t cA = (last < A306_OVERLAP_SPLIT - 1U) ?
			    last : (A306_OVERLAP_SPLIT - 1U);
			const uint32_t cB = (last < A306_OVERLAP_SPLIT) ?
			    last : A306_OVERLAP_SPLIT;

			/*
			 * b575 -- `desc` is the descriptor dword READ BACK out
			 * of the constant page after draw 2's drawPrepare, and
			 * the flag beside it is that page compared against what
			 * this drawPrepare was asked to write. Printing only the
			 * value would be a measurement of the writer, which this
			 * project's own rule forbids: a page that does not hold
			 * the probe value cannot test the probe.
			 *
			 * The expected dword is NOT printed -- it is a constant,
			 * and a constant repeated on sixty lines is not a
			 * description of any of them. The verdict recomputes it
			 * field by field from a3xx.xml and checks both the number
			 * and the flag.
			 *
			 * The line is kept SHORT on purpose: IOLog cuts at about
			 * 250 characters, and a field that falls off the end is a
			 * field the verdict silently reads as absent. `c63` and
			 * `r63 c0` are gone for that reason -- c32 is the right
			 * half's near edge and c31 the left half's far edge, and
			 * that pair is the scissor boundary the test needs.
			 */
			/*
			 * b578 -- `pair 1` marks the compositing arm, `blend` is
			 * the rung, and `mipb` is slot 14's entry as THIS arm
			 * wrote it: page A here, page B on the odd arm. The pair
			 * is printed because the mechanism is now two arms, and
			 * a line that named only one of them would leave the
			 * other side of the variable unmeasured.
			 */
			/*
			 * b579 -- `prog` is the variable now, so it is the
			 * field that has to be on the line: a verdict cannot
			 * say "the name selected" if the capture never says
			 * which name the arm ran. The page fields are dropped
			 * rather than shortened -- the page is PINNED to B on
			 * both arms in this boot, so mipb/mipb0 would be two
			 * more numbers that cannot differ, and IOLog cuts at
			 * about 250 characters.
			 */
			const uint32_t desc = (gOP2ConstVirt != NULL) ?
			    *(const uint32_t *)((uintptr_t)gOP2ConstVirt +
			    A306_TEX_PAGE_CONST) : 0U;
			const uint32_t want = A306_TEXCONST0;

			IOLog("OP2 GPU8916 F4b-2b: b579 REGIONS arm %u pair 1 "
			    "prog %s box %u c0=0x%08x c%u=0x%08x c%u=0x%08x "
			    "desc 0x%08x %s\n",
			    (unsigned)gOP2ArmN,
			    (gOP2C3Prog == 0U) ? "DECLARED" : "PROBE",
			    box, r0[0], cA, r0[cA], cB, r0[cB],
			    (unsigned)desc,
			    (desc == want) ? "IDENTITY" : "DESC-MOVED");
		}
		gOP2TexB = false;
	} else {
		/*
		 * b594 -- THIS IS THE BAND'S OWN DRAW, AND IT SAYS SO.
		 *
		 * Before this boot the band never reached here: the pair block
		 * above caught it on a sticky `gOP2Overlap` and drew it as the
		 * F5 test's second quad. The line is the boot's own statement
		 * of which branch ran -- a 1242-wide band with a correct
		 * scissor and a 32-wide one with `BAND PLAIN` absent are two
		 * different failures, and only the log can tell them apart.
		 */
		if (gOP2M3BandW != 0U) {
			IOLog("OP2 GPU8916 F4b-2b: b594 BAND PLAIN geom %ux%u "
			    "pitch %u -- the band is not an arm, so the pair "
			    "block did not take it\n",
			    (unsigned)gOP2C3Geom->w, (unsigned)gOP2C3Geom->h,
			    (unsigned)gOP2C3Geom->pitch);
		}
		if (!drawInto(tgt, kb, total, box, "surface", &m)) {
			gOP2DrawStride = A306_DRAW_BOX_MAX;
			gOP2C3Geom = &kGeom64;
			gOP2DrawQuad = 0U;
			s->release();
			return false;
		}
	}
	gOP2DrawStride = A306_DRAW_BOX_MAX;
	gOP2C3Geom = &kGeom64;
	gOP2DrawQuad = 0U;

	out->landed  = m.landed;
	out->box     = box;
	out->changed = m.changed;
	out->total   = m.total;
	out->outside = m.outside;
	out->first   = m.first;
	out->minRow  = m.minRow;
	out->maxRow  = m.maxRow;
	out->minCol  = m.minCol;
	out->maxCol  = m.maxCol;
	out->us      = m.us;
	out->phys    = phys;

	/*
	 * One line, and every number in it is one the verdict tests. It says
	 * `fences` and NOT `ok`: b500 printed a dword called `ok` here that
	 * meant `landed == 4` while the OP2 KMD line immediately below printed
	 * `ok` for this function's return value, and the two disagreed on the
	 * same submission.
	 */
	IOLog("OP2 GPU8916 F4b: draw id %u phys 0x%08x %ux%u pitch %u box "
	    "%u geom %ux%u/%u fences %u/4 changed %u/%u box r%u-%u "
	    "c%u-%u outside %u first 0x%08x %u us\n",
	    id, tgt, s->width, s->height, s->bytesPerRow, box,
	    gOP2DrawGeom.w, gOP2DrawGeom.h, gOP2DrawGeom.pitch, m.landed,
	    m.changed, m.total,
	    m.minRow, m.maxRow, m.minCol, m.maxCol, m.outside, m.first, m.us);

	s->release();
	return true;
}
void
OP2GPU8916::stop(IOService *provider)
{
	/* Clocks and the domain stay as we found them: userland may be using it. */
	IOService::stop(provider);
}

/*
 * b588 -- THE TWO HALVES OF THE DRAW LOCK.
 *
 * begin() is deliberately the only way to set gOP2DrawLocked, and it is the
 * only place the contention counter moves. `IOLockTryLock` first so that a
 * collision is COUNTED rather than merely survived: b587's whole finding is
 * that two threads were inside drawSurface() and nothing said so, and a lock
 * that silently serialises would leave the boot just as uninformative about
 * whether the two paths ever meet. `waited N` on the M3 line is the collision,
 * seen.
 */
extern "C" bool
op2_gpu8916_draw_begin(void)
{
	if (gOP2DrawLock == NULL) {
		if (gOP2DrawLockNoAlloc++ == 0U) {
			IOLog("OP2 GPU8916 F4b-2b: b588 draw lock is NULL -- "
			    "the draw proceeds UNLOCKED and any reading from "
			    "this boot is a reading of two threads\n");
		}
		gOP2DrawLocked = 1U;
		return false;
	}
	if (!IOLockTryLock(gOP2DrawLock)) {
		gOP2DrawLockWait++;
		if (gOP2DrawLockWait == 1U) {
			IOLog("OP2 GPU8916 F4b-2b: b588 DRAW LOCK CONTENDED -- "
			    "another thread was inside drawSurface(); this "
			    "draw waited for it. b587's panic was this without "
			    "the wait\n");
		}
		IOLockLock(gOP2DrawLock);
	}
	gOP2DrawLocked = 1U;
	return true;
}

extern "C" void
op2_gpu8916_draw_end(void)
{
	gOP2DrawLocked = 0U;
	if (gOP2DrawLock != NULL) {
		IOLockUnlock(gOP2DrawLock);
	}
}

extern "C" uint32_t
op2_gpu8916_draw_waited(void)
{
	return gOP2DrawLockWait;
}

/*
 * b587 -- M3, STEP ONE: A DRAW INTO A NAMED SURFACE, FROM OUTSIDE THE PLUGIN.
 *
 * Every F5 result so far was measured inside the arm sweep, and the sweep
 * draws into a helper surface that the plugin picks -- "the first surface
 * that can hold the box". So the driver has been proved correct on a surface
 * nobody is looking at, while the panel reads nz ~212 of 43,056.
 *
 * The scanout is a surface in this driver's own table: OP2Framebuffer creates
 * it over LK's framebuffer with op2_surface_create_physical() and logs its id
 * ("default surface %u"). On this device that id is 1. Nothing in the F5 work
 * needed to know that, and nothing in it could use it.
 *
 * So this is the missing half of M3: the same drawSurface() the sweep calls,
 * pointed at the surface the display pipe is actually reading. It is
 * deliberately the same entry point and the same box -- the only variable is
 * WHICH SURFACE, which is the one thing the sweep could never vary.
 *
 * The reference agrees that a blit is a draw and not a special path: fd3's
 * GMEM blit (ref/fd3/fd3_gmem.c:539-559) is a program, a vertex buffer and
 * texture coordinates, i.e. exactly what kIr3SamTex already is here.
 *
 * Called from the framebuffer's vsync handler on a boot argument, once, so a
 * failure is one line in a log and not a stalled display.
 *
 * b588 -- AND IT TAKES THE LOCK. b587 did not, ran concurrently with the
 * plugin's sweep, and the kernel died in the namecache with two of arm 19's
 * pixels where a `struct namecache *` belongs (§7.120). `waited` on the line
 * below is how many draws blocked on this one: 0 means the sweep was idle,
 * and anything else is the collision that used to be a panic.
 */
extern "C" int
op2_gpu8916_draw_band(uint32_t id, uint32_t box, uint32_t w, uint32_t h,
    uint32_t tag, uint32_t alpha, uint32_t clipW, uint32_t var)
{
	OP2GPU8916::DrawResult d;
	uint32_t waited;
	bool locked;

	if (gOP2GPU8916Instance == NULL) {
		IOLog("OP2 GPU8916 F4b-2b: b587 M3 surface %u -- the GPU service is "
		    "not up, so there is nothing to draw with\n", (unsigned)id);
		return -1;
	}
	locked = op2_gpu8916_draw_begin();
	waited = op2_gpu8916_draw_waited();
	/*
	 * b599 -- THE TAG THIS DRAW WILL RENDER, AND IT IS SET HERE.
	 *
	 * Set AFTER the lock, because the sweep writes the same field from
	 * drawPrepare() under that same lock: a value set before begin()
	 * could be replaced by an arm that got in first, and the band would
	 * then render that arm's tag -- which is b598's reading, arrived at
	 * by accident. Under the lock there is no window.
	 *
	 * `tag 0` means "no override", so the band's ordinary draw is
	 * bit-identical to b596's and the two-layer result has a control in
	 * the same boot: layer A is the sweep's tag, layer B is 255.
	 */
	gOP2BandTag = tag;
	/*
	 * b601 -- ALPHA IMPLIES THE BLEND, AND THAT IS A DELIBERATE PAIRING.
	 *
	 * `gOP2BlendOn` is what puts A306_MRT0_CONTROL_BLEND and
	 * A306_MRT0_BLEND_MIX into the 0x20c0 packet (:10539). With it false
	 * the RB writes the fragment's colour and never reads the
	 * destination -- so a draw with alpha 0.5 and no blend would write
	 * 0x80ffffff and the alpha byte would be a number nothing consumed.
	 * An alpha with no blend is not a weaker test, it is a different
	 * question ("does the alpha byte reach the surface") from the one
	 * this round asks ("does the RB use it"), so the two travel together
	 * and the print below says which of them was on.
	 *
	 * Both are set AFTER the lock and cleared on BOTH exit paths, for
	 * the reason the tag is: the sweep builds the same packet, and a
	 * blend left on would change every draw that follows -- the b560
	 * shape, a flag with no writer still set.
	 */
	gOP2BandAlpha = alpha;
	if (alpha != 0U) {
		gOP2BlendOn = true;
	}
	/*
	 * b602 -- THE SCISSOR, SET HERE FOR THE SAME REASON AS THE TAG.
	 *
	 * It is read when the stream is BUILT, inside drawSurface(), so setting
	 * it before the call is enough -- but it must be set under the lock,
	 * because the sweep's pair block writes the same global (`:21505`,
	 * gated on `gOP2FsArm` since b594) and a value set outside the lock
	 * could be replaced by a draw that got in first. That is b598's reading
	 * arrived at by accident, one global over.
	 */
	gOP2BandClipW = clipW;
	if (clipW != 0U) {
		gOP2C3ScissorW = clipW;
	}
	/*
	 * b603 -- THE VARYING, SET UNDER THE LOCK FOR THE SAME REASON.
	 *
	 * It is read twice, both times while the stream is being built inside
	 * drawSurface(): once to select kIr3FsVarTex into the FS page, once to
	 * emit the four linkage registers. Setting it before the call is
	 * enough, but it must be under the lock because the sweep builds the
	 * same stream and a value set outside it could be replaced by a draw
	 * that got in first -- b598's reading arrived at by accident, one
	 * global over.
	 */
	gOP2BandVar = var;
	/*
	 * b619 -- the texture state stays ON, exactly as b618 had it, even though
	 * the telltale does not sample. One variable per boot: the program's
	 * dwords are the only difference from b618, so if the page moves it moved
	 * because of them. Turning the texture state off would be a second change
	 * and would make the packet length differ as well.
	 */
	gOP2BandTex = 1U;
	IOLog("OP2 GPU8916 F4b-2b: b623 band %ux%u var %u -- the varying is "
	    "written to the colour, so the criterion is the CONTENT: every "
	    "dword must carry R 0x40, and empty is exactly 0xff400000\n",
	    (unsigned)w, (unsigned)h, (unsigned)var);
	if (var != 0U) {
		IOLog("OP2 GPU8916 F4b-2b: b623 VAR %ux%u -- the FS reads the "
		    "varying (ldlv l[0]) and writes it STRAIGHT to the colour: "
		    "B,G = the varying, R = 0x40 marker, A = 0xff. Empty reads "
		    "0xff400000; a position reads a ramp carrying R 0x40\n",
		    (unsigned)w, (unsigned)h);
	}
	if (tag != 0U || alpha != 0U) {
		IOLog("OP2 GPU8916 F4b-2b: b601 DRAW %ux%u tag %u alpha 0x%08x "
		    "blend %u -- alpha is c1.x -> r0.w -> A, the colour is "
		    "c0.z -> r0.z -> R\n", (unsigned)w, (unsigned)h,
		    (unsigned)tag, (unsigned)alpha,
		    (unsigned)(gOP2BlendOn ? 1U : 0U));
	}
	if (clipW != 0U) {
		/*
		 * The clip is printed with the register pair it will produce,
		 * computed the same way the emitter computes it, so the line
		 * and the submission cannot disagree -- b593's `sw 32` beside
		 * `w 1242` is the defect this shape prevents.
		 */
		IOLog("OP2 GPU8916 F4b-2b: b602 CLIP %ux%u scissor %u "
		    "tl 0x%08x br 0x%08x -- the columns outside it must stay "
		    "the sentinel\n", (unsigned)w, (unsigned)h,
		    (unsigned)clipW,
		    (unsigned)gOP2C3ScissorX,
		    (unsigned)((gOP2C3ScissorX + clipW - 1U) |
		    ((h - 1U) << 16)));
	}
	/*
	 * b599 -- AND THE LINE NAMES WHAT WILL BE WRITTEN, NOT WHAT WAS ASKED
	 * FOR. `tag 0` is not "constant zero": it is "no override", so the
	 * field gets `op2_b582_arm_const(gOP2ArmN)` and printing arm_const(0)
	 * would be a label contradicting the draw -- the b593 defect class
	 * (`sw 32` beside `w 1242`) one round later. The arm number is read
	 * here under the lock, so it is the one drawPrepare will use.
	 */
	if (tag != 0U) {
		IOLog("OP2 GPU8916 F4b-2b: b599 TAG %ux%u tag %u -> c0z 0x%08x "
		    "-- the FS writes c0.z into RED, so this is the colour, "
		    "asked for in advance\n", (unsigned)w, (unsigned)h,
		    (unsigned)tag, (unsigned)op2_b582_arm_const(tag));
	} else {
		IOLog("OP2 GPU8916 F4b-2b: b599 TAG %ux%u tag 0 -> no override, "
		    "the sweep's tag: arm %u -> c0z 0x%08x\n", (unsigned)w,
		    (unsigned)h, (unsigned)gOP2ArmN,
		    (unsigned)op2_b582_arm_const(gOP2ArmN));
	}
	/*
	 * b595 -- b591's inherited-scissor print is retired, and the reason is
	 * that the thing it watched for is now prevented rather than observed.
	 *
	 * The print existed to catch `gOP2C3ScissorW` surviving the F5 pair
	 * block. b594 removed the mechanism: that block is gated on
	 * `gOP2FsArm`, so it cannot run for a draw that is not an arm, and the
	 * band is not an arm. A print that says "all three are 0" on every boot
	 * for the rest of the port is a line the next reader has to explain --
	 * §7.116's lesson, one round later. What replaces it as the guard is
	 * `b594 BAND PLAIN` in drawSurface() plus the band's own `changed`:
	 * a band clipped to 32 px again would print the same BAND PLAIN line
	 * and a `changed` of 2048/4096, so the regression is still caught, by
	 * the measurement rather than by a witness to the state that causes it.
	 */
	/*
	 * b589 -- the band lives for exactly one draw. Cleared on both paths so
	 * a refusal cannot leave the sweep drawing bands: `gOP2FsArm` guards the
	 * reader, and a global that outlives its draw is the b560 shape of
	 * defect -- a flag with no writer still set.
	 */
	gOP2M3BandW = w;
	gOP2M3BandH = h;
	if (!OP2GPU8916::drawSurface(id, box, &d)) {
		gOP2M3BandW = 0U;
		gOP2M3BandH = 0U;
		gOP2BandTag = 0U;      /* b599: cleared on the refusal path too */
		gOP2BandAlpha = 0U;    /* b601: and the alpha with it */
		gOP2BandClipW = 0U;    /* b602: and the scissor */
		gOP2C3ScissorW = 0U;
		gOP2BandVar = 0U;      /* b603: and the varying */
		gOP2BandTex = 0U;      /* b618: and the band's texture state */
		gOP2BlendOn = false;
		op2_gpu8916_draw_end();
		IOLog("OP2 GPU8916 F4b-2b: b587 M3 surface %u box %u REFUSED by "
		    "drawSurface -- the reason is the line above this one\n",
		    (unsigned)id, (unsigned)box);
		return -2;
	}
	gOP2M3BandW = 0U;
	gOP2M3BandH = 0U;
	gOP2BandTag = 0U;          /* b599: the override is one draw long */
	gOP2BandAlpha = 0U;        /* b601: and so is the alpha */
	gOP2BandClipW = 0U;        /* b602: and the scissor */
	gOP2C3ScissorW = 0U;
	gOP2BandVar = 0U;          /* b603: and the varying */
	gOP2BandTex = 0U;          /* b618: and the band's texture state */
	gOP2BlendOn = false;       /* b601: the blend goes with it */
	op2_gpu8916_draw_end();
	/*
	 * Every field is printed, and `changed` is the one that matters: a draw
	 * that reports first == the right colour but changed == 0 did not write,
	 * which is the b514 lesson. `outside` says whether the box is where the
	 * geometry says, and minRow/maxRow place it on the panel so the panel
	 * readout can be compared against the same 64 rows.
	 *
	 * b589 -- `band %ux%u` is what the vertex page held. With a band the
	 * measurement window is still 64x64, so `outside 1` is the expected
	 * reading and `changed` stays comparable with every earlier boot.
	 */
	IOLog("OP2 GPU8916 F4b-2b: b587 M3 surface %u box %u phys 0x%llx "
	    "landed %u changed %u/%u first 0x%08x rows %u..%u cols %u..%u "
	    "outside %u us %u lock %u waited %u band %ux%u\n",
	    (unsigned)id, (unsigned)box, (unsigned long long)d.phys,
	    (unsigned)d.landed, (unsigned)d.changed, (unsigned)d.total,
	    (unsigned)d.first, (unsigned)d.minRow, (unsigned)d.maxRow,
	    (unsigned)d.minCol, (unsigned)d.maxCol, (unsigned)d.outside,
	    (unsigned)d.us, locked ? 1U : 0U, waited, (unsigned)w, (unsigned)h);
	return (int)d.changed;
}

/*
 * b599 -- TWO LAYERS THAT CAN BE TOLD APART, AND THE LEVER b598 NAMED.
 *
 * b596 proved a layer's EXTENT is the geometry's (512 rows doubled the band
 * exactly). What M4 needs next is two layers in one frame that differ in
 * something a probe can see, and the band's vertex page has neither a y offset
 * nor a second colour -- so the two have to differ in what the fragment stage
 * produces.
 *
 * b597 tried the texture page and got a negative: the same cyan on page A and
 * page B, `other 0` on both, 8/8 reps. b598 then read the four constants the
 * draw actually loads and settled it -- `prog 1` is kIr3FsProbe, which is
 * constants-only and has no sampler, and `c0.z` is `0.470703125 = 120.5/256`,
 * the texel centre of texel 120, which is the sweep's LAST arm. The probe
 * writes `c0.z` into RED, so the band's 0xff78ffff is `0x78` = 120 = that
 * arm's tag. The band has never had a colour of its own; it renders the tag
 * the sweep left behind, and no page can move a constant.
 *
 * So the lever is the constant, and the mechanism is `gOP2BandTag` (defined
 * with the geometry globals at :5221). `op2_gpu8916_draw_band` takes the tag
 * as its fifth argument, sets it under the draw lock for exactly one draw, and
 * clears it on both exit paths. Tag 0 means "no override": the band's ordinary
 * draw is bit-identical to b596's, which is why layer A in this boot is also
 * the control.
 *
 * The tag the second layer asks for is 255, chosen because `op2_b582_arm_const`
 * computes it out to 1.0 exactly -- m = ceil(255*512/255) = 512, j = 9, so
 * (127+9-9)<<23 = 0x3f800000 and the mantissa is zero -- and 1.0 saturates RED
 * to 0xff. White is the one value the probe's `ours` classifier cannot absorb
 * (it wants R in 0x60..0x90), so a second layer lands in `other` BY NAME
 * rather than by inference. The prediction is therefore arithmetic, not a
 * guess: `ours` halves to 317952 and `other` is 317952 of 0xffffffff.
 *
 * No wrapper is left here. b597's `op2_gpu8916_draw_band_page` existed only to
 * flip `gOP2TexB`, and b597/b598 proved that flip changes nothing; keeping it
 * would leave a lever in the tree that the port has already measured as inert.
 * The framebuffer now calls `op2_gpu8916_draw_band` directly, once per layer,
 * with the tag it wants.
 */
extern "C" int
op2_gpu8916_draw_into(uint32_t id, uint32_t box)
{
	return op2_gpu8916_draw_band(id, box, 0U, 0U, 0U, 0U, 0U, 0U);
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
