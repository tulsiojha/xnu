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
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <string.h>

#include "OP2GPU8916.h"
#include "OP2GPU8916Ucode.h"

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
 * quadwords -- taken from our own a4xx driver (OP2GPU.cpp:461 writes
 * "(12 & 0x3f)" for its 32 KiB ring), not from memory. NO_UPDATE (bit 27)
 * means the CP does not write RPTR back to memory, so RPTR is read from its
 * register instead of a shadow.
 *
 * WPTR and RPTR are in DWORDS, not bytes: OP2GPU.cpp advances fWPTR by one per
 * dword and reduces the register by OP2_GPU_RB_DWORDS.
 */
#define A306_RB_BYTES               (32U * 1024U)
#define A306_RB_DWORDS              (A306_RB_BYTES / 4)
#define A306_RB_BUFSZ               (12U)   /* log2(32768 / 8) */
/*
 * The ring the CP believes in, which is not the ring we allocated.
 *
 * CP_RB_CNTL.RB_BUFSZ is 12 and the field means log2(size in dwords), so the
 * CP addresses 2^12 = 4096 dwords = 16 KiB of the 32 KiB fRingVirt. b318's
 * `CNTL=0x0800000c` is where that is written down: 0x0c is the size, and the
 * top of the allocation is simply not reachable. Appending past 4096 wraps
 * inside the CP while the CPU still thinks it is writing forward, which is the
 * same class of bug as the WPTR rewind. Hence a separate constant, and the
 * bound check uses this one.
 */
#define A306_RB_CP_DWORDS           (1U << A306_RB_BUFSZ)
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

/* RBBM_STATUS bits, from a3xx.xml's a3xx_rbbm_status enum: bit 0 is "always
 * on" (idle), 1..15 are block-busy, 16..21 are the AHB side of the same. */
#define RBBM_STATUS_ALWAYS_ON       (1U << 0)
#define RBBM_STATUS_BLOCK_MASK      0x0000fffeU
#define RBBM_STATUS_AHB_MASK        0x003f0000U
#define RBBM_STATUS_AHB_TXFR_ERROR  (1U << 20)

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
	gOP2TZ.cbRan = true;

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
}

OSDefineMetaClassAndStructors(OP2GPU8916, IOService);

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
	IOLog("OP2 GPU8916: RBBM_STATUS=0x%08x idle=%u blockbusy=0x%04x ahb=0x%02x ahb_error=0x%08x\n",
	    st, (st & RBBM_STATUS_ALWAYS_ON) ? 1 : 0,
	    (st & RBBM_STATUS_BLOCK_MASK) >> 1, (st & RBBM_STATUS_AHB_MASK) >> 16, ahb);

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
		if (st & RBBM_STATUS_ALWAYS_ON) {
			gOP2GPUResult.resetIdleUs = i * 10;
			IOLog("OP2 GPU8916: soft reset settled after %u us "
			    "(RBBM_STATUS=0x%08x)\n", i * 10, st);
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
	IOLog("OP2 GPU8916: post-program RBBM_STATUS=0x%08x idle=%u ahb_error=0x%08x\n",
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
bool
OP2GPU8916::ringStart(void)
{
	gOP2C2.ran = true;

	/*
	 * Precondition, checked rather than assumed: with a context bank
	 * translating, the addresses below would be read as iovas and the CP
	 * would fault on its very first fetch -- which looks exactly like a
	 * bad packet. Refusing here keeps the two failures distinguishable.
	 */
	if (!gOP2TZ.cbRan ||
	    (gOP2TZ.cbSctlr[0] & OP2_CB_SCTLR_M) ||
	    (gOP2TZ.cbSctlr[1] & OP2_CB_SCTLR_M)) {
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
 *   threadmode  MULTI = 0      instrbuffermode  BUFFER = 0, CACHE = 1
 *   regid 63    the "no register" sentinel ir3 uses (regid(63, 0))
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
	0x3e800000U, 0x3f000000U, 0x3f800000U, 0x3f800000U,
	/*
	 * b421: c1.x was 0, and a zero read is indistinguishable from an
	 * empty constant file -- the same reason b387 replaced (1,0,0,1)
	 * with four distinct channels. b425 takes it to 1.0 for the reason
	 * above; the b421 readback (0x80bfffff) already proved entry 1 is
	 * addressable, so this is a value change, not a probe.
	 */
	0x3f800000U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
};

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
static void *gOP2VbVirt;
static uint32_t gOP2C3VbPhys;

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

static uint32_t
op2_c3_vb_bar(uint32_t *vb)
{
	uint32_t n = 0U, s;

	for (s = 0U; s < A306_D4_BAR_SLOTS; s++) {
		const uint32_t x0 = A306_D4_BAR_X +
		    s * (A306_D4_BAR_W + A306_D4_BAR_GAP);
		const uint32_t x1 = x0 + A306_D4_BAR_W;
		const uint32_t y0 = A306_D4_BAR_Y;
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
	memcpy(fShaderVirt,
	    A306_D4_VS_FETCH ? kIr3FetchVertex : kIr3CopyConst,
	    A306_INSTRLEN * 8U);
	memcpy((void *)((uintptr_t)fShaderVirt +
	    (128U - A306_INSTRLEN) * 8U), kIr3MovOne, A306_INSTRLEN * 8U);
	op2_flush_dcache((vm_offset_t)fShaderVirt, PAGE_SIZE);
	gOP2ShaderPhys = (uint32_t)fShaderPhys;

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
	op2_flush_dcache((vm_offset_t)gOP2ConstVirt, PAGE_SIZE);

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

		gOP2VbVirt = IOMallocContiguous(PAGE_SIZE, PAGE_SIZE, &vbPhys);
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
		gOP2C3Verts = A306_D4_LAYOUT_BAR ?
		    op2_c3_vb_bar((uint32_t *)gOP2VbVirt) :
		    op2_c3_vb_diamond((uint32_t *)gOP2VbVirt);
		op2_flush_dcache((vm_offset_t)gOP2VbVirt, PAGE_SIZE);
	}
	IOLog("OP2 GPU8916 C3S: b433 vb page 0x%08x, %u vertices, %u of %u "
	    "slots solid, bar %ux%u at (%u,%u)\n",
	    gOP2C3VbPhys, gOP2C3Verts, A306_D4_BAR_DONE,
	    A306_D4_BAR_SLOTS, A306_D4_BAR_W, A306_D4_BAR_H,
	    A306_D4_BAR_X, A306_D4_BAR_Y);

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
	 * b400/b401 -- kIr3FsProbe, not kIr3CopyConst: the FS page carries the
	 * probe program (b401: three immediates then the constant read last).
	 * The VS page above still carries kIr3CopyConst, so the two stages no
	 * longer run the same five instructions -- which is the variable under
	 * test. The length is unchanged at A306_INSTRLEN, so no length or
	 * offset register moves.
	 */
	memcpy(fShaderFsVirt, kIr3FsProbe, A306_INSTRLEN * 8U);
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
		const uint32_t v[3] = {
			(0U << 0) | (1U << 1) | (0U << 2) | (1U << 4) |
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
		 */
		const uint32_t v = (uint32_t)fShaderFsPhys;
		w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG + 1U, &v, 1);
	}
	{
		const uint32_t v = (63U << 8);                    /* no depth */
		w = op2_c3_type0(ring, w, A3XX_SP_FS_OUTPUT_REG, &v, 1);
	}
	{
		const uint32_t v = A306_INSTRLEN;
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
	    CP_STATE_TYPE_SHADER, 0, A306_INSTRLEN, kIr3FsProbe, 10);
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

	op2_wr(fGPU, AXXX_CP_RB_WPTR, w);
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
	(void)op2_gpu_rewind(fGPU);

	/*
	 * The template b313 proved: 16 sacrificial dwords (the line a rewind
	 * loses) and then a type-0 primer, because the first packet the CP
	 * executes after a rewind must be a type-0 register write.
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
	op2_wr(fGPU, AXXX_CP_RB_WPTR, w);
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
#define A306_MRT0_CONTROL       ((12U << 8) | (0x0fU << 24))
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
	op2_wr(fGPU, AXXX_CP_RB_WPTR, w);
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
	if (wptr + need > A306_RB_CP_DWORDS) {
		IOLog("OP2 GPU8916 C3Y: ring full: WPTR=%u + %u > %u\n",
		    wptr, need, A306_RB_CP_DWORDS);
		*rptr = rp;
		return ~0U;
	}
	*rptr = rp;
	return wptr;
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
		(0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
		    (0U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* VS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) |
		    (A306_VS_TOTAL_IN << 24),                 /* VS_CTRL1 */
		(0U << 0) | (0xFCU << 8),                         /* VS_PARAM */
	};
	const uint32_t vso[2] = { 0U, shaderPhys };   /* OBJ_OFFSET, OBJ_START */
	const uint32_t fsc[3] = {
		(0U << 0) | (1U << 1) | (1U << 4) | (1U << 10) |
		    (1U << 18) | (1U << 20) | (1U << 21) |
		    ((A306_INSTRLEN & 0xffU) << 24),          /* FS_CTRL0 */
		(A306_CONSTLEN & 0x3ffU) |
		    (A306_CONSTFOOTPRINT << 10) | (63U << 24),   /* FS_CTRL1 */
		(128U << 16) | ((128U - A306_INSTRLEN) << 25),    /* OBJ_OFFSET */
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
	w = op2_c3_type0(ring, w, A3XX_SP_FS_OBJ_OFFSET_REG + 1U, &shaderPhys, 1);
	w = op2_c3_type0(ring, w, A3XX_SP_FS_LENGTH_REG, &len, 1);
	w = op2_c3_type0(ring, w, A3XX_HLSQ_VS_CONTROL_REG, hlsq, 2);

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
op2_c3_sysmem_stream(uint32_t *ring, uint32_t statusPhys, uint32_t step,
    uint32_t numIdx, uint32_t tgtPhys, uint32_t fenceDw0, uint32_t fenceVal0)
{
	uint32_t w = 0;
	const uint32_t f1Dw = fenceDw0 + 1U, f1Val = fenceVal0 + 1U;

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
		const uint32_t br = (gOP2C3Geom->w - 1U) |
		    ((gOP2C3Geom->h - 1U) << 16);
		const uint32_t v[2] = { 0U, br };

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
			A306_MRT0_CONTROL,            /* 0x20c4 MRT0.CONTROL  */
			bufInfo,                      /* 0x20c5 MRT0.BUF_INFO */
			mrtBase,                      /* 0x20c6 MRT0.BUF_BASE */
			0U,                           /* 0x20c7 MRT0.BLEND    */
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
		const uint32_t vpc[2] = { A306_D4_VPC_ATTR, 0U };

		w = op2_c3_type0(ring, w, A3XX_VPC_ATTR_DW, vpc, 2);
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
		const uint32_t fet[2] = {
			A306_D4_VS_FETCH ?
			    A306_D4_VFD_FETCH_ATTR : A306_D4_VFD_FETCH,
			(A306_D4_VS_FETCH && gOP2C3VbPhys != 0U) ?
			    gOP2C3VbPhys : statusPhys,
		};
		const uint32_t dec = A306_D4_VS_FETCH ?
		    A306_D4_VFD_DECODE_ATTR : A306_D4_VFD_DECODE;
		const uint32_t thr = A306_D4_VFD_THRESH;

		IOLog("OP2 GPU8916 C3Y: step %u VFD_INDEX_MAX=0x%08x "
		    "PC_PRIM_VTX_CNTL=0x%08x\n", step, idxMax,
		    (unsigned)A306_D4_PRIMVTX_FD3);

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
		 */
		{
			const uint32_t pv = A306_D4_PRIMVTX_FD3;

			w = op2_c3_type0(ring, w, 0x21ecU, &pv, 1);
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

	if (A306_D4_BIND_IN_DRAW) {
		w = op2_c3_shader_bind(ring, w, gOP2ShaderPhys);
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
		w = op2_c3_load_state_indirect(ring, w, CP_STATE_BLOCK_FS,
		    CP_STATE_TYPE_CONSTANTS, A306_FS_CONST_DSTOFF, 8,
		    gOP2ConstPhys);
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

	op2_wr(gpu, AXXX_CP_ME_CNTL, CP_ME_CNTL_HALT);
	IODelay(100);
	op2_barrier();
	op2_wr(gpu, AXXX_CP_RB_WPTR, w);
	IODelay(100);
	op2_barrier();
	op2_wr(gpu, AXXX_CP_ME_CNTL, 0);
	IODelay(100);
	op2_barrier();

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
			IODelay(1000);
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
	op2_wr(gpu, AXXX_CP_RB_WPTR, w);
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
		op2_wr(fGPU, AXXX_CP_RB_WPTR, start + w);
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
		op2_c3_panelstat beforeSt, afterSt, laterSt;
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
		IOLog("OP2 GPU8916 C3Y: b433 ALL TWELVE -- %u verts, %u of "
		    "%u slots solid. Predicted 15840 dwords, box r360-643 "
		    "c27-452, probes 400/400.\n",
		    (unsigned)gOP2C3Verts,
		    A306_D4_BAR_DONE, A306_D4_BAR_SLOTS);
		IOLog("OP2 GPU8916 C3Y: b433 vb 0x%08x fetch 0x%08x decode "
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
			IOLog("OP2 GPU8916 C3Y: b433 NO VERDICT -- the vertex "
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
		IOLog("OP2 GPU8916 C3Y: b433 geom64 fdim=0x%08x info=0x%08x "
		    "binw=0x%08x sc=0x%08x\n",
		    (kGeom64.w | (kGeom64.h << 14)),
		    (8U | (((kGeom64.pitch >> 5) & 0x7fffU) << 17)),
		    ((kGeom64.w >> 5) & 0xffU) << 4,
		    (kGeom64.w - 1U) | ((kGeom64.h - 1U) << 16));
		IOLog("OP2 GPU8916 C3Y: b433 geompan fdim=0x%08x info=0x%08x "
		    "binw=0x%08x sc=0x%08x\n",
		    (kGeomPanel.w | (kGeomPanel.h << 14)),
		    (8U | (((kGeomPanel.pitch >> 5) & 0x7fffU) << 17)),
		    ((kGeomPanel.w >> 5) & 0xffU) << 4,
		    (kGeomPanel.w - 1U) | ((kGeomPanel.h - 1U) << 16));

		panel = (volatile uint32_t *)
		    ml_io_map(A306_PANEL_PHYS, A306_PANEL_BYTES);
		if (panel == NULL) {
			IOLog("OP2 GPU8916 C3Y: b433 the panel will not map "
			    "- not drawing\n");
			return false;
		}

		for (i = 0U; i < 8U; i++) {
			before[i] = panel[sampleDw[i]];
		}
		op2_c3_panel_scan(panel, A306_PANEL_DW, A306_PANEL_FILL,
		    A306_PANEL_W, &beforeSt);
		IOLog("OP2 GPU8916 C3Y: b433 before: %u dwords 0x%08x, box "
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
			IOLog("OP2 GPU8916 C3Y: b433 no room in the ring - "
			    "not drawing\n");
			gOP2C3Geom = &kGeom64;
			return false;
		}

		IOLog("OP2 GPU8916 C3Y: b433 panel draw: idle=%u at=%u "
		    "tgt=0x%08x %ux%u pitch=%u\n", idle, start,
		    A306_PANEL_PHYS, (unsigned)A306_PANEL_W,
		    (unsigned)A306_PANEL_H, (unsigned)A306_PANEL_PITCH);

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
			IOLog("OP2 GPU8916 C3Y: b433 extended wait %u ms -> "
			    "fences %u/4\n", extra, landed);
		}

		IOLog("OP2 GPU8916 C3Y: b433 fences %u/4 rptr %u->%u w=%u "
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
				const uint32_t v = st32[A306_D4_SAMPLE_DW + i];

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
			IOLog("OP2 GPU8916 C3Y: b433 samples written %u/%u "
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
		IOLog("OP2 GPU8916 C3Y: b433 after: %u dwords 0x%08x, box "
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
		IOLog("OP2 GPU8916 C3Y: b433 later: %u dwords 0x%08x, box "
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

			IOLog("OP2 GPU8916 C3Y: b433 probes: slot0 %u of 400, "
			    "slot11 %u of 400\n", first, last);

			if (landed != A306_D3_FENCES) {
				IOLog("OP2 GPU8916 C3Y: b433 NO VERDICT -- "
				    "%u of 4 fences landed, so the stream "
				    "stopped and the bar is not a result.\n",
				    landed);
			} else if (drew < 1000U) {
				IOLog("OP2 GPU8916 C3Y: b433 NOTHING DREW -- "
				    "%u dwords before, %u after, 4/4 "
				    "fences.\n", beforeSt.count,
				    afterSt.count);
			} else if (first >= 380U && last >= 380U &&
			    drew >= 15000U && drew <= 16600U) {
				IOLog("OP2 GPU8916 C3Y: b433 ALL TWELVE "
				    "SOLID -- %u dwords, probes %u/%u. "
				    "Every slot is a block, so the bar now "
				    "reports twelve of twelve stages "
				    "measured.\n", drew, first, last);
			} else if (first >= 380U && last < 16U) {
				IOLog("OP2 GPU8916 C3Y: b433 ELEVEN AND A "
				    "RING -- %u dwords, probes %u/%u. "
				    "Slot 11 is still hollow: "
				    "A306_D4_BAR_DONE did not reach the "
				    "layout loop.\n", drew, first, last);
			} else {
				IOLog("OP2 GPU8916 C3Y: b433 ELSEWHERE -- "
				    "box r%u-%u c%u-%u, %u dwords, probes "
				    "%u/%u.\n",
				    afterSt.minRow, afterSt.maxRow,
				    afterSt.minCol, afterSt.maxCol,
				    drew, first, last);
			}
			if (laterSt.count + 1000U < afterSt.count) {
				IOLog("OP2 GPU8916 C3Y: b433 AND IT WAS "
				    "PAINTED OVER -- %u dwords at 400 ms "
				    "against %u at 0.\n", laterSt.count,
				    afterSt.count);
			}
		}

		/*
		 * Exactly one draw submission this boot. The ladder and the
		 * wide draw below would be a second, and a second submission
		 * is the one thing this project has measured going wrong more
		 * often than anything else (b328, b339, b367).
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
				const uint32_t v = st32[A306_D4_SAMPLE_DW + i];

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
				const uint32_t v = st32[A306_D4_SAMPLE_DW + i];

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

	op2_wr(fGPU, AXXX_CP_RB_WPTR, r);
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
		    "hwv=0x%08x rel=0x%08x cfg=0x%08x status=0x%08x idle=%u "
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

	/*
	 * op2_gpu is a bitmask: 1 = run the probe, +2 = RBBM tuning/CP_PROTECT,
	 * +4 = VBIF. Parsed here so both programBlock() and hwInit() read one
	 * value, and so a test costs an argument change rather than a rebuild.
	 */
	fFlags = 0;
	PE_parse_boot_argn("op2_gpu", &fFlags, sizeof(fFlags));
	IOLog("OP2 GPU8916: op2_gpu=0x%x (probe=%u tune=%u vbif=%u tz=%u "
	    "sec=%u cb=%u ring=%u state=%u draw=%u point=%u)\n",
	    fFlags, (fFlags & OP2_GPU_FLAG_ON) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_TUNE) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_VBIF) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_TZ) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_SEC) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_CB) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_RING) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_STATE) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_DRAW) ? 1 : 0,
	    (fFlags & OP2_GPU_FLAG_POINT) ? 1 : 0);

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
		 * TZ last: stage B's results are already in the ring, so if the
		 * secure world does something unexpected the earlier evidence
		 * survives.
		 */
		if (fFlags & OP2_GPU_FLAG_TZ) {
			op2_gpu8916_probe_tz();
			if (fFlags & OP2_GPU_FLAG_SEC) {
				op2_gpu8916_sec_setup();
			}
			if (fFlags & OP2_GPU_FLAG_CB) {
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
			 * C2 needs the bypass measurement above, so it is
			 * gated on the same TZ bit and refuses on its own if
			 * a context bank turns out to be translating.
			 */
			if (fFlags & OP2_GPU_FLAG_RING) {
				ringStart();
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

void
OP2GPU8916::stop(IOService *provider)
{
	/* Clocks and the domain stay as we found them: userland may be using it. */
	IOService::stop(provider);
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
