/*
 * OP2GPU8916.h - Adreno 306 (a3xx) bring-up for MSM8916 / vivo Y21L.
 *
 * Stage A (done on silicon): power the GPU's domain, turn its clocks on, read
 * the identification registers.
 *
 * Stage B (this build): verify the ME is halted, program VBIF/RBBM/CP from
 * mainline a3xx_hw_init()'s a306 branches, load both CP microcodes, and verify
 * the load by reading the micro-engine's RAM back. The ME is deliberately left
 * halted -- see the file-header note in the .cpp; unhalting it without an
 * IOMMU and a ringbuffer makes it fetch opcodes from address 0.
 *
 * The soft reset that a3xx_recover() performs is NOT done here: silicon showed
 * it kills the boot at that exact instruction, and it was never needed -- the
 * ME already reads halted. It survives behind op2_gpu_reset=1 for a later
 * experiment.
 *
 * Every number here is either read from this device's own device tree or from
 * the two sources that describe this silicon exactly:
 *
 *   vivo.dtb          qcom,kgsl-3d0@01c00000   (base, IRQ, chipid, clocks)
 *                     qcom,gdsc@185901c       (the GPU's power domain)
 *                     qcom,iommu@1f00000      (gfx_iommu, secure id 18)
 *   gcc-msm8916.c     GCC oxili branch/GDSC offsets, gfx3d_clk_src parents
 *   a3xx.xml          the GPU's own register file (Mesa/freedreno, dwords)
 *
 * Deliberately NOT the a4xx driver next door: OP2GPU.cpp drives an A430 on
 * MSM8994, where the core clock is an RPM vote and the GPU block lives in
 * MMSSCC. On MSM8916 the clock tree is GCC and there is no RPM vote at all,
 * so not one of its addresses transfers.
 */
#ifndef _OP2_GPU8916_H_
#define _OP2_GPU8916_H_

#include <IOKit/IOService.h>

class OP2GPU8916 : public IOService {
	OSDeclareDefaultStructors(OP2GPU8916);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;

private:
	volatile uint32_t *fGCC;      /* 0x01859000: the oxili page of GCC */
	volatile uint32_t *fBimc;     /* 0x01831000: GCC BIMC/AXI page     */
	volatile uint32_t *fGccTop;   /* 0x01800000: GCC top, voted clocks */
	volatile uint32_t *fGPU;      /* 0x01c00000: kgsl_3d0_reg_memory  */

	/*
	 * Bits of the op2_gpu boot argument. Bit 0 is "run the probe"; bits 1
	 * and 2 turn on the two blocks that silicon showed can kill the boot.
	 * Using one existing argument instead of new ones is deliberate: the
	 * cmdline is at 248 of 255 bytes, and mkimages refuses to build over
	 * 255 -- so a new argument is not free.
	 */
	uint32_t fFlags;

	bool powerOnGDSC(void);
	bool enableBranch(volatile uint32_t *base, uint32_t byteOff,
	    const char *name);
	bool enableVoted(uint32_t enableOff, uint32_t mask, uint32_t haltOff,
	    const char *name);
	void reportClock(void);
	void reportIdentity(void);

	/* stage B */
	bool softReset(void);
	void programBlock(void);
	void loadUcode(void);
	void verifyBlock(void);
	bool hwInit(void);

	/*
	 * stage C2. The ring lives at a PHYSICAL address because b284 measured
	 * both GPU SMMU context banks in bypass (SCTLR.M = 0), so there is no
	 * translation to satisfy and no iova to allocate.
	 */
	void *fRingVirt;
	uint64_t fRingPhys;
	void *fStatusVirt;
	uint64_t fStatusPhys;
	bool ringStart(void);

	/*
	 * stage C3. The indirect buffer gets its own page so a corrupt IB
	 * cannot be confused with the ring, and its status page is separate
	 * from C2's so the C2 numbers stay readable in the log after C3 runs.
	 */
	void *fIbVirt;
	uint64_t fIbPhys;
	void *fC3Virt;
	uint64_t fC3Phys;
	/*
	 * b343: the vertex/fragment program in real memory. fd3 executes
	 * shaders out of state memory (SP_*_OBJ_START_REG, INSTRBUFFERMODE
	 * BUFFER), not out of the CP_LOAD_STATE upload, so the SP needs a
	 * physical address it can fetch instructions from.
	 */
	void *fShaderVirt;
	uint64_t fShaderPhys;
	/*
	 * b396: a page of its own for the fragment program, at offset 0.
	 *
	 * Both stages have shared one page, with the FS program at
	 * (128 - instrlen) * 8 = 984 and SHADEROBJOFFSET 123, so the FS has
	 * never been handed an OBJ_START that IS its program with no
	 * arithmetic in between. This page is that address.
	 */
	void *fShaderFsVirt;
	uint64_t fShaderFsPhys;
	bool drawProbe(void);
	bool pipeProbe(void);
	bool stateProbe(void);
	bool drawState(void);
	bool drawPoint(void);

	/*
	 * C3/2d's render target. Deliberately larger than the target itself:
	 * RB_MRT[0].BUF_BASE's shift is unsettled, so the pixel may land at the
	 * address we wrote or at half of it. Filling and scanning 64 KiB keeps
	 * both answers inside memory we own.
	 */
	void *fTgtVirt;
	uint64_t fTgtPhys;

	/*
	 * C3/2e's ladder: seven 64 KiB targets in one allocation, so a single
	 * boot can run seven draws that differ by one register group each and
	 * name the group that mattered. Its own allocation rather than
	 * fTgtVirt's, because 2d may have taken that one at 64 KiB already.
	 */
	void *fLadVirt;
	uint64_t fLadPhys;
	bool drawSysmem(void);
};

#endif /* _OP2_GPU8916_H_ */
