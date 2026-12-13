/*
 * OP2GPU8916.h - Adreno 306 (a3xx) bring-up for MSM8916 / vivo Y21L.
 *
 * Stage A (done on silicon): power the GPU's domain, turn its clocks on, read
 * the identification registers.
 *
 * Stage B (done on silicon): verify the ME is halted, program VBIF/RBBM/CP from
 * mainline a3xx_hw_init()'s a306 branches, load both CP microcodes, and verify
 * the load by reading the micro-engine's RAM back. The ME is deliberately left
 * halted -- see the file-header note in the .cpp; unhalting it without an
 * IOMMU and a ringbuffer makes it fetch opcodes from address 0.
 *
 * NOTE ON "THIS BUILD". Earlier revisions of this header described Stage B as
 * "this build". That is no longer true and had become misleading: the driver
 * now submits draws through a ring with completion fences, and writes IR3
 * fragment programs into a page a bind names. What is NOT established is
 * per-fragment coordinate delivery -- see the host repository's docs/08 for the
 * current stage table. Do not read a stage being described here as that stage
 * being the furthest one reached.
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

	/*
	 * Read-only view of the state the KMD ABI needs (OP2KMD.h, selector
	 * 0x100). The user client has no business reaching into this object's
	 * privates, and this object has no business knowing about user clients,
	 * so the seam is one POD struct and one static getter.
	 *
	 * Returns false if no instance has started, which is itself the answer
	 * the plugin needs: a GPU that never came up must not be described as
	 * one that did.
	 */
	struct Info {
		uint64_t ringPhys;
		uint32_t ringBytes;
		uint32_t hwVersion;
		bool     ringUp;
	};
	static bool getInfo(Info *out);

	/*
	 * F4 (docs/11 §8): one fill into a surface, submitted through the CP ring.
	 *
	 * This is the smallest thing that exercises the whole path -- userspace
	 * names a surface by id, the kernel resolves it to a physical address,
	 * the CP writes through that address, a fence retires, and the CPU reads
	 * the result back out of the same surface. No shader, no geometry: what
	 * it proves is the plumbing F4's draw will stand on.
	 *
	 * `wrong` is the verdict, not a decoration: it is the number of dwords
	 * that did NOT read back as `pattern`, counted after the fence landed.
	 */
	struct FillResult {
		uint32_t landed;   /* fences that retired, 0..4 */
		uint32_t words;    /* dwords written (clamped)  */
		uint32_t wrong;    /* dwords that read back differently */
		uint32_t first;    /* the first dword read back  */
		uint32_t us;       /* submission time, submit to fence */
		uint64_t phys;     /* the surface's physical address */
	};
	static bool fillSurface(uint32_t id, uint32_t offset, uint32_t words,
	    uint32_t pattern, FillResult *out);

	/*
	 * F4b-1 (docs/11 §8): the same surface, drawn into by the 3D pipe.
	 *
	 * F4a proved the plumbing with a CP_MEM_WRITE, which is a fill: it says
	 * nothing about whether the RB can be pointed at a surface, because a
	 * fill has no geometry, no pitch and no target size. This asks the one
	 * question a fill cannot: the draw stream's target address and pitch are
	 * the surface's, so a rectangle appears inside the surface at a stride
	 * the CPU can check against `bytesPerRow`.
	 *
	 * The verdict is the FOOTPRINT, not a colour. `changed` counts dwords
	 * inside the box that differ from before the draw; `outside` is 1 if a
	 * checksum over every dword OUTSIDE the box moved. A fill would change
	 * the first N dwords contiguously; a draw at the surface's pitch changes
	 * a box. If `outside` is 1 the stream wrote somewhere it should not have
	 * and nothing else in this struct means anything.
	 */
	struct DrawResult {
		uint32_t landed;    /* fences that retired, 0..4 */
		uint32_t box;       /* the edge of the square asked for, px */
		uint32_t changed;   /* dwords inside the box that changed */
		uint32_t total;     /* dwords inside the box, i.e. box*box */
		uint32_t outside;   /* 1 if anything outside the box changed */
		uint32_t first;     /* the box's first dword after the draw */
		uint32_t minRow, maxRow, minCol, maxCol;  /* changed dwords */
		uint32_t us;        /* submission time, submit to fence */
		uint64_t phys;      /* the surface's physical address */

		/*
		 * b505 -- WHERE IN THE TAIL THE CP STOPPED.
		 *
		 * The three packets between F2 and F3 wait on the pipe, on the
		 * Z pass counter and on the cache, and b500-b503 could not say
		 * which of them held the draw because all three sat between the
		 * same two fences. `probe` fences after the first and the second
		 * turn that into three bits:
		 *
		 *   wait 0            the pipe never went idle
		 *   wait 1, zpass 0   the Z pass counter never arrived
		 *   wait 1, zpass 1   the blocker is CACHE_FLUSH
		 *   flush 1           the draw retired
		 */
		uint32_t tailWait;
		uint32_t tailZpass;
		uint32_t tailFlush;

		/*
		 * b501 -- the CONTROL, run before the surface is touched.
		 *
		 * The same stream, the same geometry, the same vertex buffer,
		 * drawn into a page this driver allocated and which the 3D pipe
		 * has already written into since b382. It answers the question
		 * b500 and b501 could not: when the surface draw hangs, is the
		 * surface the reason or is the draw?
		 *
		 *   control 4/4 and changed > 0   the draw is sound; the surface's
		 *                                 memory or address is what hangs
		 *                                 the pipe
		 *   control 3/4 and changed 0     the draw itself hangs, whatever
		 *                                 it is pointed at, and the surface
		 *                                 has not been tested at all
		 *
		 * The surface draw only runs when the control retired, because a
		 * wedged pipe cannot answer a second question.
		 */
		uint32_t ctlLanded;
		uint32_t ctlChanged;
		uint32_t ctlTotal;
		uint32_t ctlFirst;
	};
	static bool drawSurface(uint32_t id, uint32_t box, DrawResult *out);

	/*
	 * b506 -- the same draw, from the kernel, BEFORE the Metal plugin has
	 * loaded anything.
	 *
	 * Every draw that hangs (b500-b505, 41 of 41 in b505) runs from inside
	 * the plugin, after `MTLIOAccelDevice` has been registered and after
	 * the loader has touched the GPU. Every draw that was ever measured
	 * producing fragments (b380's ladder, 1,097,728 samples for 1,024
	 * points) ran from stateProbe() at boot, with no plugin in the
	 * process. The stream is the same builder in both cases, so the state
	 * group is not the difference -- the CONTEXT is.
	 *
	 * This runs the identical draw into the identical control page at boot
	 * and prints the tail ladder, so one boot compares the two contexts
	 * directly:
	 *
	 *   boot flush=1, plugin flush=0   the plugin's registration changed
	 *                                  the GPU's state, and that is the
	 *                                  thing to re-establish
	 *   both flush=0                   the plugin is innocent and the
	 *                                  difference is elsewhere
	 *
	 * It is a probe and it costs a boot: if the draw wedges the pipe here,
	 * everything after it in this boot is dead. The ladder line prints
	 * first, so the answer survives the cost.
	 */
	static bool drawBootProbe(void);

	/*
	 * The body of drawSurface(): one draw into one address, measured. A
	 * static member rather than a file function because it reads the
	 * instance's ring and status page, exactly as fillSurface does.
	 */
	static bool drawInto(uint32_t tgtPhys, uint32_t *meas,
	    uint32_t measDwords, uint32_t box, const char *what,
	    DrawResult *m);

	/*
	 * The pages a draw needs, allocated on demand and idempotent. See the
	 * definition: stateProbe() is no longer the only caller, and on a
	 * `metal=2` boot it is not a caller at all.
	 */
	bool drawPrepare(void);

	/* b663: collapse and restore the oxili power domain, then re-establish the
	 * ring -- the "re-init" b555 named as the only route left past the
	 * per-boot FS program latch. Public because the one-shot probe that calls
	 * it is a free function. */
	bool reinitProbe(void);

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
	 * The ring's precondition is "both GPU context banks are in bypass",
	 * which is a MEASUREMENT, not a flag. b496 showed what happens when it
	 * is treated as a flag: `op2_gpu=0x41` asks for the ring without
	 * asking for the TZ probe, and the ring never starts at all. This
	 * runs the measurement if nobody has, so RING stands on its own.
	 */
	bool ensureBypass(void);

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
	/* b501: the control draw's target, allocated by drawPrepare(). */
	void *fDrawTgtVirt;
	uint64_t fDrawTgtPhys;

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
