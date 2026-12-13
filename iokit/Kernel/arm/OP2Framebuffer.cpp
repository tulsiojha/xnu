/*
 * Built-in IOMobileFramebuffer for OnePlus 2 (MSM8994):
 * The continuous-splash framebuffer (1080x1920 BGRA at 0x03401000 in RAM,
 * scanned out by MDP5 hardware) as the main display, driven by CoreAnimation's
 * CPU renderer.
 *
 * IOMobileFramebuffer.framework counts /arm-io children with
 * device_type "display-subsystem", waits for services matching
 * IOServiceMatching("IOMobileFramebuffer"), opens each with type 0 and
 * reads canvas-width/canvas-height from the service's provider.
 * AppleCLCD matches the /arm-io/disp0 nub.
 *
 * User client selectors used by CoreAnimation:
 *   3  GetLayerDefaultSurface [layer, ?] -> [IOSurface port name]
 *   4  SwapBegin -> [swap id]
 *   5  SwapEnd, struct 0x46c: +0x50 swap id, +0x54 IOSurface id per layer
 *      (4 layers), +0x64 rect a / +0xc4 rect b per layer (int x,y,w,h),
 *      +0x104 enabled layer mask
 *   6  SwapWait, 7 GetID, 8 GetDisplaySize -> [w, h],
 *   12 RequestPowerChange [state]: 0 = display off, else on
 *   18 IsMainDisplay, 28 GetDotPitch,
 *   72 Enable/DisableNotifications [func, refcon, type, 0]
 *
 * SwapEnd records the swap; vsync timer presents frames into panel memory
 * at a throttled rate (boot-arg op2fb_hz, default 15 Hz) to prevent single-core
 * CPU starvation.
 */
#include "OP2Surface.h"
#include "OP2GPU.h"
#include "OP2AGX.h"
#include "op2_rpm.h"

#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/system.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <sys/proc.h>
#include "apple_logo.h"

#if defined(ARM64_BOARD_CONFIG_MSM8916)
/*
 * MSM8916 has none of the MSM8994 subsystems this driver was written against.
 * Rather than delete the OP2 call sites -- they are the reference for how the
 * display stack is meant to work, and we want them reviewable against the
 * OnePlus port -- satisfy the linker with stubs and compile the *executing*
 * 8994 hardware blocks out of AppleCLCD::start().
 *
 * None of these are reachable on this board:
 *   - the clock/RPM block in start() is 8994-only, so the boost thread that
 *     would call op2_rpm_set_corner is never started;
 *   - there is no Adreno driver here, so nothing owns a GPU memory pool and
 *     surfaces fall back to IOBufferMemoryDescriptor;
 *   - op2_snapshot.c (which owns op2_temp_throttled and op2_threaddump_start)
 *     is MSM8994-only; the 8916 hang detector is op2_deadline.
 */
extern "C" bool
op2_gpu_pool_take(uint64_t bytes, IOMemoryDescriptor **desc, void **kaddr,
    uint64_t *off, uint64_t *len)
{
	(void)bytes;
	(void)desc;
	(void)kaddr;
	(void)off;
	(void)len;
	return false;
}

extern "C" void
op2_gpu_pool_give(uint64_t off, uint64_t len)
{
	(void)off;
	(void)len;
}

/*
 * op2_rpm_set_corner is NOT stubbed here any more. The RPM SMD client in
 * bsd/dev/op2_rpm.c is now built for MSM8916 as well (its SMEM and APCS IPC
 * addresses are per-platform), so the real symbol exists and a stub would be
 * a duplicate definition. The 8994 boost thread that calls it from start()
 * is still compiled out here, so nothing on this board votes a corner.
 */

extern "C" int op2_temp_throttled = 0;

extern "C" void
op2_threaddump_start(void)
{
}
#endif /* ARM64_BOARD_CONFIG_MSM8916 */

/*
 * G5b: with CoreAnimation on the GPU (metal=2 or more), a surface's pages are written by the GPU, which does not see
 * the CPU's caches, and read by the CPU here through a cached mapping. Clean+invalidate the range first, so the CPU
 * reads what the GPU wrote (round g5b-11: after the first frame the panel kept showing stale cached pixels, and the
 * phone looked frozen while backboardd drew new frames), and no dirty line from the CPU lands on top of it later.
 */
static inline void
op2_civac(vm_offset_t va, vm_size_t size)
{
	vm_offset_t addr = va & ~63ULL;
	vm_offset_t end = (va + size + 63ULL) & ~63ULL;
	__asm__ volatile("dsb sy" ::: "memory");
	while (addr + 256 <= end) {
		__asm__ volatile(
			"dc civac, %0\n"
			"dc civac, %1\n"
			"dc civac, %2\n"
			"dc civac, %3\n"
			: : "r"(addr), "r"(addr + 64), "r"(addr + 128), "r"(addr + 192) : "memory");
		addr += 256;
	}
	while (addr < end) {
		__asm__ volatile("dc civac, %0" : : "r"(addr) : "memory");
		addr += 64;
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

static bool
op2_gpu_renders(void)
{
	static int cached = -1;
	if (cached < 0) {
		uint32_t metal_level = 0;
		cached = PE_parse_boot_argn("metal", &metal_level, sizeof(metal_level)) && metal_level >= 2;
	}
	return cached != 0;
}

#ifndef IOMallocData
#define IOMallocData(sz) IOMalloc(sz)
#endif
#ifndef IOFreeData
#define IOFreeData(p, sz) IOFree((p), (sz))
#endif

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/*
 * b587 -- M3: hand the GPU the surface the display pipe is reading.
 *
 * The scanout surface is created in start() over LK's framebuffer, so this
 * file owns its id and the GPU driver does not know it. That is the whole
 * gap: the driver has been proved correct on a helper surface while the panel
 * reads nz ~212 of 43,056. One call, one boot argument, one surface.
 */
extern "C" int op2_gpu8916_draw_into(uint32_t id, uint32_t box);
/*
 * b589 -- the same entry, with a geometry. `w` and `h` are device pixels of the
 * band the vertex page is built for; the measurement window stays the 64x64
 * box, so `outside` is expected to read 1 on a band boot.
 *
 * b599 -- and a TAG, which is the colour. b598 measured where the band's colour
 * comes from: the fragment program writes `c0.z` into RED, and `c0.z` holds
 * `op2_b582_arm_const(gOP2ArmN)` -- the last arm's number. So `tag 0` is "no
 * override" (the sweep's own tag, i.e. exactly what every boot from b589 to
 * b596 measured) and a nonzero tag makes this ONE draw render that number
 * instead, cleared before the function returns. That is the whole of M4's
 * "two layers that can be told apart": the same geometry, two constants.
 */
extern "C" int op2_gpu8916_draw_band(uint32_t id, uint32_t box, uint32_t w,
    uint32_t h, uint32_t tag, uint32_t alpha, uint32_t clipW, uint32_t var);
/*
 * b652 -- the client's latched quad, drawn from HERE because this is where a
 * real destination exists. b651 measured the gap: the client submits 3952 log
 * lines before this boot's first present, so a draw at submit time had no
 * target. `op2_fb_last_shown_id`'s only writer is this file's present().
 */
extern "C" bool op2_gpu8916_client_quad_draw(uint32_t id);
extern "C" uint32_t op2_gpu8916_client_quad_pending(void);
/* b663: one-shot GDSC collapse/restore + ring re-establish, past the per-boot
 * FS program latch. Returns 1 done, 0 already done, -1 refused/failed. */
extern "C" int op2_gpu8916_reinit_probe(void);
static uint32_t op2_fb_client_quad_n;   /* 0 = not yet drawn, 1 = done */
/* b655: 0 = the "not armed" line has not been printed yet, 1 = printed once. */
static uint32_t op2_fb_client_quad_wait;
static uint32_t op2_fb_gputest_at;      /* vsync tick to draw at; 0 = off */
static uint32_t op2_fb_gputest_n;       /* band draws made so far this boot */
/* b589: rows of the band, and the last band draw's own numbers. */
/*
 * b596 -- M4's first element: THE LAYER'S EXTENT IS OUR GEOMETRY, AT 2x.
 *
 * M3 drew 1242 x 256 and the panel showed 480 x 99, which is 256/2208 x 854 =
 * 99.0 -- the height was checked against the geometry once. A single check
 * cannot distinguish "the height follows the vertex page" from "256 happened to
 * land on 99 rows", and the second would mean the extent is being produced
 * somewhere other than where we think.
 *
 * So this round changes ONE CONSTANT and nothing else: 256 -> 512 rows. The
 * vertex page, the frame-buffer dimension, both scissors, the pitch and the
 * colour are all derived from `bh`, so they move together or not at all. If the
 * extent and the panel both double, the layer's height is the geometry's and
 * axis-aligned scaling in y is a property this driver has rather than one it
 * was seen to exhibit once.
 *
 * The surface is 2208 rows, so 512 is inside it with room to spare, and the
 * sentinel fill covers exactly the same 512 rows -- the probe's rectangle and
 * the fill's rectangle are the same `bh`, which is what makes the extent a
 * measurement rather than a coincidence.
 */
#define OP2_FB_BAND_ROWS 512U
/*
 * b597 -- M4's second element: a SECOND LAYER. Rows of it, 0 to disable.
 *
 * Half the band, so the probe's whole-band rectangle splits 1:1 between the
 * two layers and the split is readable from the buckets that already exist. No
 * new instrument.
 *
 * b599 -- AND IT IS TOLD APART BY ITS TAG, NOT BY ITS PAGE. b597 drew this
 * layer on the other texture page and got the same cyan (`other 0`, 8/8); b598
 * explained why -- the band's program is constants-only, so the page cannot
 * reach the colour. The tag can, because `c0.z` IS the red channel.
 *
 * 255 is not an arbitrary number: `op2_b582_arm_const(255)` computes out to
 * exactly 0x3f800000 (m = ceil(255*512/255) = 512 = 2^9, so the mantissa is
 * zero and the exponent is 127+9-9), i.e. 1.0, i.e. RED 0xff. White is the one
 * colour the probe's `ours` test cannot absorb -- it requires R in 0x60..0x90 --
 * so layer B lands in `other` BY NAME, `other first ffffffff/317952`, rather
 * than by an argument about which colour it might have been.
 */
#define OP2_FB_LAYER_B_ROWS 256U
/*
 * b603 -- 0, not 255. The varying program never reads c0.z, so a tag here
 * would be a lever connected to nothing while its log line claimed it moved
 * the colour. The b599 override is still in the code and still tested by its
 * own boot; it is simply not this boot's variable. See OP2_FB_LAYER_B_VAR.
 */
#define OP2_FB_LAYER_B_TAG  0U
/*
 * b601 -- THE ALPHA OF THE SECOND LAYER, IN THE UNITS THE SHADER READS.
 *
 * 0x3f000000 is 0.5 as a float, and the fragment program moves `c1.x` into
 * r0.w, which the format's mapping sends to the ALPHA byte. So layer B is
 * drawn at half alpha and the RB must mix it with whatever is already in the
 * destination -- which, because b598 re-fills the sentinel between the layers,
 * is 0xffab12cd and not layer A's cyan. That is what makes the prediction
 * arithmetic: R = (0xff + 0xab)/2, G = (0xff + 0x12)/2, B = (0xff + 0xcd)/2,
 * A = (0x80 + 0xff)/2. A value strictly between the fragment's colour and the
 * destination's is one no single-writer path can produce, which is the whole
 * of the test (and the reason b566 chose SRC_ALPHA/ONE_MINUS_SRC_ALPHA).
 *
 * Layer A keeps alpha 0 = no override, so kFsConst's own 1.0 stands and the
 * lower half of the same frame is the control.
 */
/*
 * b603 -- 0, not 0.5. A blend would mix the sampled texel with the sentinel
 * and turn a two-valued test (white / black) into a continuum the buckets
 * cannot classify. The texel's own alpha is opaque, so there is nothing to
 * blend in any case. See OP2_FB_LAYER_B_VAR.
 */
#define OP2_FB_LAYER_B_ALPHA 0U
/*
 * b602 -- M4's fourth element: A CLIP, AND IT IS HALF THE WIDTH.
 *
 * 621 of 1242 columns. The register is GRAS_SC_SCREEN_SCISSOR (0x2074) and it
 * clips x, which is the axis the 32-px defect lived on -- so this boot uses
 * the mechanism that cost five boots, on purpose, and the sentinel counts what
 * it excludes: `untouched` must be (1242 - 621) x 256 = 158,976, a number that
 * has been 0 on every boot since b594.
 *
 * Half is chosen so the split is readable twice over: the probe's `other` and
 * `untouched` buckets partition layer B's rectangle 1:1, and the eight-row map
 * shows 24 cells of `X` followed by 24 of `.` in the same rows.
 */
/*
 * b603 -- 0, and this one is the trap. b602 clipped layer B at 621 of 1242
 * columns; 621 is ALSO the midpoint a correct varying split lands on. Leaving
 * the scissor on would make a correct split and a scissor at that column
 * produce the same `other 158976 / zero 158976`, and the only witness left
 * would be `untouched` -- which would then be reading the scissor rather than
 * the varying. The clip is removed so this boot can see the full width.
 * See OP2_FB_LAYER_B_VAR.
 */
#define OP2_FB_LAYER_B_CLIP  0U
/*
 * b603 -- M6.1: THE LAYER THAT RENDERS A VARYING. THE ONLY NEW VARIABLE.
 *
 * The prediction is a SPLIT AT THE MIDPOINT of the band: the texture page is
 * b561's 16x16, white for x < 8 and black for x >= 8, so a UV that runs 0..1
 * across 1242 px puts white in columns 0..620 and black in 621..1241. Layer B
 * covers 256 rows, so the buckets must read
 *
 *   other 0xffffffff  621 x 256 = 158,976   (white, u < 0.5)
 *   zero              621 x 256 = 158,976   (black, u >= 0.5)
 *   ours            1242 x 256 = 317,952    (layer A, untouched)
 *                  ----------------------
 *                              635,904      = b596's extent
 *
 * WHY THE THREE M4 LEVERS GO TO THEIR NEUTRAL VALUES ON THIS BOOT.
 *
 * None of them is being tested and each would confound the reading:
 *
 *   clip  0   b602 clipped layer B at 621 of 1242 columns. 621 is ALSO the
 *             midpoint this boot predicts, so leaving the scissor on would
 *             make a correct varying split and a scissor at the same column
 *             produce IDENTICAL counts -- `other 158976 / zero 158976`. The
 *             one number that separates them, `untouched`, would then be
 *             the only witness, and it would be reading the scissor. So the
 *             clip is removed: this boot must be able to see the full width.
 *
 *   alpha 0   a blend would mix the sampled colour with the sentinel and
 *             turn a two-valued test into a continuum. The FS writes r0.w
 *             from the texel's alpha, which is opaque, so there is nothing
 *             to blend anyway.
 *
 *   tag   0   kIr3FsVarTex never reads c0.z, so a tag would be a lever
 *             connected to nothing while the log line claimed it moved the
 *             colour -- the b593 defect (a label contradicting the draw).
 *
 * So layer A keeps the byte stream it had in b602 and is the control in the
 * same boot, and layer B differs from it in exactly one thing: `var`.
 */
/*
 * b618 -- LAYER B STOPS DECLARING A VARYING, WHICH IS THE WHOLE POINT.
 *
 * Every build from b605 to b617 declared one VS output varying and the pipe
 * stalled at the draw that carried the declaration (§7.152: at THAT draw, not
 * at the 306th). b617 closed the render-pass register set -- VPC_ATTR, PACK,
 * VARYING_INTERP, PS_REPL, FLAT_SHAD, VPC_DST, VS_OUT -- against the reference
 * and the stall did not move, so the varying is not blocked by a mode.
 *
 * This round asks the cheaper question instead of building the binning
 * infrastructure: the position is interpolated on every draw with NO varying
 * declared, so if l[0..3] holds it (which VPC_DST's `loc + 8` says it does),
 * the fragment stage can have a per-pixel coordinate for free.
 *
 * So `var` goes to 0: no declaration, no wiring, b614's known-good
 * configuration, and nothing to wedge on. The fragment program is the only
 * variable and it reads l[0] instead of l[8].
 */
/*
 * b623 -- BACK TO 1, AND THE b618 REASONING ABOVE IS THE ONE THAT HAS TO BE
 * ANSWERED RATHER THAN REPEATED.
 *
 * b618's argument was: the position is interpolated on every draw with no
 * varying declared, so l[0] may already hold it, and asking is cheaper than
 * building the delivery. b622 ASKED, and the answer was no -- the page read
 * 96% white with a few near-white dwords, which is a constant texel and not a
 * coordinate. So the free coordinate does not exist, and the declaration has
 * to be paid for.
 *
 * What b618 also established, and what makes this boot different from
 * b605-b617, is that the render-pass register set was never the problem: b617
 * closed it against the reference and the stall did not move. The three values
 * that were NOT closed are the three this build closes -- and they were never
 * closed TOGETHER (the table is in the b623 note at the PRIMVTX select in
 * OP2GPU8916.cpp). Every earlier boot supplied a stride with no attributes, or
 * attributes with no stride, and neither is a valid configuration.
 *
 * The fragment program changes with it, from the sampler to kIr3FsVarCol,
 * because the sampler instrument cannot see the difference it is being asked
 * about: UV = position * 0.25 and the texture splits at 0.5, so both worlds
 * sample the white half. kIr3FsVarCol writes the varying straight to the
 * colour and marks the red channel with a constant 0x40, so "empty" is the
 * single dword 0xff400000 and "the position" is a two-axis ramp that still
 * carries R = 0x40 on every fragment.
 */
/*
 * b632 -- BACK TO 0, AND THIS IS A PRECONDITION RATHER THAN A VARIABLE.
 *
 * b631 closed the register axis of M6.1: the declaration is complete, at the
 * reference's values, in the reference's order, and any non-zero engagement
 * of it still parks the VPC. docs/11 7.175 parks the question and moves the
 * ladder to M6.2, the descriptor -- which needs a pipe that RETIRES, because
 * the whole measurement is the colour a completed draw leaves in the band.
 *
 * With `var` at 1 the band's layer B is the declaring submission: it stalls
 * at 3/4 and the ten draws after it report 0/4, so layer B's pixels are never
 * written and layer A's rows are all the boot can read. That is b631's own
 * result (`fences 3/4 = 1`, `0/4 = 10`) and it is not something a texture
 * question can be asked through.
 *
 * So this is b614's known-good configuration restored -- no declaration, no
 * wiring, nothing to wedge on -- and it is not a second variable in the sense
 * the one-change rule means: it changes no register the texture path reads and
 * no program byte. It removes the fault that would otherwise make the boot
 * unreadable, and the boot's own control is that the band retires at all.
 */
#define OP2_FB_LAYER_B_VAR   0U
/*
 * b592: THE DRAW IS REPEATED, BECAUSE THE CAPTURE IS THE FRAGILE PART.
 *
 * b589, b590 and b591 each made exactly one band draw per boot, and each time
 * the measurement was one reader away from being lost: b589's draw killed the
 * boot a tick later, b591's fell inside a console stall that resumed only at
 * ~126 s (the draw was at ~120 s) and the capture had already given up. A
 * single event at a single tick makes the experiment as reliable as the
 * weakest of the console, the reader and the tick.
 *
 * So the same draw is made OP2_FB_GPU_REPS times, OP2_FB_GPU_PERIOD ticks
 * apart. This is NOT a new experiment: every rep re-fills the sentinel and
 * re-draws the identical stream into the identical surface, so the reps must
 * agree, and disagreement is itself a finding.
 *
 * THE SPACING IS MEASURED, NOT CHOSEN FOR TIDINESS. The tick rate is 60 Hz
 * (OP2_FB_VSYNC_US = 16667), and the b590 capture confirms it the hard way:
 * the draw landed at vsync 2153 about 36 s in, and the 3600-tick timeline
 * lines sit ~62 s apart. So a period of 600 ticks is TEN SECONDS, and four
 * reps at 30/40/50/60 s would all fall inside the console stall that ate
 * b591 -- which resumed at about 126 s. A repetition whose whole span is
 * shorter than the outage it is meant to survive buys nothing.
 *
 * Hence 1800 ticks (30 s) x 8: vsync 1810..14410, i.e. 30 s to 240 s. The
 * first rep stays at 1810 so it is still directly comparable with b589,
 * b590 and b591, and the last four land after the observed resume. Every
 * tick is 1810 + k*1800, and 1800 is a multiple of 600, so each rep is still
 * 10 ticks past a presentClientScan -- the property the original tick was
 * chosen for.
 *
 * The risk this is checked against, not assumed away: draw_band() calls
 * drawSurface(), which the plugin's sweep already calls 122 times a boot, so
 * the path is self-contained per call -- it arms, binds and flushes each time.
 * A rep is the same shape as the sweep's 121st draw, which is why b591's
 * scissor fix had to exist before this could be written.
 */
#define OP2_FB_GPU_PERIOD 1800U
#define OP2_FB_GPU_REPS      8U
/*
 * b666 -- HOW MANY REPS THE CLIENT-QUAD WITNESS WAITS FOR, AND WHY IT IS NOT
 * OP2_FB_GPU_REPS.
 *
 * The witness below was gated on `op2_fb_gputest_n >= OP2_FB_GPU_REPS` (8).
 * The rep loop fires rep k at vsync `op2_fb_gputest_at + k * OP2_FB_GPU_PERIOD`,
 * so rep 8 needs 1810 + 7*1800 = 14,410 vsync ticks. b665's capture reached
 * `b592 rep 1 of 8` at vsync 2037 and never saw a second rep -- the boot simply
 * does not run long enough. So the gate was unreachable, and the way it failed
 * was silent: the outer `if` was never entered, so there was neither a
 * `b652 CLIENT QUAD ->` line nor a `b655 client quad NOT ARMED` line. An absent
 * draw and a draw that was never asked for looked identical, which is the exact
 * defect class this project keeps paying for.
 *
 * The fix is to stop using the rep COUNT as the readiness signal. What the
 * witness actually needs is "the GPU band has drawn at least once, so there is
 * a target and the pipe is known to be alive" -- one rep is enough for that.
 * Tying it to all 8 made a capture-length assumption into a correctness
 * condition.
 *
 * The rep loop is left at 8 on purpose: it is a capture-robustness device (a
 * capture that starts late should still see one), and lowering it would trade
 * one measurement for another. Only the WITNESS's precondition changes.
 */
#define OP2_FB_CLIENT_QUAD_AFTER 1U
/*
 * b595 -- THE OTHER CLOCK, SO THE TWO CAN BE COMPARED ON ONE LINE.
 *
 * §7.126 left this open rather than smoothed: rep 8 fired at vsync 14410 and
 * the capture's own `timer tick` read 191000 when the port went away, which
 * says 14,410 vsyncs completed in at most 191 s -- >= 75 Hz against
 * OP2_FB_VSYNC_US 16667 (60 Hz). Two counters, two files, no boot that printed
 * both, so "the wall-clock column is approximate" was the honest note.
 *
 * `op2_timer_tick_count` is sleh.c's vtimer interrupt counter, incremented in
 * the handler before rtclock_intr(). It is a plain non-static global there, so
 * one extern is all this needs. Printing it beside `count` turns the
 * discrepancy into a measurement: vsync/tick is the vsync period as a fraction
 * of the vtimer period, and the ratio is the same on every rep, so a rep that
 * disagrees names a lost or doubled interrupt rather than a rounding.
 */
extern uint64_t op2_timer_tick_count;
/*
 * b590: the sentinel the band's rows are filled with, and the shape of the
 * map. Defined HERE rather than beside the probe because vsyncFired() -- which
 * is 200 lines above the probe's body -- passes the value to it. A macro is
 * only defined below its user if the user is below it too (b472's lesson, the
 * other way round).
 */
#define OP2_FB_BAND_SENT 0xffab12cdU
#define OP2_FB_BAND_MAPC 48U
#define OP2_FB_BAND_MAPR  8U
/* b599: how many rows of the rectangle are printed run by run. Spread evenly
 * over `h` rather than listed, so the sample keeps covering its subject when
 * the band's height changes (b596's fixed list of six stopped at row 255 on a
 * 512-row band). */
#define OP2_FB_BAND_ROWS_N 8U
static uint32_t op2_fb_band_w, op2_fb_band_h, op2_fb_band_id;
static uint32_t op2_fb_band_nz0, op2_fb_band_nz1, op2_fb_band_tot;

static uint64_t op2_fb_last_kick = 0;
static uint64_t op2_fb_kick_count = 0;
static uint64_t op2_fb_present_count; /* moved up: vsyncFired timeline reads it */
class AppleCLCD; /* fwd: full type below, before use */
static AppleCLCD *op2_fb_instance = NULL; /* set in start(), for deadline dump */
/*
 * Which MDP5 pipe the scanout probe picked. Kept in a file-scope static so the
 * late "AppleCLCD ..." IOLog can report it: the early log lines inside start()
 * are overwritten by the ramoops ring before the boot finishes, so anything
 * that has to survive to the captured log must be printed near the end.
 */
static const char *op2_fb_pipe_name = "none";
/* The active pipe's CTL_FLUSH bit; op2_fb_kick_panel is defined before the
 * AppleCLCD class, so it cannot read the member directly. */
static uint32_t op2_fb_flush_bit = 0;
/* b512: one-shot so the flush value reaches the log exactly once per boot
 * rather than once per kick (106 kicks in b511). */
static uint32_t op2_fb_flush_log = 0;
/* b512: the panel readout instrument -- see op2_fb_draw_bands(). */
static uint32_t op2_fb_bands = 0;
static uint64_t op2_fb_bands_drawn = 0;
static void op2_fb_draw_bands(uintptr_t dst, uint32_t w, uint32_t h,
    uint32_t rowBytes);
static uint32_t op2_fb_last_shown = 0;    /* mirror of present()'s sLastShown */
static uint64_t op2_fb_last_direct_phys = 0; /* physical address of presented surface */

/*
 * Rung F3 reads this from OP2Surface.cpp: a surface-create log that says
 * "scanout 1" is a surface the panel is already reading, which distinguishes
 * the compositor's target from an offscreen render without correlating two
 * log lines by hand. A function rather than an extern variable so the writer
 * above stays private.
 */
uint64_t
op2_fb_scanout_phys(void)
{
	return op2_fb_last_direct_phys;
}

/* b476: when userland last swapped, so the vsync timer can tell "no new frame
 * yet" from "nothing has been submitted for ten seconds". */
static uint64_t op2_fb_last_swap_abs = 0;
/*
 * b477: the two instruments the 60 s timeline calls, declared here because both
 * are defined far below -- the census next to presentClientScan, because it
 * reads the same surface table, and the ASCII dump next to the copy path,
 * because it reads fPixels. The timer is defined between them.
 *
 * op2_fb_census_n is DEFINED here, not just declared: this is a .cpp, where a
 * bare `static uint32_t x;` is a definition, so a second one below would be a
 * redefinition rather than a tentative definition.
 */
static uint32_t op2_fb_census_n = 0;
static void op2_fb_census(void);
extern "C" void op2_fb_ascii_panel(const char *tag);
/*
 * b476: the MDP5 blocks, kept so the inventory can be printed a SECOND time
 * late in the boot. The comment above is the reason: start()'s own lines are
 * overwritten by the ramoops ring before the boot finishes, and the inventory
 * is the one thing in this file that has to survive to the captured log.
 */
static volatile uint32_t *op2_fb_p_rgb0 = NULL;
static volatile uint32_t *op2_fb_p_vig0 = NULL;
static volatile uint32_t *op2_fb_p_dma0 = NULL;
static volatile uint32_t *op2_fb_p_lm0  = NULL;
/*
 * b512: the blocks that decide what actually reaches the panel, none of which
 * this driver has ever read.
 *
 *  - lm0lo is the page this file used to call LM0 (mdp + 0x43000). The mdp5
 *    hardware catalog puts the layer mixers at { 0x44000, 0x45000 }, so LM0 is
 *    mdp + 0x44000 = 0x1a45000 and the old base read a page of nothing. That is
 *    why every `b476 lm0` dump in this project is all zeros: it was reading a
 *    hole, so the mixer has never actually been observed. Both are dumped, so
 *    the diff between them is the proof of which is which.
 *  - dspp0 and intf1 are the two blocks between the mixer and the DSI, and the
 *    DSI is the block that decides video vs command mode.
 */
static volatile uint32_t *op2_fb_p_lm0lo = NULL;
static volatile uint32_t *op2_fb_p_dspp0 = NULL;
static volatile uint32_t *op2_fb_p_intf1 = NULL;
static volatile uint32_t *op2_fb_p_dsi0  = NULL;
/*
 * Copy-path telemetry.
 *
 * B104 proved the pipe is still reading fPixels (active == fphys) and that
 * direct scanout is impossible by construction: directOK demands
 * s->width == fWidth, but the surface is 1242x2208 and the panel 480x854.
 * So every frame must go through the CPU copy -- and nothing arrived.
 *
 * The copy branch has four silent guards (src == 0, bpe != 4, dstPixels == 0,
 * and a memory-length bound). Any of them returning early looks identical from
 * the outside. Record the surface geometry plus which guard fired, and print it
 * from the late TL line, because every present-time log line is lost when the
 * ramoops ring wraps.
 */
static uint32_t op2_fb_dbg_w = 0, op2_fb_dbg_h = 0, op2_fb_dbg_bpr = 0;
static uint32_t op2_fb_dbg_dst_nz = 0;
static uint64_t op2_fb_dbg_off = 0, op2_fb_dbg_len = 0;
static uint64_t op2_fb_n_copy = 0, op2_fb_n_skip_src = 0, op2_fb_n_skip_bounds = 0;
/*
 * Display instrument (B179). Why these live here and are printed from the
 * timeline timer rather than where they change:
 *
 * the ramoops ring keeps only its TAIL (256 KiB). Every existing diagnostic
 * on the swap path is one-shot -- the per-selector line
 * `OP2 FB: <proc> sel N in A/B out C/D -> 0xRRRR` prints on the FIRST call
 * only, and swap()/present() log only their first 8/6 frames. Those all
 * happen in the first seconds of the boot, so a 240 s capture shows none of
 * them. That is why three boots in a row could not answer the one question
 * that matters: is userland still submitting swaps, and what is in them?
 *
 * These are printed every TL tick, so they survive regardless of when the
 * boot reached the interesting state.
 */
static uint32_t op2_fb_dbg_src_nz = 0;   /* source content measured AT COPY TIME */
static uint64_t op2_fb_begin_count = 0;  /* kOP2FBSwapBegin calls */
static uint64_t op2_fb_end_ok = 0;       /* kOP2FBSwapEnd accepted -> swap() */
static uint64_t op2_fb_end_bad = 0;      /* kOP2FBSwapEnd rejected */
static uint64_t op2_fb_end_desc = 0;     /* of the rejects: descriptor != NULL */
static uint64_t op2_fb_notify_sent = 0;  /* vsync callbacks actually posted */
static uint64_t op2_fb_notify_skip = 0;  /* dropped: no port or no fFunc */
static uint32_t op2_fb_last_target = 0;  /* last target_id present() resolved */
static uint32_t op2_fb_last_shown_id = 0;/* last surface id actually copied */

/*
 * b651 -- THE DESTINATION, ASKED FOR RATHER THAN GUESSED.
 *
 * The client's draw arrives as OP2_KMD_SUB_QUAD with `surface_id` zero: the
 * plugin that is on the device was built before this draw existed, and the
 * submit struct is fixed at 380 bytes so it cannot be given a new field without
 * a system flash. So the kernel needs its own answer to "which surface is the
 * client's".
 *
 * It is this one. `op2_fb_last_shown_id` is the surface present() actually
 * copied to the panel -- set at exactly one place, inside the copy path, and
 * non-zero only once a real present has happened. That is the same surface the
 * band draws into, and it is the client's render surface, not the panel buffer.
 *
 * Returning 0 is a legitimate answer and the caller must treat it as a refusal:
 * before the first present there is no such surface, and a draw into surface 0
 * would either fail or, worse, hit whatever id 0 resolves to.
 */
extern "C" uint32_t
op2_fb_band_target(void)
{
	return op2_fb_last_shown_id;
}
/*
 * The surface ASCII dump lives far below present() (it needs the ASCII ramp
 * helpers), so declare it here. Present() is the only caller: that is the one
 * point where a surface is guaranteed alive AND populated, so it is the only
 * safe place to read one for a dump.
 */
extern "C" void op2_fb_ascii_surface(OP2Surface *s, const char *tag);
extern uint64_t op2_fb_ascii_surface_last;
/* Moved up from the perf block so vsyncFired() can read them (B179). */
static uint64_t op2_fb_perf_deferred, op2_fb_perf_early;
static uint64_t op2_fb_swapwait_timeouts, op2_fb_swapwait_waits;
/* Same reason: these were declared just above swap(), far below the timer. */
static uint64_t op2_fb_swap_count;
static uint64_t op2_fb_present_no_target;
static uint8_t op2_fb_last_rec[0x278];    /* last swap record, for deadline dump */
static uint32_t op2_fb_last_nz = 0;       /* its sampled content */
/* b477: the denominator of op2_fb_last_nz -- see op2_fb_sample_total(). */
static uint32_t op2_fb_last_nz_total = 0;
static uint32_t op2_fb_last_cx0 = 0, op2_fb_last_cx1 = 0;   /* content extent */
static uint32_t op2_fb_last_cy0 = 0, op2_fb_last_cy1 = 0;
static uint32_t op2_fb_last_cw = 0;       /* surface width it was measured in */
static uint64_t op2_fb_last_pc = 0;
/*
 * b588 -- the sampler, forward-declared for vsyncFired(). It is defined with
 * the census block far below, and the M3 draw needs it to read the scanout
 * either side of the draw rather than waiting for the count % 600 readout that
 * b587's panic never reached.
 */
static uint32_t op2_fb_sample_nz(OP2Surface *s, uint32_t cap);
static uint32_t op2_fb_sample_total(OP2Surface *s);
static uint32_t op2_fb_samp_x0, op2_fb_samp_x1;
static uint32_t op2_fb_samp_y0, op2_fb_samp_y1;
/* b590: the band's sentinel and its reader -- defined next to the sampler,
 * forward-declared here because the one-shot in vsyncFired() uses them. */
static void op2_fb_band_fill(OP2Surface *s, uint32_t w, uint32_t h,
    uint32_t v);
static void op2_fb_band_probe(OP2Surface *s, uint32_t w, uint32_t h,
    uint32_t sent);
/* b662: the CPU-painted colour bars, forward-declared for the same reason. */
static bool op2_fb_cpu_bars(OP2Surface *s, uint32_t rows);
static uint64_t op2_fb_bars_drawn;      /* presents painted, for the log */

/*
 * b512: the panel is the only instrument that reads the SCANOUT path, and the
 * only reader of the panel is a human. Every memory-side measurement this
 * project owns -- panel_nz, dst_nz, bbox, the ASCII dumps -- reads the buffer
 * we WROTE, not the buffer the pipe READ. They agreed with each other for
 * eleven boots while the panel showed dashes, because they were all answering
 * the same question. This writes the question the panel can answer.
 *
 * The pattern is three full-width horizontal bands and nothing else:
 *
 *   - if the pipe latched our 32bpp / 1920-byte-row configuration, the panel
 *     shows three horizontal bands -- red, green, blue, top to bottom;
 *   - if it did not latch and is still scanning LK's 24bpp / 1440-byte-row
 *     frame, each row advances 1440 bytes while the content advances 1920, so
 *     every band shears down-and-left by 480 bytes = 120 px per row, and three
 *     horizontal bands become three diagonal stripes. Over 854 rows the drift
 *     is 410 KB, so they repeat and wrap.
 *
 * Horizontal vs diagonal cannot be confused, and neither shape can be produced
 * by the other hypothesis. The colours are full-width and saturated so that a
 * wrong channel order still reads as a band: geometry is what is measured here,
 * not colour. Deliberately, all three colours survive a 24bpp misread with
 * their hue intact (00 FF 00 00 -> green, FF 00 00 00 -> blue, 00 00 FF 00 ->
 * red under both 32bpp BGRA and 24bpp BGR), so a hue change cannot masquerade
 * as a stride change.
 *
 * Called AFTER the copy, so it is what the pipe reads on every frame and the
 * copy cannot erase it. Cost: 3 x w x 54 stores per frame, against the copy's
 * own w x h, i.e. about 19% of the work already being done at 15 Hz.
 */
static void
op2_fb_draw_bands(uintptr_t dst, uint32_t w, uint32_t h, uint32_t rowBytes)
{
	uint8_t *base = (uint8_t *)dst;
	if (base == NULL || w == 0 || h < 162 || rowBytes < (uint64_t)w * 4) {
		return;
	}
	static const uint32_t colour[3] = { 0x00FF0000u, 0x0000FF00u, 0x000000FFu };
	uint32_t top[3];
	top[0] = 0;
	top[1] = h / 2 - 27;
	top[2] = h - 54;
	for (uint32_t b = 0; b < 3; b++) {
		uint32_t y0 = top[b];
		uint32_t y1 = top[b] + 54;
		if (y1 > h) {
			y1 = h;
		}
		for (uint32_t y = y0; y < y1; y++) {
			uint32_t *row = (uint32_t *)(base + (uint64_t)y * rowBytes);
			for (uint32_t x = 0; x < w; x++) {
				row[x] = colour[b];
			}
		}
	}
	op2_fb_bands_drawn++;
}

static void
op2_fb_kick_panel(volatile uint32_t *ctl)
{
	if (ctl == NULL) {
		return;
	}
	uint64_t now = mach_absolute_time();
	/* Spacing to ensure previous DSI transfer finished (60 Hz = ~16.6 ms = 320,000 ticks) */
	if (op2_fb_last_kick != 0) {
		uint64_t diff = now - op2_fb_last_kick;
		if (diff < 280000ULL) {
			uint64_t wait_ticks = 280000ULL - diff;
			uint32_t us = (uint32_t)((wait_ticks * 10) / 192);
			if (us > 15000) {
				us = 15000;
			}
			if (us > 0) {
				IODelay(us);
			}
		}
	}
	op2_fb_last_kick = mach_absolute_time();
	op2_fb_kick_count++;

	__asm__ volatile("dsb sy" ::: "memory");
	/*
	 * CTL_FLUSH.
	 *
	 * History: this was the constant 0x00020041 -- VIG0 (bit 0) | LM0 (bit 6)
	 * | CTL (bit 17) -- which only latches anything when the active pipe is
	 * VIG0. It was then changed to index a per-pipe table, `0x00020040 |
	 * flushBit`, with the table
	 *
	 *     VIG0 -> 1u << 0     RGB0 -> 1u << 3     DMA0 -> 1u << 6
	 *
	 * and that table contradicts itself: DMA0's bit is LM0's bit. Whatever
	 * the real layout is, it cannot both put LM0 at 6 and DMA0 at 6, so at
	 * least one of those entries is wrong -- and the entry that matters here
	 * is RGB0's. If the layout runs VIG0,VIG1,RGB0,RGB1,DMA0,DMA1 then RGB0
	 * is bit 2 and `1u << 3` flushes RGB1 instead: the SRC0/SRC0_STRIDE/
	 * FORMAT writes below never latch, the pipe keeps scanning LK's frame
	 * forever, and the panel shows a sheared version of a buffer we are not
	 * even looking at. That is precisely the "stride-mismatched smear" this
	 * comment block was originally about -- and it is why a picture that is
	 * provably correct in memory (panel_nz, dst_nz, bbox all agree) can be
	 * wrong on the panel.
	 *
	 * The reason the error survived: VIG0 is the only pipe the MSM8994 path
	 * ever ran, and bit 0 is VIG0 under any ordering. A field that has only
	 * ever held one value is unexercised.
	 *
	 * So do not index the table. MSM8916's hardware catalog declares
	 * `.flush_hw_mask = 0xffffffff`, i.e. every flush bit is real, so
	 * flushing all of them is sanctioned by the hardware description; a
	 * flush bit for a block that is not in this CTL's pipeline is a no-op.
	 * Bits 0..17 cover every pipe (VIG0..DMA1), every layer mixer, the
	 * DSPPs, the cursors and CTL itself; nothing above 17 is defined.
	 */
	ctl[0x18 / 4] = 0x0003FFFFu;
	if (op2_fb_flush_log == 0) {
		op2_fb_flush_log = 1;
		IOLog("OP2 FB: b512 CTL_FLUSH=0x%08x (all blocks; pipe was %s, "
		    "table entry 0x%x NOT used)\n", 0x0003FFFFu, op2_fb_pipe_name,
		    op2_fb_flush_bit);
	}
	__asm__ volatile("dsb sy" ::: "memory");
	ctl[0x1c / 4] = 1;                       /* CTL0_START: kick DSI command-mode transfer */
	__asm__ volatile("dsb sy" ::: "memory");
}

enum {
	kOP2FBGetLayerDefaultSurface  = 3,
	kOP2FBSwapBegin               = 4,
	kOP2FBSwapEnd                 = 5,
	kOP2FBSwapWait                = 6,
	kOP2FBGetID                   = 7,
	kOP2FBGetDisplaySize          = 8,
	kOP2FBRequestPowerChange      = 12,
	kOP2FBIsMainDisplay           = 18,
	kOP2FBGetDotPitch             = 28,
	kOP2FBSurfaceIsReplaceable    = 49,
	kOP2FBNotifications           = 72,
	kOP2FBChangeFrameInfo         = 73,
	kOP2FBSupportedFrameInfo      = 74,
	kOP2FBDebugCopyPanel          = 96,   /* OP2 debug: the panel's front buffer (what is on screen) -> caller */
};

#define OP2_FB_SWAP_REC_SIZE          0x46c
#define OP2_FB_LAYERS                 4
#define OP2_FB_NOTIFY_TYPES           8
#define OP2_FB_NOTIFY_VSYNC           5
#define OP2_FB_VSYNC_US               16667   /* 60 Hz */
#define OP2_FB_DOT_PITCH              401     /* ppi, 5.5" 1080x1920 */
#define OP2_FB_FORMAT_BGRA            0x42475241
#define OP2_FB_DEFAULT_PHYS           0x03401000ULL
#define OP2_FB_DEFAULT_WIDTH          1080
#define OP2_FB_DEFAULT_HEIGHT         1920
#define OP2_FB_DEFAULT_ROWBYTES       4352    /* 1088 * 4 */

class IOAcceleratorES : public IOService {
	OSDeclareDefaultStructors(IOAcceleratorES);
};
OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);

class AGXAccelerator : public IOAcceleratorES {
	OSDeclareDefaultStructors(AGXAccelerator);
public:
	virtual IOReturn newUserClient(task_t owningTask, void *securityID,
	    UInt32 type, OSDictionary *properties,
	    IOUserClient **handler) APPLE_KEXT_OVERRIDE;
	virtual IOReturn newUserClient(task_t owningTask, void *securityID,
	    UInt32 type, IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AGXAccelerator, IOAcceleratorES);

IOReturn
AGXAccelerator::newUserClient(task_t owningTask, void *securityID,
    UInt32 type, OSDictionary *properties,
    IOUserClient **handler)
{
#if defined(ARM64_BOARD_CONFIG_MSM8994)
	OP2GPU *gpu = OP2GPU::getInstance();
	if (gpu) {
		return gpu->newUserClient(owningTask, securityID, type, properties, handler);
	}
#else
	/*
	 * MSM8916: OP2GPU.cpp is MSM8994-only, so there is no Adreno driver in
	 * this build for the accelerator to forward to.
	 *
	 * This used to return kIOReturnNotReady, which is why no Metal driver
	 * ever talked to this kernel: the service existed, the name matched,
	 * and every attempt to open it was refused at the door. The log proved
	 * it -- b483 published the accelerator and recorded zero selector
	 * calls, because the client never opened.
	 *
	 * The stub client answers the KMD contract without touching hardware,
	 * so the driver keeps talking and names what it wants next. If it
	 * cannot be created the old refusal stands.
	 */
	IOUserClient *uc = op2_agx_user_client(this, owningTask, securityID,
	    type, properties);
	if (uc != NULL) {
		*handler = uc;
		return kIOReturnSuccess;
	}
#endif
	return kIOReturnNotReady;
}

IOReturn
AGXAccelerator::newUserClient(task_t owningTask, void *securityID,
    UInt32 type, IOUserClient **handler)
{
	return newUserClient(owningTask, securityID, type, NULL, handler);
}

class IOMobileFramebuffer : public IOService {
	OSDeclareDefaultStructors(IOMobileFramebuffer);
};

OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);

class IOMobileFramebufferUserClient;

class AppleCLCD : public IOMobileFramebuffer {
	OSDeclareDefaultStructors(AppleCLCD);

	IOWorkLoop         *fWorkLoop;
	IOTimerEventSource *fVsync;
	uint64_t            fVsyncCount;

	static void vsyncFired(OSObject *owner, IOTimerEventSource *sender);

public:
	uint64_t      fPhys;
	uint32_t      fWidth, fHeight, fRowBytes;
	uintptr_t     fPixels;          /* kernel mapping of the panel memory */
	IOMemoryMap  *fMap;
	OP2Surface   *fSurface;         /* the panel memory as an IOSurface */
	IOLock       *fLock;            /* swaps and client list */
	OSArray      *fClients;
	uint32_t      fSwapID;
	bool          fConsolePaused;
	uint8_t       fPending[OP2_FB_SWAP_REC_SIZE];     /* latest swap, not yet shown */
	bool          fDirty;
	uint32_t      fFlushTicks;      /* vsync ticks between panel copies */
	bool          fPowerOff;        /* RequestPowerChange(0) */
	uint32_t      fFadeStep;        /* fade-out steps done while off */
	volatile uint32_t *fMdpCtl;
	volatile uint32_t *fMdpPP;
	volatile uint32_t *fDsi0;
	volatile uint32_t *fActivePipe;
	uint32_t           fPipeFlushBit;
	bool               fPipeHasScaler;   /* VIG pipes can downscale in hardware (MDP5 QSEED phase-step) */

	uint64_t      fBootStartMachTime;
	uint32_t      fLastProgressPct;
	bool          fUserlandTookOver;
	bool          fClientUI;             /* op2fb_client_ui: show client surfaces when server is blank */

	/*
	 * Double-buffered panel scanout. Buffer 0 is the LK splash memory
	 * (fPhys), buffer 1 a carveout slot. present() always writes the
	 * buffer the panel is NOT reading, then flips VIG0 SRC0 and kicks,
	 * so a DSI transfer never reads a half-written frame (the old
	 * "half the screen is stale/blank" tearing).
	 */
	uint64_t            fBufPhys[2];
	uintptr_t           fBufPixels[2];
	IOMemoryDescriptor *fBufMem;
	IOMemoryMap        *fBufMap;
	uint32_t            fFrontBuf;
	bool                fDoubleBuffer;

	/*
	 * Panel scanout orientation. Default OFF.
	 *
	 * B182 added this as a 180-degree rotation because a photo of the phone
	 * showed the iOS 12 lock screen with "Searching" bottom-right and
	 * "Press home to open" top-centre -- exactly opposite their real
	 * positions. That inference was WRONG: the photo had been taken with the
	 * phone upside down. The tell is the "vivo" logo on the phone's bottom
	 * chin, which only reads normally after rotating the photo 180 degrees,
	 * so the screen text was in fact upright on the device. A position
	 * argument from the screen alone cannot separate "the panel is rotated"
	 * from "the camera was rotated"; the handset's own branding can.
	 *
	 * Kept as a switch rather than deleted: it costs one predictable branch
	 * per row and it is the only way to correct the panel orientation
	 * without a rebuild if a board revision ever does mount the panel
	 * inverted. op2fb_rot180=1 turns it on.
	 */
	bool                fRotate180;

	/* Swap completion: SwapEnd arms an immediate present; SwapWait
	 * blocks the render server until its frame has left its buffer. */
	IOTimerEventSource *fPresentNow;
	uint32_t            fLastSwapEndID;
	uint32_t            fCompletedSwapID;
	bool                fSwapWaitEnabled;

	/* 2026-11-17 flash fix: copy at swap time, flip+kick when the DSI
	 * spacing allows. fEarlyCopy is set by presentPending for one present()
	 * call; that call either copies into the back buffer and leaves the
	 * flip pending (fFlipPending) or refuses (fEarlyRejected). */
	bool                fEarlyCopy;
	bool                fEarlyRejected;
	bool                fFlipPending;
	uint32_t            fFlipIdx;
	uintptr_t           fFlipPixels;
	uint64_t            fFlipPhys;
	void flipAndKick(void);

	/*
	 * b476: a present with no swap behind it.
	 *
	 * b476 measured swap=2 begin=2 end_ok=2 for a whole boot, with 1830 vsync
	 * notifications delivered to clients that never asked for a third frame.
	 * present() only ever runs when a swap arrives, so the GPU-less "show the
	 * fullest client surface" policy -- which is the only thing that can put a
	 * UI on this panel -- has never once executed. fForceScan makes a
	 * synthetic present skip the "re-show the last surface" fallback and go
	 * straight to the scan.
	 */
	bool                fForceScan;
	void presentClientScan(uint64_t idleTicks);
	static void presentNowFired(OSObject *owner, IOTimerEventSource *sender);
	void presentPending(void);

	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void addClient(IOMobileFramebufferUserClient *client);
	void removeClient(IOMobileFramebufferUserClient *client);
	void swap(const uint8_t *rec);
	void present(const uint8_t *rec);
	void drawProgressBar(uint32_t percent);
};

OSDefineMetaClassAndStructors(AppleCLCD, IOMobileFramebuffer);

class IOMobileFramebufferUserClient : public IOUserClient {
	OSDeclareDefaultStructors(IOMobileFramebufferUserClient);

public:
	AppleCLCD          *fFB;
	task_t              fTask;
	mach_port_t         fPort;
	io_user_reference_t fFunc[OP2_FB_NOTIFY_TYPES];
	io_user_reference_t fRefcon[OP2_FB_NOTIFY_TYPES];

	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) APPLE_KEXT_OVERRIDE;
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn registerNotificationPort(mach_port_t port, UInt32 type,
	    io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
	void notify(uint32_t type, const uint64_t *values, uint32_t count);
};

OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

/*
 * Size of the splash Apple logo for a given panel width.
 *
 * The asset is 194x237. The correct on-screen size is not a matter of taste:
 * it is whatever iOS's own ProgressUI draws, because the kernel splash is
 * supposed to hand over to that logo without the image visibly changing size.
 *
 * Measured from the first userland frame (B99):
 *
 *   OP2 FB: userland content bbox x 524..717 y 929..1165 in 1242x2208
 *
 * That is 194x237 pixels inside backboardd's 1242x2208 surface -- iOS draws
 * the asset at 1x, not at the 3x the "194x237 @3x" comment used to imply.
 * So the target width on any panel is panelW * 194 / 1242, which on this
 * 480-wide panel is 75 px. The splash used to draw the raw 194 px, i.e. 2.6x
 * too wide; an earlier attempt to copy the OnePlus 2's 194/1080 proportion
 * gave 86 px, still 15% too large, because OP2's panel is a different width
 * from iOS's render surface.
 *
 * op2fb_logo_w overrides the width in panel pixels.
 *
 * Shared by the splash renderer and drawProgressBar so the bar stays anchored
 * under the logo at whatever size it ends up.
 */
static void
op2_fb_logo_size(uint32_t panelW, uint32_t *outW, uint32_t *outH)
{
	uint32_t wantW = 0;

	PE_parse_boot_argn("op2fb_logo_w", &wantW, sizeof(wantW));
	if (wantW == 0) {
		wantW = (uint32_t)(((uint64_t)panelW * APPLE_LOGO_WIDTH) / 1242);
	}
	if (wantW < 48) {
		wantW = 48;
	}
	if (wantW > panelW) {
		wantW = panelW;
	}

	*outW = wantW;
	*outH = (uint32_t)(((uint64_t)APPLE_LOGO_HEIGHT * (uint64_t)wantW) / APPLE_LOGO_WIDTH);
	if (*outH < 1) {
		*outH = 1;
	}
}

/*
 * Vertical centre of the boot logo, as a fraction of panel height.
 *
 * From the same bbox: the logo spans y 929..1165 of 2208, so its centre sits
 * at 1047/2208 = 47.4%. The old 850/1920 = 44.3% was OP2-calibrated and put
 * our splash ~27 px too high on an 854-tall panel.
 */
static int32_t
op2_fb_logo_center_y(uint32_t panelH)
{
	return (int32_t)(((uint64_t)panelH * 1047) / 2208);
}

void
AppleCLCD::drawProgressBar(uint32_t percent)
{
	if (fPixels == 0) return;
	uint8_t *fb = (uint8_t *)fPixels;

	/*
	 * These were all calibrated for the OnePlus 2's 1080x1920 panel:
	 * a 440-wide bar at y=1030. On our 480x854 panel y=1030 is past the
	 * bottom edge, so the bar was drawn entirely off-screen and never
	 * appeared. Anchor it to the logo instead of using literals: the logo
	 * is a fixed 194x237 pixels, so its bottom edge is
	 * logoCentre + 237/2, and on the OP2 the bar sat 62 px below that.
	 */
	int32_t bar_w = (int32_t)(((int64_t)fWidth * 440) / 1080);
	int32_t bar_h = (int32_t)(((int64_t)fHeight * 12) / 1920);
	if (bar_w > (int32_t)fWidth - 32) bar_w = (int32_t)fWidth - 32;
	if (bar_w < 40) bar_w = 40;
	if (bar_h < 6) bar_h = 6;

	int32_t logoCenterY = op2_fb_logo_center_y(fHeight);
	int32_t gapY = (int32_t)(((int64_t)fHeight * 62) / 1920);

	/* Anchor under the logo at its actual (scaled) height, not the raw asset. */
	uint32_t logoW_unused = 0, logoH_now = APPLE_LOGO_HEIGHT;
	op2_fb_logo_size(fWidth, &logoW_unused, &logoH_now);
	(void)logoW_unused;

	int32_t bx0 = (int32_t)(fWidth / 2) - (bar_w / 2);
	int32_t by0 = logoCenterY + ((int32_t)logoH_now / 2) + gapY;
	int32_t bx1 = bx0 + bar_w;
	int32_t by1 = by0 + bar_h;
	if (percent > 100) percent = 100;
	int32_t fill_x = bx0 + (bar_w * (int32_t)percent) / 100;

	int32_t cr = bar_h / 2; /* 6 px radius */
	int32_t cy = by0 + cr;
	int32_t lcx = bx0 + cr;
	int32_t rcx = bx1 - cr;

	for (int32_t y = by0; y < by1; y++) {
		if (y < 0 || y >= (int32_t)fHeight) continue;
		uint32_t *row = (uint32_t *)(void *)(fb + (uint32_t)y * fRowBytes);
		for (int32_t x = bx0; x < bx1; x++) {
			if (x < 0 || x >= (int32_t)fWidth) continue;
			bool inside = true;
			if (x < lcx) {
				int32_t dx = x - lcx;
				int32_t dy = y - cy;
				if (dx * dx + dy * dy > cr * cr) inside = false;
			} else if (x > rcx) {
				int32_t dx = x - rcx;
				int32_t dy = y - cy;
				if (dx * dx + dy * dy > cr * cr) inside = false;
			}
			if (inside) {
				if (x <= fill_x) {
					row[x] = 0xFFFFFFFFu;
				} else {
					row[x] = 0xFF3A3A3Cu;
				}
			}
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
	op2_fb_kick_panel(fMdpCtl);
}

extern "C" void
op2_fb_kick_panel_external(void)
{
	if (op2_fb_instance != NULL && op2_fb_instance->fMdpCtl != NULL) {
		__asm__ volatile("dsb sy" ::: "memory");
		op2_fb_kick_panel(op2_fb_instance->fMdpCtl);
	}
}

static void op2_cpu_boost(void);
static void
op2_cpu_boost_thread(__unused void *param, __unused wait_result_t wr)
{
	IOSleep(20000);
	op2_cpu_boost();
	/* returning from a kernel thread's entry terminates it */
}

extern "C" void op2_threaddump_start(void);

/*
 * Effective CPU clock: count core cycles (PMCCNTR_EL0) across 10 ms of the
 * 19.2 MHz generic timer. Nothing in this port programs the A53 PLL, so the
 * cores run at whatever LK left them at; this tells us what that is.
 * Disable with boot-arg op2_cpumhz=0.
 */
extern "C" uint32_t op2_measure_cpu_mhz(void);
extern "C" uint32_t op2_cpu_mhz_now;
uint32_t op2_cpu_mhz_now = 0;   /* last measurement, shown on every OP2 TOP line */
extern "C" uint32_t
op2_measure_cpu_mhz(void)
{
	uint32_t enable = 1;
	PE_parse_boot_argn("op2_cpumhz", &enable, sizeof(enable));
	if (enable == 0) {
		return 0;
	}
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	uint64_t pmcr = 0;
	__asm__ volatile("mrs %0, PMCR_EL0" : "=r"(pmcr));
	__asm__ volatile("msr PMCR_EL0, %0" : : "r"(pmcr | 1ULL | (1ULL << 2)));
	__asm__ volatile("msr PMCNTENSET_EL0, %0" : : "r"(1ULL << 31));
	__asm__ volatile("isb" ::: "memory");
	uint64_t c0 = 0, c1 = 0;
	uint64_t t0 = mach_absolute_time();
	__asm__ volatile("mrs %0, PMCCNTR_EL0" : "=r"(c0));
	while (mach_absolute_time() - t0 < 192000ULL) {
		/* spin 10 ms */
	}
	uint64_t t1 = mach_absolute_time();
	__asm__ volatile("mrs %0, PMCCNTR_EL0" : "=r"(c1));
	ml_set_interrupts_enabled(istate);
	if (t1 <= t0) {
		return 0;
	}
	op2_cpu_mhz_now = (uint32_t)(((c1 - c0) * 192ULL) / ((t1 - t0) * 10ULL));
	return op2_cpu_mhz_now;
}

/*
 * A53 cluster 768 -> 1536 MHz, the way stock Linux does it:
 *   LK leaves PLL0 at 1536 MHz (L=0x50) feeding the CPUs through the /2
 *   post-divider (LF mux sel 2), with APC0 (PM8994 S8, FTS2 range0) at the
 *   NOMINAL-corner 1.0 V. 1536 MHz is fuse corner 4 (TURBO):
 *   1. vote VDD_MX (smpa2) to SUPER_TURBO via RPM (cpr vdd-mx-corner-map),
 *   2. APC0 -> 1.145 V (stock open-loop TURBO PVS voltage) via the
 *      system-cci SAW2 VCTL; must be confirmed by PMIC_STS,
 *   3. HF mux sel 3 = PLL0 undivided.
 * Every precondition is checked; any surprise aborts before step 3.
 * boot-arg op2_cpuboost=0 disables.
 */
/*
 * Thermal throttle (op2_snapshot.c op2_thermal_thread): back to the LK clock path (PLL0 /2, 768 MHz) and up again.
 * Lowering the clock at the TURBO voltage is always safe; the voltage stays where the boost put it.
 */
static volatile uint32_t *op2_boost_glb, *op2_boost_saw;
static uint32_t op2_boost_mux_fast, op2_boost_mux_slow, op2_vlevel_fast, op2_vlevel_slow;

static bool
op2_apc0_set_vlevel(uint32_t v)
{
	op2_boost_saw[0x1c / 4] = v;
	__asm__ volatile("dsb sy" ::: "memory");
	for (int i = 0; i < 500; i++) {
		if ((op2_boost_saw[0x14 / 4] & 0xff) == v) {
			return true;
		}
		IODelay(1);
	}
	return false;
}

/*
 * Thermal throttle (op2_snapshot.c op2_thermal_thread). On: clock down to the LK path (PLL0 /2, 768 MHz) FIRST, then
 * APC0 back to LK's voltage -- round fable-45 showed the A53 cores (TSENS 7..10) still climbing at idle at 768 MHz
 * with the TURBO 1.145 V left on: leakage, not load. Off: voltage up and confirmed FIRST, then the clock; if the
 * PMIC does not confirm, the clock stays down.
 */
extern "C" int op2_cpu_set_throttle(int on);
extern "C" int
op2_cpu_set_throttle(int on)
{
	if (op2_boost_glb == NULL) {
		return 0;   /* never boosted: already at 768 MHz and LK's voltage */
	}
	if (on) {
		op2_boost_glb[0x54 / 4] = op2_boost_mux_slow;
		__asm__ volatile("dsb sy; isb" ::: "memory");
		IODelay(10);
		if (op2_vlevel_slow && !op2_apc0_set_vlevel(op2_vlevel_slow)) {
			IOLog("OP2 THERM: APC0 did not confirm vlevel 0x%x\n", op2_vlevel_slow);
		}
	} else {
		if (!op2_apc0_set_vlevel(op2_vlevel_fast)) {
			IOLog("OP2 THERM: APC0 did not confirm TURBO vlevel 0x%x: staying at 768 MHz\n", op2_vlevel_fast);
			return (int)op2_measure_cpu_mhz();
		}
		IODelay(300);   /* slew up, as the boost does */
		op2_boost_glb[0x54 / 4] = op2_boost_mux_fast;
		__asm__ volatile("dsb sy; isb" ::: "memory");
		IODelay(10);
	}
	return (int)op2_measure_cpu_mhz();
}

extern "C" uint32_t op2_measure_cpu_mhz(void);
static void
op2_cpu_boost(void)
{
	uint32_t en = 1;
	PE_parse_boot_argn("op2_cpuboost", &en, sizeof(en));
	if (en == 0) {
		IOLog("OP2 BOOST: disabled by boot-arg\n");
		return;
	}
	volatile uint32_t *pll = (volatile uint32_t *)ml_io_map(0xf9015000, 0x1000);
	volatile uint32_t *glb = (volatile uint32_t *)ml_io_map(0xf900d000, 0x1000);
	volatile uint32_t *saw = (volatile uint32_t *)ml_io_map(0xf9065000, 0x1000);
	if (pll == NULL || glb == NULL || saw == NULL) {
		IOLog("OP2 BOOST: abort: map failed\n");
		return;
	}
	uint32_t mode = pll[0x00 / 4], l = pll[0x04 / 4], user = pll[0x10 / 4];
	uint32_t mux = glb[0x54 / 4];
	uint32_t acc0 = glb[0x84 / 4], acc1 = glb[0x88 / 4], acc2 = glb[0x8c / 4], acc3 = glb[0x90 / 4];
	uint32_t sawid = saw[0x04 / 4], sawver = saw[0xfd0 / 4];
	IOLog("OP2 BOOST: pre: PLL0 MODE=%08x L=%08x USER=%08x MUX=%08x ACC=%x/%x/%x/%x SAW ID=%08x VER=%08x\n",
	    mode, l, user, mux, acc0, acc1, acc2, acc3, sawid, sawver);
	if (!(mode & 0x80000000u) || l != 0x50 || !(user & 0x8u) ||
	    ((mux >> 3) & 3) != 0 || ((mux >> 1) & 3) != 2) {
		IOLog("OP2 BOOST: abort: clock tree not in the expected LK state\n");
		return;
	}
	if ((acc0 | acc1 | acc2 | acc3) != 0) {
		IOLog("OP2 BOOST: abort: mem-acc not at nominal/turbo setting\n");
		return;
	}
	if (!((sawid >> 2) & 1) || (sawver >> 28) != 3) {
		IOLog("OP2 BOOST: abort: SAW2 has no PMIC arbiter / unknown version\n");
		return;
	}

	/* 1. VDD_MX up first (RPM wire value = corner - 1; SUPER_TURBO = 7). */
	if (!op2_rpm_set_corner(OP2_RPM_RSC_SMPA, 2, 6)) {
		IOLog("OP2 BOOST: abort: RPM did not ack VDD_MX super-turbo vote\n");
		return;
	}

	/* 2. APC0 voltage: FTS2 range0, 5 mV/step from 0 V. */
	const uint32_t vlevel = 1145000 / 5000;   /* 0xE5 = 1.145 V */
	uint32_t vlevel_lk = saw[0x14 / 4] & 0xff;   /* what LK left (NOMINAL, ~1.0 V): the throttle returns to it */
	if (saw[0x08 / 4] == 0) {
		saw[0x08 / 4] = 0x01;                 /* SAW2_CFG per DT (qcom,saw2-cfg) */
	}
	saw[0x18 / 4] = 1;                        /* RST: state machine to idle */
	__asm__ volatile("dsb sy" ::: "memory");
	saw[0x1c / 4] = vlevel;                   /* VCTL, port 0 */
	__asm__ volatile("dsb sy" ::: "memory");
	uint32_t sts = 0, waited = 0;
	for (waited = 0; waited < 500; waited++) {
		sts = saw[0x14 / 4];
		if ((sts & 0xff) == vlevel) {
			break;
		}
		IODelay(1);
	}
	if ((sts & 0xff) != vlevel) {
		IOLog("OP2 BOOST: abort: PMIC_STS=%08x never confirmed vlevel 0x%x; clock unchanged\n",
		    sts, vlevel);
		return;
	}
	IODelay(300);                             /* slew 1.0 -> 1.145 V at ~2.4 mV/us, with margin */

	/* 3. HF mux -> PLL0 full rate. */
	uint32_t newmux = (mux & ~(3u << 3)) | (3u << 3);
	glb[0x54 / 4] = newmux;
	op2_boost_glb = glb;
	op2_boost_saw = saw;
	op2_boost_mux_fast = newmux;
	op2_boost_mux_slow = mux;
	op2_vlevel_fast = vlevel;
	/* PMIC_STS reads 0 before the first VCTL write (round fable-46): then LK's documented NOMINAL 1.0 V (0xC8),
	 * the stock voltage LK itself runs 768 MHz at */
	op2_vlevel_slow = (vlevel_lk >= 0xb4 && vlevel_lk < vlevel) ? vlevel_lk : 1000000 / 5000;
	IOLog("OP2 BOOST: throttle returns to vlevel 0x%x (LK's)\n", op2_vlevel_slow);
	extern int op2_temp_throttled;   /* op2_snapshot.c: already too hot when the boost ran -> back down at once */
	if (op2_temp_throttled) {
		IOLog("OP2 BOOST: thermal throttle active: back to 768 MHz\n");
		op2_cpu_set_throttle(1);
	}
	__asm__ volatile("dsb sy; isb" ::: "memory");
	IODelay(10);
	uint32_t mhz = op2_measure_cpu_mhz();
	IOLog("OP2 BOOST: done: APC0 vlevel 0x%x (PMIC_STS %08x after %uus), MUX %08x -> %08x, cpu now ~%u MHz\n",
	    vlevel, sts, waited, mux, glb[0x54 / 4], mhz);
}

/*
 * b476: dump an MDP5 register block as hex, eight dwords a line.
 *
 * Why read rather than recall: on this board the working pipe is RGB0 and LK
 * configured it, so RGB0's live registers are the only authoritative template
 * for what an MDP5 pipe on MSM8916 needs -- FORMAT, UNPACK_PATTERN, OPMODE,
 * DST_FORMAT, and the LM0 stage map are all values nothing in this file ever
 * writes, and every one of them is required to bring up a second pipe. VIG0 is
 * the pipe that carries the QSEED phase-step downscaler and it is idle with
 * SRC0 = 0, so bringing it up means copying RGB0's shape. Two boots of guessing
 * against one boot of reading is not a trade worth making.
 *
 * dwords is always a multiple of 8, so no line is partly out of range; the
 * whole block is inside the 0x1000 mapping either way.
 */
static void
op2_fb_dump_block(const char *tag, volatile uint32_t *p, uint32_t off,
    uint32_t dwords)
{
	if (p == NULL) {
		IOLog("OP2 FB: b476 %s unmapped\n", tag);
		return;
	}
	for (uint32_t i = 0; i < dwords; i += 8) {
		uint32_t b = off + i * 4;
		IOLog("OP2 FB: b476 %s +%03x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		    tag, b,
		    p[(b + 0x00) / 4], p[(b + 0x04) / 4], p[(b + 0x08) / 4],
		    p[(b + 0x0c) / 4], p[(b + 0x10) / 4], p[(b + 0x14) / 4],
		    p[(b + 0x18) / 4], p[(b + 0x1c) / 4]);
	}
}

/*
 * b476: the whole display-hardware inventory, in one place so it can be
 * printed twice -- once at boot with LK's values, and once at the first swap
 * with our own, which is the copy that survives the ramoops ring.
 */
static void
op2_fb_dump_mdp(const char *when, volatile uint32_t *ctl, volatile uint32_t *pp,
    bool hasScaler, uint32_t flushBit)
{
	IOLog("OP2 FB: b476 mdp %s active=%s scaler=%d flush=0x%x\n",
	    when, op2_fb_pipe_name, hasScaler ? 1 : 0, flushBit);
	op2_fb_dump_block("rgb0", op2_fb_p_rgb0, 0x00, 0x40);
	op2_fb_dump_block("rgb0", op2_fb_p_rgb0, 0x200, 0x20);
	op2_fb_dump_block("vig0", op2_fb_p_vig0, 0x00, 0x40);
	op2_fb_dump_block("vig0", op2_fb_p_vig0, 0x200, 0x20);
	op2_fb_dump_block("dma0", op2_fb_p_dma0, 0x00, 0x20);
	op2_fb_dump_block("ctl0", ctl, 0x00, 0x40);
	/*
	 * b512: CTL1 and CTL2 share CTL0's page -- the catalog gives
	 * .ctl.base = {0x1000, 0x1200, 0x1400}, so they are +0x200 and +0x400
	 * from the same mapping. Dumped because "which CTL drives INTF1/DSI" is
	 * a question this file has never answered, and an earlier session left
	 * it open as "likely CTL1 (0x1a03000)" -- a guess that the catalog
	 * rules out, since 0x1a03000 is not a CTL base at all.
	 */
	op2_fb_dump_block("ctl1", ctl + 0x200 / 4, 0x00, 0x20);
	op2_fb_dump_block("ctl2", ctl + 0x400 / 4, 0x00, 0x20);
	op2_fb_dump_block("lm0", op2_fb_p_lm0, 0x00, 0x40);
	op2_fb_dump_block("lm0lo", op2_fb_p_lm0lo, 0x00, 0x40);
	op2_fb_dump_block("dspp0", op2_fb_p_dspp0, 0x00, 0x20);
	op2_fb_dump_block("intf1", op2_fb_p_intf1, 0x00, 0x20);
	op2_fb_dump_block("dsi0", op2_fb_p_dsi0, 0x00, 0x20);
	op2_fb_dump_block("pp0", pp, 0x00, 0x20);
	/*
	 * b512: two comparisons, not field decodes. Which CTL is live is "which
	 * of the three has a non-zero LAYER_0"; which page is the mixer is
	 * "which of lm0 / lm0lo is not all zero". Both are zero/non-zero
	 * questions, so neither depends on knowing a bit layout -- which is the
	 * only way this file has ever got a register question wrong.
	 */
	{
		uint32_t c0 = ctl[0x00 / 4];
		uint32_t c1 = ctl[0x200 / 4];
		uint32_t c2 = ctl[0x400 / 4];
		uint32_t l0 = (op2_fb_p_lm0 != NULL) ? op2_fb_p_lm0[0x00 / 4] : 0;
		uint32_t ll = (op2_fb_p_lm0lo != NULL) ? op2_fb_p_lm0lo[0x00 / 4] : 0;
		IOLog("OP2 FB: b512 layer0 ctl0=0x%08x ctl1=0x%08x ctl2=0x%08x "
		    "| lm0@45000=0x%08x lm0lo@44000=0x%08x\n", c0, c1, c2, l0, ll);
	}
}

bool
AppleCLCD::start(IOService *provider)
{
	PE_Video video;

	if (!IOService::start(provider)) {
		return false;
	}
	op2_threaddump_start(); /* no-op unless op2_deadline is armed */
	{
		uint32_t mhz = op2_measure_cpu_mhz();
		IOLog("OP2 CPU: effective clock ~%u MHz (A53 Fmax 1555; 0 = not measured)\n", mhz);
	}
#if defined(ARM64_BOARD_CONFIG_MSM8994)
	/*
	 * MSM8916: compile this whole clock/RPM block out.
	 *
	 * These are MSM8994's c0_pll (0xf9015000), c0_mux (0xf900d000) and APC0
	 * SAW2 (0xf9065000). On MSM8916 those addresses are unrelated or secure
	 * peripherals, so even the "read-only dump" below is a bad idea -- an
	 * access to an unclocked or protected block is an external abort, i.e.
	 * a panic. The CPU boost that follows is 8994-specific too (PM8994 S8
	 * FTS2 + SAW2 VCTL + PLL0 super-turbo); there is no 8916 equivalent
	 * here, so it is not started rather than started and aborted.
	 */
	{
		/* READ-ONLY dump of the A53 clock tree and APC0 voltage controller,
		 * to plan the 767 -> 1555 MHz bring-up from real register values. */
		volatile uint32_t *pll = (volatile uint32_t *)ml_io_map(0xf9015000, 0x1000); /* c0_pll */
		volatile uint32_t *mux = (volatile uint32_t *)ml_io_map(0xf900d000, 0x1000); /* c0_mux (ALIAS0_GLB) */
		volatile uint32_t *saw = (volatile uint32_t *)ml_io_map(0xf9065000, 0x1000); /* APC0 SAW2 */
		if (pll != NULL) {
			IOLog("OP2 CLK: PLL0 MODE=%08x L=%08x ALPHA=%08x USER=%08x CFG=%08x STAT=%08x TLO=%08x THI=%08x\n",
			    pll[0x00 / 4], pll[0x04 / 4], pll[0x08 / 4], pll[0x10 / 4],
			    pll[0x14 / 4], pll[0x1c / 4], pll[0x20 / 4], pll[0x24 / 4]);
			IOLog("OP2 CLK: PLL1 MODE=%08x L=%08x ALPHA=%08x USER=%08x CFG=%08x STAT=%08x TLO=%08x THI=%08x\n",
			    pll[0x40 / 4], pll[0x44 / 4], pll[0x48 / 4], pll[0x50 / 4],
			    pll[0x54 / 4], pll[0x5c / 4], pll[0x60 / 4], pll[0x64 / 4]);
		}
		if (mux != NULL) {
			IOLog("OP2 CLK: MUX 0x50=%08x 0x54=%08x 0x58=%08x DIAG=%08x\n",
			    mux[0x50 / 4], mux[0x54 / 4], mux[0x58 / 4], mux[0x1c / 4]);
		}
		if (saw != NULL) {
			IOLog("OP2 CLK: SAW2 ID=%08x CFG=%08x SPM_STS=%08x AVS_STS=%08x PMIC_STS=%08x VCTL=%08x AVS_CTL=%08x AVS_LIM=%08x\n",
			    saw[0x04 / 4], saw[0x08 / 4], saw[0x0c / 4], saw[0x10 / 4],
			    saw[0x14 / 4], saw[0x1c / 4], saw[0x20 / 4], saw[0x24 / 4]);
			IOLog("OP2 CLK: SAW2 DATA0..7=%08x %08x %08x %08x %08x %08x %08x %08x VER=%08x\n",
			    saw[0x40 / 4], saw[0x44 / 4], saw[0x48 / 4], saw[0x4c / 4],
			    saw[0x50 / 4], saw[0x54 / 4], saw[0x58 / 4], saw[0x5c / 4], saw[0xfd0 / 4]);
		}
	}
	{
		/* Defer the boost: RPM SMD is still being brought up by OP2GPU at
		 * this point (round 3 got "RPM did not ack" from that race), and
		 * op2_rpm_request is not re-entrant. 20 s later it is idle. */
		thread_t bth;
		if (kernel_thread_start(op2_cpu_boost_thread, NULL, &bth) == KERN_SUCCESS) {
			thread_deallocate(bth);
		}
	}
#endif /* ARM64_BOARD_CONFIG_MSM8994 */
	PE_current_console(&video);
#if defined(ARM64_BOARD_CONFIG_MSM8916)
	/*
	 * MSM8916: PE_current_console carries no panel geometry on this board --
	 * its console is the ramoops buffer (pe_serial.c), not a framebuffer.
	 * Take the panel size from the disp0 node instead: it is the same
	 * provider whose canvas-width/canvas-height backboardd's
	 * IOMobileFramebuffer client reads, so the two cannot disagree.
	 *
	 * vivo Y21L panel is 480x854 and the ADT publishes exactly that.
	 *
	 * fPhys stays 0: the LK continuous-splash carveout is outside the
	 * physmap on this part, so there is no scanout buffer we may publish.
	 * The panel surface below is heap-backed instead -- enough for the
	 * display stack to exist and for CoreAnimation to render into, which is
	 * what __sb__mainDisplayConfiguration() actually needs.
	 */
	{
		OSData *cw = OSDynamicCast(OSData, provider->getProperty("canvas-width"));
		OSData *ch = OSDynamicCast(OSData, provider->getProperty("canvas-height"));
		fWidth = (cw != NULL && cw->getLength() >= sizeof(uint32_t))
		    ? *(const uint32_t *)cw->getBytesNoCopy() : 480;
		fHeight = (ch != NULL && ch->getLength() >= sizeof(uint32_t))
		    ? *(const uint32_t *)ch->getBytesNoCopy() : 854;
	}
	{
		uint32_t ov = 0;
		if (PE_parse_boot_argn("op2fb_w", &ov, sizeof(ov)) && ov >= 64) {
			fWidth = ov;
		}
		if (PE_parse_boot_argn("op2fb_h", &ov, sizeof(ov)) && ov >= 64) {
			fHeight = ov;
		}
	}
	fPhys = 0;
	fRowBytes = fWidth * 4;
	IOLog("OP2 FB: msm8916 panel %ux%u stride=%u (heap-backed, no scanout)\n",
	    fWidth, fHeight, fRowBytes);
#else
	fPhys = video.v_baseAddr;
	fWidth = (uint32_t)video.v_width;
	fHeight = (uint32_t)video.v_height;
	fRowBytes = (uint32_t)video.v_rowBytes;
	if (fPhys == 0 || fWidth == 0 || fHeight == 0 || fRowBytes < fWidth * 4) {
		fPhys = OP2_FB_DEFAULT_PHYS;
		fWidth = OP2_FB_DEFAULT_WIDTH;
		fHeight = OP2_FB_DEFAULT_HEIGHT;
		fRowBytes = OP2_FB_DEFAULT_ROWBYTES;
	}
#endif /* ARM64_BOARD_CONFIG_MSM8916 */

#if defined(ARM64_BOARD_CONFIG_MSM8994)
	/*
	 * MSM8994 MDSS. None of these addresses mean anything on MSM8916, and
	 * ml_io_map of an unclocked or protected block faults on first access,
	 * so the whole map-and-reprogram sequence is compiled out there. The
	 * MSM8916 branch below leaves every pointer NULL, which makes each
	 * present path take its software-only branch.
	 */
	volatile uint32_t *mmcc = (volatile uint32_t *)ml_io_map(0xfd8c0000, 0x6000);
	fMdpCtl                 = (volatile uint32_t *)ml_io_map(0xfd902000, 0x1000);
	volatile uint32_t *vig0 = (volatile uint32_t *)ml_io_map(0xfd905000, 0x1000);
	volatile uint32_t *rgb0 = (volatile uint32_t *)ml_io_map(0xfd915000, 0x1000);
	volatile uint32_t *dma0 = (volatile uint32_t *)ml_io_map(0xfd925000, 0x1000);
	volatile uint32_t *lm0  = (volatile uint32_t *)ml_io_map(0xfd945000, 0x1000);
	fMdpPP                  = (volatile uint32_t *)ml_io_map(0xfd971000, 0x1000);
	fDsi0                   = (volatile uint32_t *)ml_io_map(0xfd998000, 0x1000);

	if (mmcc != NULL) {
		IOLog("OP2 FB: MMCC MDSS AHB=0x%08x AXI=0x%08x MDP=0x%08x PCLK0=0x%08x BYTE0=0x%08x GDSC=0x%08x\n",
		    mmcc[0x2308 / 4], mmcc[0x2314 / 4], mmcc[0x231c / 4],
		    mmcc[0x2334 / 4], mmcc[0x233c / 4], mmcc[0x2304 / 4]);
	}
	if (fMdpCtl != NULL) {
		IOLog("OP2 FB: CTL0 LAYER0=0x%08x LAYER1=0x%08x TOP=0x%08x FLUSH=0x%08x START=0x%08x\n",
		    fMdpCtl[0x00 / 4], fMdpCtl[0x04 / 4], fMdpCtl[0x14 / 4], fMdpCtl[0x18 / 4], fMdpCtl[0x1c / 4]);
	}
	if (lm0 != NULL) {
		IOLog("OP2 FB: LM0 OP=0x%08x OUT=0x%08x BORDER=0x%08x\n",
		    lm0[0x00 / 4], lm0[0x04 / 4], lm0[0x08 / 4]);
	}
	if (vig0 != NULL) {
		IOLog("OP2 FB: VIG0 SRC0=0x%08x SIZE=0x%08x STRIDE=%u FMT=0x%08x UNPACK=0x%08x\n",
		    vig0[0x14 / 4], vig0[0x00 / 4], vig0[0x24 / 4], vig0[0x30 / 4], vig0[0x34 / 4]);
	}
	if (rgb0 != NULL) {
		IOLog("OP2 FB: RGB0 SRC0=0x%08x SIZE=0x%08x STRIDE=%u FMT=0x%08x UNPACK=0x%08x\n",
		    rgb0[0x14 / 4], rgb0[0x00 / 4], rgb0[0x24 / 4], rgb0[0x30 / 4], rgb0[0x34 / 4]);
	}
	if (dma0 != NULL) {
		IOLog("OP2 FB: DMA0 SRC0=0x%08x SIZE=0x%08x STRIDE=%u FMT=0x%08x UNPACK=0x%08x\n",
		    dma0[0x14 / 4], dma0[0x00 / 4], dma0[0x24 / 4], dma0[0x30 / 4], dma0[0x34 / 4]);
	}
	if (fMdpPP != NULL) {
		IOLog("OP2 FB: PP0 TEAR=0x%08x SYNC_H=0x%08x AUTO=0x%08x LINES=%u\n",
		    fMdpPP[0x00 / 4], fMdpPP[0x08 / 4], fMdpPP[0x38 / 4], fMdpPP[0x28 / 4]);
	}
	if (fDsi0 != NULL) {
		IOLog("OP2 FB: DSI0 CTRL=0x%08x STAT=0x%08x MDP_CTRL=0x%08x TRIG=0x%08x MUX=0x%08x\n",
		    fDsi0[0x00 / 4], fDsi0[0x04 / 4], fDsi0[0x3c / 4], fDsi0[0x80 / 4], fDsi0[0x84 / 4]);
	}

	fActivePipe = NULL;
	fPipeFlushBit = 0;
	fPipeHasScaler = false;
	const char *pipeName = "NONE";

	if (rgb0 != NULL && rgb0[0x14 / 4] != 0) {
		fActivePipe = rgb0;
		fPipeFlushBit = 1u << 3; /* RGB0 bit 3 */
		pipeName = "RGB0";
	} else if (vig0 != NULL && vig0[0x14 / 4] != 0) {
		fActivePipe = vig0;
		fPipeFlushBit = 1u << 0; /* VIG0 bit 0 */
		fPipeHasScaler = true; /* VIG pipes carry the MDP5 phase-step downscaler */
		pipeName = "VIG0";
	} else if (dma0 != NULL && dma0[0x14 / 4] != 0) {
		fActivePipe = dma0;
		fPipeFlushBit = 1u << 6; /* DMA0 bit 6 */
		pipeName = "DMA0";
	}

	if (fActivePipe != NULL) {
		uint64_t lkPhys = fActivePipe[0x14 / 4];
		uint32_t lkStride = fActivePipe[0x24 / 4];
		uint32_t lkSize = fActivePipe[0x00 / 4];
		IOLog("OP2 FB: active bootloader pipe %s at 0x%llx (size=0x%08x stride=%u)\n",
		    pipeName, lkPhys, lkSize, lkStride);
		if (lkPhys != 0) {
			fPhys = lkPhys;
		}
		if (lkStride >= 1080 * 4) {
			fRowBytes = lkStride;
		}
		if ((lkSize & 0xffff) >= 1080) {
			fWidth = lkSize & 0xffff;
			fHeight = (lkSize >> 16) & 0xffff;
		}

		/*
		 * Phase 8 MDP5 Direct Scanout: Reconfigure active pipe to 32bpp
		 * XRGB/BGRA at fPhys with 4352-byte row stride.
		 */
		fActivePipe[0x00 / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x04 / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x08 / 4] = 0;
		fActivePipe[0x0c / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x10 / 4] = 0;
		fActivePipe[0x14 / 4] = (uint32_t)fPhys;
		fActivePipe[0x24 / 4] = fRowBytes;
		fActivePipe[0x30 / 4] = 0x000236ffu;
		fActivePipe[0x34 / 4] = 0x03020001u;
		if (fPipeHasScaler) {
			fActivePipe[0x204 / 4] = 0;
		}
		__asm__ volatile("dsb sy" ::: "memory");
		IOLog("OP2 FB: reconfigured active pipe %s to 32bpp at 0x%llx (%ux%u stride=%u)\n",
		    pipeName, fPhys, fWidth, fHeight, fRowBytes);
	} else {
		IOLog("OP2 FB: no active pipe found, configuring RGB0 on LM0\n");
		fActivePipe = rgb0;
		fPipeFlushBit = 1u << 3;
		if (rgb0 != NULL) {
			rgb0[0x00 / 4] = (fHeight << 16) | fWidth;
			rgb0[0x04 / 4] = (fHeight << 16) | fWidth;
			rgb0[0x08 / 4] = 0;
			rgb0[0x0c / 4] = (fHeight << 16) | fWidth;
			rgb0[0x10 / 4] = 0;
			rgb0[0x14 / 4] = (uint32_t)fPhys;
			rgb0[0x24 / 4] = fRowBytes;
			rgb0[0x30 / 4] = 0x000236ffu;
			rgb0[0x34 / 4] = 0x03020001u;
		}
		if (fMdpCtl != NULL) {
			fMdpCtl[0x00 / 4] = 1 << 9; /* RGB0 stage BASE on LM0 */
		}
	}
#else /* ARM64_BOARD_CONFIG_MSM8916 */
	/*
	 * MSM8916 MDSS.
	 *
	 * The register offsets are identical to MSM8994's -- only the block base
	 * differs (0x1a00000 here vs 0xfd900000 there) -- so every address below
	 * is OP2's with the base substituted. Cross-checked against upstream
	 * msm8916.dtsi: mdss@1a00000, mdp@1a01000 (size 0x89000), dsi@1a98000.
	 * The offset that clinches it is DSI0: OP2's 0xfd998000 maps to
	 * 0x1a98000, which is exactly the dsi node's address.
	 *
	 * Opt-in: op2fb_scanout=1. Reading MDSS while its GDSC/clocks are off is
	 * an external abort, i.e. a panic, so the software-only path stays the
	 * default and this is enabled deliberately per run.
	 */
	fMdpCtl = NULL;
	fMdpPP = NULL;
	fDsi0 = NULL;
	fActivePipe = NULL;
	fPipeFlushBit = 0;
	fPipeHasScaler = false;

	{
		int scanout = 0;
		PE_parse_boot_argn("op2fb_scanout", &scanout, sizeof(scanout));
		if (scanout) {
			volatile uint32_t *vig0 = (volatile uint32_t *)ml_io_map(0x1a05000, 0x1000);
			volatile uint32_t *rgb0 = (volatile uint32_t *)ml_io_map(0x1a15000, 0x1000);
			volatile uint32_t *dma0 = (volatile uint32_t *)ml_io_map(0x1a25000, 0x1000);
			/*
			 * b512: LM0 is mdp+0x44000. The catalog for this MDP5 family
			 * (msm8917, the same layout) gives .lm.base = {0x44000,
			 * 0x45000} alongside .ctl.base = {0x1000,0x1200,0x1400},
			 * .pipe_rgb.base = {0x14000,...}, .pipe_dma.base =
			 * {0x24000} and .pp.base = {0x70000} -- four of which
			 * already match this file exactly, which is what makes the
			 * fifth authoritative rather than a guess.
			 */
			volatile uint32_t *lm0 = (volatile uint32_t *)ml_io_map(0x1a45000, 0x1000);
			volatile uint32_t *lm0lo = (volatile uint32_t *)ml_io_map(0x1a44000, 0x1000);
			fMdpCtl = (volatile uint32_t *)ml_io_map(0x1a02000, 0x1000);
			fMdpPP = (volatile uint32_t *)ml_io_map(0x1a71000, 0x1000);
			fDsi0 = (volatile uint32_t *)ml_io_map(0x1a98000, 0x1000);
			op2_fb_p_dspp0 = (volatile uint32_t *)ml_io_map(0x1a55000, 0x1000);
			op2_fb_p_intf1 = (volatile uint32_t *)ml_io_map(0x1a6b800, 0x1000);
			op2_fb_p_lm0lo = lm0lo;
			op2_fb_p_dsi0  = fDsi0;

			/*
			 * Which pipe did LK leave scanning out? SRC0 is at +0x14 and
			 * holds the framebuffer address the bootloader programmed, so
			 * this discovers both the pipe and the splash buffer without
			 * having to know either in advance.
			 */
			struct {
				const char *name;
				volatile uint32_t *p;
				uint32_t flushBit;
				bool scaler;
			} pipes[3] = {
				{ "RGB0", rgb0, 1u << 3, false },
				{ "VIG0", vig0, 1u << 0, true },
				{ "DMA0", dma0, 1u << 6, false },
			};
			for (unsigned i = 0; i < 3; i++) {
				if (pipes[i].p == NULL) {
					IOLog("OP2 FB: msm8916 pipe %s unmapped\n", pipes[i].name);
					continue;
				}
				uint32_t src0 = pipes[i].p[0x14 / 4];
				uint32_t size = pipes[i].p[0x00 / 4];
				uint32_t stride = pipes[i].p[0x24 / 4];
				IOLog("OP2 FB: msm8916 pipe %s src0=0x%08x size=0x%08x stride=%u\n",
				    pipes[i].name, src0, size, stride);
				if (src0 != 0 && fActivePipe == NULL) {
					fActivePipe = pipes[i].p;
					fPipeFlushBit = pipes[i].flushBit;
					fPipeHasScaler = pipes[i].scaler;
					fPhys = src0;
					op2_fb_pipe_name = pipes[i].name;
					op2_fb_flush_bit = pipes[i].flushBit;
					IOLog("OP2 FB: msm8916 active pipe is %s\n", pipes[i].name);
				}
			}

			/*
			 * b476: inventory the display hardware BEFORE this file writes
			 * anything to it, so what is read is LK's configuration and not
			 * our own. Three facts are established here and none of them can
			 * be recalled:
			 *
			 *  - which pipe LK left running, and whether it is the one that
			 *    carries the scaler (RGB0 has none; VIG0 does);
			 *  - the running pipe's complete configuration, which is the
			 *    template a second pipe must copy in order to compose --
			 *    FORMAT, UNPACK_PATTERN, OPMODE and DST_FORMAT are values
			 *    nothing in this file writes, and all of them are needed;
			 *  - CTL0's layer-stage map and LM0's geometry, which say whether
			 *    a second stage is wired to the mixer at all.
			 *
			 * Read-only: no register is written in this block.
			 */
			IOLog("OP2 FB: b476 pipes rgb0=%d vig0=%d dma0=%d active=%s scaler=%d flush=0x%x\n",
			    (rgb0 != NULL) ? 1 : 0, (vig0 != NULL) ? 1 : 0,
			    (dma0 != NULL) ? 1 : 0, op2_fb_pipe_name,
			    fPipeHasScaler ? 1 : 0, fPipeFlushBit);
			op2_fb_p_rgb0 = rgb0;
			op2_fb_p_vig0 = vig0;
			op2_fb_p_dma0 = dma0;
			op2_fb_p_lm0  = lm0;
			op2_fb_dump_mdp("lk", fMdpCtl, fMdpPP, fPipeHasScaler, fPipeFlushBit);

			if (fActivePipe != NULL) {
				/*
				 * Retarget the pipe at our panel geometry and 32bpp BGRA,
				 * keeping LK's framebuffer address. Same register writes as
				 * the MSM8994 path, which is why the offsets carry over.
				 */
				fActivePipe[0x00 / 4] = (fHeight << 16) | fWidth;
				fActivePipe[0x04 / 4] = (fHeight << 16) | fWidth;
				fActivePipe[0x08 / 4] = 0;
				fActivePipe[0x0c / 4] = (fHeight << 16) | fWidth;
				fActivePipe[0x10 / 4] = 0;
				fActivePipe[0x14 / 4] = (uint32_t)fPhys;
				fActivePipe[0x24 / 4] = fRowBytes;
				fActivePipe[0x30 / 4] = 0x000236ffu;
				fActivePipe[0x34 / 4] = 0x03020001u;
				if (fPipeHasScaler) {
					fActivePipe[0x204 / 4] = 0;
				}
				__asm__ volatile("dsb sy" ::: "memory");
				IOLog("OP2 FB: msm8916 scanout ON %ux%u stride=%u at 0x%llx flush=0x%x\n",
				    fWidth, fHeight, fRowBytes, fPhys, fPipeFlushBit);
			} else {
				IOLog("OP2 FB: msm8916 no active pipe; software-only\n");
				fPhys = 0;
			}
		} else {
			IOLog("OP2 FB: msm8916 scanout disabled (op2fb_scanout=0)\n");
		}
	}
#endif /* ARM64_BOARD_CONFIG_MSM8994 */

	fLock = IOLockAlloc();
	fClients = OSArray::withCapacity(4);
#if defined(ARM64_BOARD_CONFIG_MSM8916)
	/*
	 * If the scanout probe found LK's framebuffer, render straight into it
	 * so composited frames are what the pipe is reading. Otherwise fall back
	 * to a heap buffer: CoreAnimation still gets a default surface, the
	 * frames are just discarded instead of displayed.
	 */
	if (fPhys != 0) {
		fSurface = op2_surface_create_physical(fPhys, fWidth, fHeight,
		    fRowBytes, OP2_FB_FORMAT_BGRA);
	} else {
		fSurface = op2_surface_create_heap(fWidth, fHeight, fRowBytes,
		    OP2_FB_FORMAT_BGRA);
	}
#else
	fSurface = op2_surface_create_physical(fPhys, fWidth, fHeight, fRowBytes, OP2_FB_FORMAT_BGRA);
#endif
	fPixels = fSurface != NULL ? fSurface->kernelAddress() : 0;
	fWorkLoop = IOWorkLoop::workLoop();
	if (fLock == NULL || fClients == NULL || fPixels == 0 || fWorkLoop == NULL) {
		IOLog("OP2 FB: setup failed\n");
		OSSafeReleaseNULL(fSurface);    /* stays published: also held by the table */
		OSSafeReleaseNULL(fWorkLoop);
		return false;
	}
	fVsync = IOTimerEventSource::timerEventSource(this, &AppleCLCD::vsyncFired);
	if (fVsync == NULL || fWorkLoop->addEventSource(fVsync) != kIOReturnSuccess) {
		IOLog("OP2 FB: no vsync timer\n");
		return false;
	}
	/*
	 * 15 Hz, matching the documented default at the top of this file.
	 *
	 * This was `hz = 60`, which contradicts its own comment and is the
	 * configuration that starves the CPU: fFlushTicks becomes 1, so the
	 * vsync timer runs a full 1242x2208 -> 480x854 downscale every 16.6 ms
	 * at 800 MHz. Every boot that has ever shown a usable UI passed
	 * op2fb_hz=15 explicitly (B188/B197, panel_nz 410-412); every boot
	 * without it read 4-80, with the boot splash overwritten by a black
	 * copy. 60/15 = 4, i.e. one flush every four vsyncs.
	 */
	uint32_t hz = 15;
	PE_parse_boot_argn("op2fb_hz", &hz, sizeof(hz));
	fFlushTicks = (hz == 0 || hz >= 60) ? 1 : 60 / hz;
	int cui = 1;
	PE_parse_boot_argn("op2fb_client_ui", &cui, sizeof(cui));
	fClientUI = (cui != 0);
	{
		uint32_t rot = 0;   /* see the fRotate180 comment: default OFF, B182's
		                     * "the panel is inverted" reading was a bad
		                     * inference from an upside-down photograph. */
		PE_parse_boot_argn("op2fb_rot180", &rot, sizeof(rot));
		fRotate180 = (rot != 0);
	}
	{
		/*
		 * b512: the panel readout. Off by default: it overwrites the
		 * splash and paints over every composited frame, so it is a
		 * deliberate per-run instrument, not a behaviour change.
		 */
		uint32_t bd = 0;
		PE_parse_boot_argn("op2fb_bands", &bd, sizeof(bd));
		op2_fb_bands = (bd != 0) ? 1 : 0;
		if (op2_fb_bands != 0) {
			IOLog("OP2 FB: b512 bands ON -- three horizontal bands, "
			    "red/green/blue at rows 0/%u/%u of %u\n",
			    fHeight / 2 - 27, fHeight - 54, fHeight);
		}
	}
	/*
	 * b587 -- when to make the GPU draw into the scanout, in vsync ticks.
	 *
	 * The cmdline has 8 bytes of headroom (247 of 255), which is why the
	 * argument is a FLAG and the tick is a constant here rather than a
	 * value on the command line. Off is the default: this is a measurement,
	 * not a behaviour, and a boot without the flag draws nothing new.
	 *
	 * The tick is chosen, not guessed. `presentClientScan` runs when
	 * (count % 600) == 0 and can copy a client surface over the scanout, so
	 * the draw is placed just AFTER one of those: 1810 is ten ticks past
	 * 1800, which leaves a full 590 ticks (about 39 s at 15 Hz) before the
	 * next scan can overwrite it -- and the panel readout samples every
	 * 10 s, so it cannot miss a box that lives that long.
	 */
	{
		uint32_t gt = 0;
		PE_parse_boot_argn("op2gt", &gt, sizeof(gt));
		op2_fb_gputest_at = (gt != 0) ? 1810U : 0U;
		/*
		 * b666 -- THE BUILD SAYS WHICH BUILD IT IS.
		 *
		 * The gate's constant is the only thing b666 changed, and it has
		 * no other visible effect, so a boot that omits this line cannot
		 * be distinguished from a b665 image -- and b665's capture looks
		 * plausible while measuring the old gate. b655 lost a cycle to
		 * exactly this shape (an old plugin bundle still on the device
		 * while the log looked healthy), so the value is printed by the
		 * image that is running rather than asserted by the verdict.
		 */
		IOLog("OP2 FB: b666 gate: the client-quad witness waits for "
		    "rep >= %u (b665 and earlier: %u), rep period %u ticks\n",
		    (unsigned)OP2_FB_CLIENT_QUAD_AFTER, (unsigned)OP2_FB_GPU_REPS,
		    (unsigned)OP2_FB_GPU_PERIOD);
		IOLog("OP2 FB: b667: a draw whose control does not retire now "
		    "returns FALSE, so the client-quad one-shot stays armed and "
		    "retries instead of spending itself on an empty draw\n");
		IOLog("OP2 FB: b668: a failed client-quad attempt keeps the "
		    "geometry and retries, bounded at 3 attempts so it cannot "
		    "become a per-present wedge loop\n");
		IOLog("OP2 FB: b669: the control draw now builds with kGeom64 "
		    "and the surface draw with the client's rectangle -- one "
		    "global was serving both\n");
		IOLog("OP2 FB: b670: the re-init probe is OFF unless op2reinit=1 "
		    "-- b664 answered it, and its reset was costing the first "
		    "draw of every boot\n");
		IOLog("OP2 FB: b671: the client's quad now writes fo3 "
		    "(0xffbf8040) into the page drawPrepare owns AND fo2 "
		    "(0x40404040) into the band's private page, which its bind "
		    "names -- three different dwords, so the histogram says "
		    "which page the SP read. The quad also gets its own "
		    "histogram now; the first-ten-draws gate excluded it\n");
		if (op2_fb_gputest_at != 0) {
			IOLog("OP2 FB: b592 M3 armed: %u GPU draws into the "
			    "scanout, first at vsync %u, then every %u ticks\n",
			    (unsigned)OP2_FB_GPU_REPS,
			    (unsigned)op2_fb_gputest_at,
			    (unsigned)OP2_FB_GPU_PERIOD);
		}
	}
	fVsync->setTimeoutUS(OP2_FB_VSYNC_US);

	IOLog("OP2 FB: fPixels=0x%lx fPhys=0x%llx %ux%u stride=%u\n",
	    (unsigned long)fPixels, fPhys, fWidth, fHeight, fRowBytes);

	/* Render authentic Apple boot splash: pitch-black background with white Apple logo & progress bar */
	if (fPixels != 0) {
		uint8_t *fb = (uint8_t *)fPixels;

		/* 1. Deep pitch-black background */
		bzero(fb, (size_t)fHeight * fRowBytes);

		/* 2. Official Apple Retina Boot Logo from ProgressUI (194x237 @3x) */
		/* Scaled to the panel by op2_fb_logo_size(); see the note there. */
		int32_t logoW = APPLE_LOGO_WIDTH;
		int32_t logoH = APPLE_LOGO_HEIGHT;
		{
			uint32_t lw = 0, lh = 0;
			op2_fb_logo_size(fWidth, &lw, &lh);
			logoW = (int32_t)lw;
			logoH = (int32_t)lh;
		}
		int32_t lx0 = (int32_t)(fWidth / 2) - (logoW / 2);
		int32_t logoCenterY = op2_fb_logo_center_y(fHeight);
		int32_t ly0 = logoCenterY - (logoH / 2);

		IOLog("OP2 FB: splash logo %dx%d (asset %dx%d) at %d,%d on %ux%u\n",
		    logoW, logoH, APPLE_LOGO_WIDTH, APPLE_LOGO_HEIGHT, lx0, ly0, fWidth, fHeight);

		for (int32_t ly = 0; ly < logoH; ly++) {
			int32_t y = ly0 + ly;
			if (y < 0 || y >= (int32_t)fHeight) continue;
			uint32_t *row = (uint32_t *)(void *)(fb + (uint32_t)y * fRowBytes);
			uint32_t sy = (uint32_t)(((uint64_t)ly * APPLE_LOGO_HEIGHT) / (uint64_t)logoH);
			const uint8_t *alpha_row = &apple_logo_alpha[sy * APPLE_LOGO_WIDTH];
			for (int32_t lx = 0; lx < logoW; lx++) {
				uint32_t sx = (uint32_t)(((uint64_t)lx * APPLE_LOGO_WIDTH) / (uint64_t)logoW);
				uint8_t a = alpha_row[sx];
				if (a != 0) {
					int32_t x = lx0 + lx;
					if (x >= 0 && x < (int32_t)fWidth) {
						row[x] = (0xFFu << 24) | ((uint32_t)a << 16) | ((uint32_t)a << 8) | (uint32_t)a;
					}
				}
			}
		}

		/* 3. Authentic iOS Progress Bar: initialize animator at 0% */
		fBootStartMachTime = mach_absolute_time();
		fLastProgressPct = 0;
		fUserlandTookOver = false;
		drawProgressBar(0);
		__asm__ volatile("dsb sy" ::: "memory");
		IOLog("OP2 FB: authentic Apple boot splash rendered to framebuffer (0x%llx)\n", fPhys);
	}

	/* Kick command-mode panel to replace the LK splash logo with iOS boot screen */
	op2_fb_kick_panel(fMdpCtl);
	delay(20000); /* 20 ms to allow initial frame transfer to finish cleanly */
	IOLog("OP2 FB: initial panel kickoff complete (kicks=%llu)\n", op2_fb_kick_count);

	/* Immediate-present timer + swap completion (see presentPending). */
	fPresentNow = IOTimerEventSource::timerEventSource(this, &AppleCLCD::presentNowFired);
	if (fPresentNow != NULL && fWorkLoop->addEventSource(fPresentNow) != kIOReturnSuccess) {
		fPresentNow->release();
		fPresentNow = NULL;
	}
	{
		uint32_t sw = 1;
		PE_parse_boot_argn("op2fb_swapwait", &sw, sizeof(sw));
		fSwapWaitEnabled = (sw != 0);
	}

	/* Second panel buffer from the LK-reserved carveout (slot 1). */
	fBufPhys[0] = fPhys;
	fBufPixels[0] = fPixels;
	fFrontBuf = 0;
	fDoubleBuffer = false;
	fEarlyCopy = false;
	fEarlyRejected = false;
	fFlipPending = false;
	fForceScan = false;
	{
		uint32_t db = 1;   /* 2026-11-17: back on. Only panel-sized surfaces use the carveout now (OP2Surface), so slot 1 is free; single-buffered copies write the buffer the DSI is reading (flashes). op2fb_double=0 turns it off. */
		PE_parse_boot_argn("op2fb_double", &db, sizeof(db));
		uint64_t bytes = ((uint64_t)fHeight * fRowBytes + 0xfffULL) & ~0xfffULL;
		uint64_t back = (db != 0) ? op2_carveout_alloc_slot((uint32_t)bytes) : 0;
		if (back != 0) {
			fBufMem = IOMemoryDescriptor::withPhysicalAddress(back, bytes, kIODirectionInOut);
			if (fBufMem != NULL) {
				fBufMap = fBufMem->map(kIOMapWriteCombineCache);
			}
			if (fBufMap != NULL && fBufMap->getVirtualAddress() != 0) {
				fBufPhys[1] = back;
				fBufPixels[1] = (uintptr_t)fBufMap->getVirtualAddress();
				memcpy((void *)fBufPixels[1], (const void *)fPixels, (size_t)fHeight * fRowBytes);
				__asm__ volatile("dsb sy" ::: "memory");
				fDoubleBuffer = true;
			}
		}
		IOLog("OP2 FB: double buffering %s (buf0 0x%llx, buf1 0x%llx), swapwait %s\n",
		    fDoubleBuffer ? "ON" : "off", fBufPhys[0], fBufPhys[1],
		    fSwapWaitEnabled ? "on" : "off");
	}

	setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient");
	setProperty("external", false);
	/* iOS 12 reads this as a dictionary (VideoToolbox FigGetAlignmentForIOSurfaceOutputToDisplayService:
	 * DisplayPipePlaneBaseAlignment -> PlaneBaseAlignmentLinear). As a bare number, mediaserverd threw
	 * "-[__NSCFNumber objectForKey:]" and died whenever a video started (2026-11-17). */
	{
		OSDictionary *align = OSDictionary::withCapacity(1);
		OSNumber *linear = OSNumber::withNumber(64ULL, 32);
		if (align != NULL && linear != NULL) {
			align->setObject("PlaneBaseAlignmentLinear", linear);
			setProperty("DisplayPipePlaneBaseAlignment", align);
		}
		OSSafeReleaseNULL(linear);
		OSSafeReleaseNULL(align);
	}
	registerService();
	IOLog("OP2 FB: AppleCLCD %ux%u stride %u at 0x%llx, default surface %u, flush every %u vsyncs, client-ui %s\n",
	    fWidth, fHeight, fRowBytes, fPhys, fSurface->id, fFlushTicks, fClientUI ? "on" : "off");
	/*
	 * Printed here, next to the line above, so it survives the ring: the
	 * probe's own IOLog happens far too early to reach the captured log.
	 */
	IOLog("OP2 FB: scanout pipe %s flushbit 0x%x double %s buf1 0x%llx\n",
	    op2_fb_pipe_name, fPipeFlushBit, fDoubleBuffer ? "on" : "off", fBufPhys[1]);
	op2_fb_instance = this;

	/*
	 * Phase 1 Metal Bring-Up: Publish IOAcceleratorES service.
	 * CoreAnimation and Metal.framework discover graphics accelerators via
	 * IOServiceMatching("IOAcceleratorES") and IOServiceMatching("AGXAccelerator").
	 * By default (metal=0), no accelerator is published so CoreAnimation uses
	 * its native, fully-functional CPU software rasterizer.
	 *
	 * The two names below are not a guess: Metal.framework's loader reads
	 * exactly these two properties off this service and nothing else
	 * (0x182fd84d4 in the dyld cache -- IORegistryEntryCreateCFProperty for
	 * "MetalPluginName" and "MetalPluginClassName", then
	 * /System/Library/Extensions/<name>.bundle, then
	 * [[cls alloc] initWithAcceleratorPort:svc]).
	 *
	 * metal=1  AGXMetalA8 / AGXPrincipalDevice
	 *          Apple's A8 driver. It is real code for the wrong silicon: it
	 *          proves the door opens (b485: backboardd opened our user client
	 *          and called selectors 7 and 2) and cannot draw. Note that
	 *          AGXPrincipalDevice is a class that REFUSES -- its only method
	 *          logs "Attempting to load Metal bundle via AGXPrincipalDevice is
	 *          not supported!" and returns nil -- so this level can never
	 *          produce a device. The class that would is AGXA8Device.
	 *
	 * metal=2  OP2Metal, NO class property
	 *          The loader's -[NSBundle classNamed:] branch is skipped
	 *          entirely and it goes straight to -principalClass, which reads
	 *          NSPrincipalClass out of the plist. b486 showed why this
	 *          matters: with the class property set, the bundle loaded and
	 *          +load ran, but neither classNamed: nor principalClass returned
	 *          a class, so the initialiser was never called. Removing one of
	 *          the two lookups tests which one is lying.
	 *
	 * metal=3  OP2Metal / OP2MetalDevice
	 *          Both properties, i.e. the classNamed: branch. Kept so the two
	 *          paths can be compared without rebuilding the rootfs.
	 */
	uint32_t metal = 0;
	PE_parse_boot_argn("metal", &metal, sizeof(metal));
	if (metal > 0) {
		const char *pluginName = (metal >= 2) ? "OP2Metal" : "AGXMetalA8";
		const char *pluginClass = (metal >= 3) ? "OP2MetalDevice" :
		    (metal == 2 ? NULL : "AGXPrincipalDevice");

		AGXAccelerator *accelerator = OSTypeAlloc(AGXAccelerator);
		if (accelerator != NULL) {
			if (accelerator->init() && accelerator->attach(this)) {
				accelerator->setName("sgx");
				accelerator->setProperty("MetalPluginName",
				    pluginName);
				if (pluginClass != NULL) {
					accelerator->setProperty(
					    "MetalPluginClassName", pluginClass);
				}
				/*
				 * The GL names stay on Apple's driver at every
				 * level. Only the Metal path is the experiment;
				 * pointing IOGLESBundleName at a bundle with no
				 * GL entry points would break a path that
				 * currently works.
				 */
				accelerator->setProperty("IOGLBundleName",
				    "AGXMetalA8");
				accelerator->setProperty("IOGLPluginName",
				    "AGXMetalA8");
				accelerator->setProperty("IOGLESBundleName",
				    "AGXGLDriver");
				accelerator->setProperty("IOGLESMetalBundleName",
				    "AGXMetalA8");
				IOLog("OP2 FB: metal=%u: published AGXAccelerator "
				    "naming %s/%s\n", metal, pluginName,
				    pluginClass != NULL ? pluginClass :
				    "(principalClass)");
				accelerator->setProperty(kIOUserClientClassKey,
				    "OP2AGXUserClient");
				accelerator->registerService();
			}
			accelerator->release();
		}
	} else {
		/*
		 * No Metal accelerator, but CoreAnimation still needs the two
		 * bundle-name properties to exist.
		 *
		 * OP2 hit this as a hard SIGSEGV: SpringBoard's
		 * _gfxInitializeLibrary queries the IORegistry for
		 * IOGLESBundleName / IOGLESMetalBundleName, got NULL for both,
		 * and died in CFStringGetLength(NULL)
		 * (docs/milestone-16-phase6-springboard-metal-accelerated.md:26).
		 * They fixed it by publishing the names from the accelerator.
		 *
		 * That left the impression the properties need an accelerator to
		 * live on. They do not: the query is a registry search, so any
		 * service carrying them satisfies it. Publishing them here keeps
		 * the fix without registering an AGXAccelerator -- which matters,
		 * because OP2 also documented the opposite failure: once a Metal
		 * accelerator exists, CoreAnimation routes drawing to it, and with
		 * no working PM4 encoder that yields entirely black frames
		 * (docs/milestone-19-lockscreen-homescreen-verified.md:57).
		 *
		 * So: name present, no device behind it. CoreAnimation falls back
		 * to the software path the framebuffer already implements.
		 */
		setProperty("IOGLESBundleName", "AGXGLDriver");
		setProperty("IOGLESMetalBundleName", "AGXGLDriver");
		IOLog("OP2 FB: metal disabled; published IOGLESBundleName=AGXGLDriver "
		    "(no accelerator), using native CPU software rasterization\n");
	}

	return true;
}

void
AppleCLCD::vsyncFired(OSObject *owner, IOTimerEventSource *sender)
{
	AppleCLCD *fb = (AppleCLCD *)owner;
	uint64_t now = mach_absolute_time();
	uint64_t count = ++fb->fVsyncCount;
	uint64_t values[6] = {
		(uint32_t)count, (uint32_t)(count >> 32),
		(uint32_t)now, (uint32_t)(now >> 32),
		0, 0,
	};

	/* 60s display timeline: WHEN does the panel go black (timer vs event).
	 * ~20 lines/run; survives the ring. */
	if ((count % 3600) == 0 && op2_fb_instance != NULL &&
	    op2_fb_instance->fPixels != 0) {
		uint32_t tl_nz = 0, tl_n = 0;
		const uint32_t *px = (const uint32_t *)op2_fb_instance->fPixels;
		uint64_t total = (uint64_t)op2_fb_instance->fWidth *
		    (uint64_t)op2_fb_instance->fHeight;
		for (uint64_t i = 0; i < total && tl_n < 2000; i += 997) {
			if ((px[i] & 0x00FFFFFFu) != 0) {
				tl_nz++;
			}
			tl_n++;
		}
		/*
		 * panel_nz samples fPixels, but fPixels is only meaningful if the
		 * pipe actually scans it out. With op2fb_scanout=1 the pipe may be
		 * pointed straight at the presented surface instead (direct_phys),
		 * in which case panel_nz reads a stale shadow buffer and a black
		 * reading says nothing about what the user sees. B103 had
		 * nz(surface)=456 alongside panel_nz=4, so print the three
		 * addresses together and let the next run settle it.
		 */
		uint32_t tl_active = (op2_fb_instance->fActivePipe != NULL) ?
		    op2_fb_instance->fActivePipe[0x14 / 4] : 0;
		/*
		 * b477: panel_nz is printed WITH its denominator.
		 *
		 * The loop above stops at whichever comes first -- the 2000-sample
		 * cap or the end of the buffer -- and on a 480x854 panel stepping
		 * by 997 the buffer runs out after 412 samples, so the cap never
		 * binds and `panel_nz=410` means 410 of 412, i.e. 99.5% of the
		 * panel is non-black, not the 20% it looks like against a cap of
		 * 2000. A count whose denominator lives in another file is a
		 * count that gets misread, so print both.
		 */
		IOLog("OP2 FB TL min%llu: presents=%llu kicks=%llu shown=%u "
		    "panel_nz=%u/%u surface_nz=%u/%u active=0x%08x direct=0x%llx "
		    "fphys=0x%llx off=%d\n",
		    count / 3600, op2_fb_present_count, op2_fb_kick_count,
		    op2_fb_last_shown, tl_nz, tl_n, op2_fb_last_nz,
		    op2_fb_last_nz_total, tl_active,
		    op2_fb_last_direct_phys, op2_fb_instance->fPhys,
		    (int)op2_fb_instance->fPowerOff);
		/*
		 * Copy-path verdict. surf= is the presented surface geometry and
		 * len= its memory length, so a bounds rejection is visible as
		 * off + (h-1)*bpr + w*4 > len without needing another boot.
		 */
		IOLog("OP2 FB CP: copy=%llu skip_src=%llu skip_bounds=%llu "
		    "surf=%ux%u bpr=%u off=0x%llx len=0x%llx dst_nz=%u\n",
		    op2_fb_n_copy, op2_fb_n_skip_src, op2_fb_n_skip_bounds,
		    op2_fb_dbg_w, op2_fb_dbg_h, op2_fb_dbg_bpr,
		    op2_fb_dbg_off, op2_fb_dbg_len, op2_fb_dbg_dst_nz);
		/*
		 * Swap-path census, printed here because it has to survive the
		 * ring (see the comment on op2_fb_begin_count).
		 *
		 * swap  = swap() ran          -> SwapEnd accepted AND presented
		 * begin = SwapBegin calls     -> what userland asked for
		 * bad   = SwapEnd rejected    -> descriptor != NULL, or < 0x278
		 * desc  = of bad, descriptor  -> the guard that rejects a memory
		 *                                descriptor instead of a struct
		 * wait  = SwapWait calls      -> proves userland still runs its
		 *                                frame loop even if it stops swapping
		 * nsent/nskip = vsync callbacks posted vs dropped (no port/fFunc)
		 */
		IOLog("OP2 FB SW: swap=%llu begin=%llu end_ok=%llu bad=%llu desc=%llu "
		    "wait=%llu wait_to=%llu nsent=%llu nskip=%llu sid=%u eid=%u cid=%u "
		    "target=%u shown=%u\n",
		    op2_fb_swap_count, op2_fb_begin_count, op2_fb_end_ok,
		    op2_fb_end_bad, op2_fb_end_desc,
		    op2_fb_swapwait_waits, op2_fb_swapwait_timeouts,
		    op2_fb_notify_sent, op2_fb_notify_skip,
		    op2_fb_instance ? op2_fb_instance->fSwapID : 0,
		    op2_fb_instance ? op2_fb_instance->fLastSwapEndID : 0,
		    op2_fb_instance ? op2_fb_instance->fCompletedSwapID : 0,
		    op2_fb_last_target, op2_fb_last_shown_id);
		/*
		 * The swap record itself. Three boots have now guessed at this
		 * layout from the outside (0x40 swapID, 0x44+4*l surface,
		 * 0xc8 mask) and the guesses are what `presents=2` keeps
		 * contradicting, so print the bytes instead of reasoning about
		 * them. 0x40/0x44/0x48/0x4c/0x50 are the documented fields;
		 * 0xc8/0x104 the two mask candidates.
		 */
		{
			const uint32_t *r = (const uint32_t *)op2_fb_last_rec;
			IOLog("OP2 FB REC: 40=%u 44=%u 48=%u 4c=%u 50=%u c8=0x%x 104=0x%x "
			    "| w0=%08x w1=%08x w2=%08x\n",
			    r[0x40 / 4], r[0x44 / 4], r[0x48 / 4], r[0x4c / 4],
			    r[0x50 / 4], r[0xc8 / 4], r[0x104 / 4],
			    r[0], r[1], r[2]);
		}
		IOLog("OP2 FB SRC: src_nz_at_copy=%u (cap 200) dst_nz=%u panel_nz=%u "
		    "surface_nz=%u\n", op2_fb_dbg_src_nz, op2_fb_dbg_dst_nz, tl_nz,
		    op2_fb_last_nz);
		/*
		 * b477: the surface census, once a minute for the whole boot.
		 *
		 * b476 ran its census four times inside the first forty seconds
		 * and found one surface -- the boot logo -- because that is what
		 * exists at forty seconds. The home screen arrives around minute
		 * five, by which time the samples were spent. A measurement
		 * window shorter than the event it waits for cannot report the
		 * event.
		 *
		 * The question this boot answers: does a SECOND surface with
		 * content exist under the home screen? A surface with nz over
		 * ~1000 that is not the presented one is a wallpaper that
		 * exists and is never composed -- a display-driver job. Only the
		 * presented surface having content means SpringBoard is not
		 * drawing a wallpaper at all, and the lever is elsewhere.
		 */
		op2_fb_census();
		/*
		 * Every other minute, photograph the panel as ASCII. The census
		 * says what is in memory; this says what is on the glass, and
		 * the two disagreeing is itself the finding -- a surface with
		 * thousands of nonzero pixels and a blank photo is the copy
		 * path, not the content.
		 */
		if ((op2_fb_census_n % 2) == 0) {
			op2_fb_ascii_panel("min");
		}
		/*
		 * Panel geometry. Three boots went by without a single log line
		 * saying how big the scanout buffer actually is, which is why
		 * "is the destination 480x854 or 1242x2208" kept being guessed
		 * from a comment. Print it.
		 */
		IOLog("OP2 FB GEO: panel=%ux%u stride=%u phys=0x%llx surface=%u "
		    "(%ux%u) dbl=%d clientui=%d rot180=%d\n",
		    op2_fb_instance ? op2_fb_instance->fWidth : 0,
		    op2_fb_instance ? op2_fb_instance->fHeight : 0,
		    op2_fb_instance ? op2_fb_instance->fRowBytes : 0,
		    op2_fb_instance ? op2_fb_instance->fPhys : 0,
		    op2_fb_instance && op2_fb_instance->fSurface ?
		    op2_fb_instance->fSurface->id : 0,
		    op2_fb_instance && op2_fb_instance->fSurface ?
		    op2_fb_instance->fSurface->width : 0,
		    op2_fb_instance && op2_fb_instance->fSurface ?
		    op2_fb_instance->fSurface->height : 0,
		    op2_fb_instance ? (int)op2_fb_instance->fDoubleBuffer : 0,
		    op2_fb_instance ? (int)op2_fb_instance->fClientUI : 0,
		    op2_fb_instance ? (int)op2_fb_instance->fRotate180 : 0);
		/*
		 * Effective CPU clock. The only existing print of this is the
		 * one-shot at start() (line ~813), which the ring always eats.
		 *
		 * This matters because on MSM8916 the entire clock/RPM block --
		 * including op2_cpu_boost(), the 768 -> 1536 MHz bring-up -- is
		 * compiled out (see the comment at that #if). There is no 8916
		 * PLL/APC0 equivalent in this port, so the A53s run at whatever
		 * clock LK left them at. CoreAnimation composites on the CPU
		 * here (no accelerator is published at metal=0), so if that
		 * clock is low, a 1242x2208 composite is slow enough that a
		 * 240 s capture would show no new frame at all.
		 *
		 * Measured once per TL tick: it spins 10 ms with interrupts off.
		 */
		{
			uint32_t mhz = op2_measure_cpu_mhz();
			IOLog("OP2 FB CLK: cpu=%u MHz (no 8916 boost compiled in)\n",
			    mhz);
		}
	}

	/* Animate authentic Apple boot progress bar smoothly until real userland UI takes over */
	if (!fb->fUserlandTookOver && fb->fPixels != 0) {
		/* MSM8994 counter runs at 19.2 MHz (19200 ticks per ms) */
		uint64_t elapsed_ticks = now - fb->fBootStartMachTime;
		uint32_t elapsed_ms = (uint32_t)(elapsed_ticks / 19200);
		uint32_t target_pct = 0;
		if (elapsed_ms < 3000) {
			target_pct = (elapsed_ms * 35) / 3000;
		} else if (elapsed_ms < 8000) {
			target_pct = 35 + ((elapsed_ms - 3000) * 35) / 5000;
		} else if (elapsed_ms < 15000) {
			target_pct = 70 + ((elapsed_ms - 8000) * 25) / 7000;
		} else if (elapsed_ms < 20000) {
			target_pct = 95 + ((elapsed_ms - 15000) * 5) / 5000;
		} else {
			target_pct = 100;
		}

		if (target_pct > fb->fLastProgressPct) {
			fb->fLastProgressPct = target_pct;
			fb->drawProgressBar(target_pct);
		}
	}

	/*
	 * b587 -- M3: ONE GPU DRAW INTO THE SURFACE THE PIPE IS READING.
	 *
	 * Everything F5 proved was proved on a helper surface, so the driver
	 * could be completely correct and the panel still blank -- and it is
	 * (nz ~212 of 43,056). This is the first draw in this port aimed at the
	 * surface the display actually scans out, and it is the same
	 * drawSurface() the sweep calls: the ONLY variable is the surface id.
	 *
	 * One shot, on a boot flag, after the progress bar has finished with
	 * the surface. The result line carries `changed`, because a draw that
	 * reports the right colour but wrote nothing is the b514 failure.
	 * (b592: "one shot" is now OP2_FB_GPU_REPS shots of the same draw --
	 * see the macro's comment. Everything below describes one rep.)
	 *
	 * b588 -- AND THE SURFACE IS SAMPLED EITHER SIDE OF THE DRAW. b587's
	 * boot died at vsync 1811, one tick after its draw, so the `no swap`
	 * readout at count % 600 never arrived and the capture had no panel
	 * number at all. `nz` is the same measure the readout uses, taken here
	 * from the same surface, so the delta is attributable whether or not
	 * the boot survives to 2400. The sampler strides 8 in x and y: a 64x64
	 * box at (0,0) is 64 of this surface's 6,420 samples.
	 *
	 * b589 -- AND THE TARGET IS THE SURFACE THE COMPOSITOR SHOWS, NOT THE
	 * PANEL BUFFER. b588 measured why the panel never moved: `present()`
	 * COPIES surface 2 -- the client's 1242x2208 render surface at
	 * 0x95f54000 -- over 0x83200000 on every present (`FB CP: copy=4 …
	 * dst_nz=1`), and `direct=0x95f54000` is the flip this driver does not
	 * make. So a draw into the panel buffer is erased before the panel can
	 * see it. This boot aims at `op2_fb_last_shown_id`, waits for a present
	 * to have happened so the id is real, and draws a BAND rather than a
	 * 64x64 box -- 4,096 px of a 2,743,296-px surface is 0.15%, which is
	 * under one pixel of the panel after the 1242->480 downsampler, so the
	 * box could never have been visible even in the right surface.
	 *
	 * b590 -- AND THE BAND'S EXTENT IS MEASURED, NOT INFERRED. b589 read
	 * `nz 212 -> 308`, i.e. +96 samples, and no colour in that number can
	 * say whether the band is 32 px of cyan or 1242 px of black. So the
	 * rectangle is filled with a sentinel before the draw and classified
	 * after it (see op2_fb_band_probe). Nothing about the draw changes on
	 * this boot: same stream, same program, same geometry, same target.
	 *
	 * The prefill is NOT drawSurface()'s: that one is gated on
	 * `gOP2FsArm` and writes 0xa5a5a5a5 to nothing at all on arm 0
	 * (`fillW = !gOP2FsArm ? 0U : …`), which is why b589's `changed
	 * 0/4096` was a statement about the client's own pixels and not about
	 * the draw. Here the sentinel is written by this block, once, on the
	 * path that also makes the draw.
	 */
	/*
	 * b657 -- THE b656 DEFERRAL IS REVERTED. It was built to make the
	 * client's quad the boot's first draw, and b656 measured that it cannot
	 * be: the quad reported `seq 242->244`, because the client does not
	 * submit until ~240 draws into the boot. The deferral therefore bought
	 * nothing, and it moved the quad from draw 9 to draw 242, which changed
	 * its geometry as a side effect (a zero-geometry early quad became a
	 * real 1242x2208 one). b657 is a different experiment -- the band's own
	 * program selection -- so the ordering goes back to the baseline and the
	 * only variable that moves is gOP2BandDeclared.
	 */
	if (op2_fb_gputest_at != 0 && op2_fb_gputest_n < OP2_FB_GPU_REPS &&
	    fb->fSurface != NULL && op2_fb_last_shown_id != 0 &&
	    count >= (uint64_t)op2_fb_gputest_at +
	    (uint64_t)op2_fb_gputest_n * (uint64_t)OP2_FB_GPU_PERIOD) {
		OP2Surface *tgt = op2_surface_copy(op2_fb_last_shown_id);
		uint32_t nzBefore = 0, nzAfter = 0, nzTotal = 0;
		uint32_t sw = 0, sh = 0, bw = 0, bh = 0;
		int wrote;

		/*
		 * b592: the count is bumped BEFORE the work, not after. A rep that
		 * refuses (no surface, no service) must consume its slot, or the
		 * gate re-fires on the very next tick and a refusal becomes a
		 * 15 Hz loop -- the b560 shape, a flag that never advances.
		 */
		op2_fb_gputest_n++;
		IOLog("OP2 FB: b592 rep %u of %u at vsync %u tick %llu -- the same "
		    "draw, repeated so a capture that starts late still sees one; "
		    "the two counters are printed together so their ratio can be "
		    "read instead of assumed\n",
		    (unsigned)op2_fb_gputest_n, (unsigned)OP2_FB_GPU_REPS,
		    (unsigned)count,
		    (unsigned long long)op2_timer_tick_count);
		if (tgt != NULL) {
			sw = tgt->width;
			sh = tgt->height;
			bw = sw;
			bh = (OP2_FB_BAND_ROWS < sh) ?
			    OP2_FB_BAND_ROWS : sh;
			nzBefore = op2_fb_sample_nz(tgt, 0x7fffffffu);
			nzTotal  = op2_fb_sample_total(tgt);
			IOLog("OP2 FB: b590 before: surface %u %ux%u bpr %u nz "
			    "%u/%u content x %u..%u y %u..%u\n",
			    (unsigned)op2_fb_last_shown_id, sw, sh,
			    (unsigned)tgt->bytesPerRow, nzBefore, nzTotal,
			    (unsigned)op2_fb_samp_x0,
			    (unsigned)op2_fb_samp_x1,
			    (unsigned)op2_fb_samp_y0,
			    (unsigned)op2_fb_samp_y1);
			op2_fb_band_fill(tgt, sw, bh, OP2_FB_BAND_SENT);
		}
		op2_fb_band_w = bw;
		op2_fb_band_h = bh;
		op2_fb_band_id = op2_fb_last_shown_id;
		wrote = op2_gpu8916_draw_band(op2_fb_last_shown_id, 64, bw, bh,
		    0U, 0U, 0U, 0U);
		/*
		 * b663 -- THE RE-INIT PROBE, ONE-SHOT, AFTER A DRAW HAS RETIRED.
		 *
		 * Placed here and not inside drawPrepare() for the reason b658/b659
		 * measured: a ring reset in front of a stream that is about to be
		 * built wedges that submission. Here the draw above has completed
		 * (`fences 4/4`), the ring is empty and the CP is idle -- which is
		 * the context b533's wrap-path reprogram works in.
		 *
		 * It collapses and restores the oxili power domain and forces the
		 * page to fo3, so the NEXT draw's `first` dword names the program
		 * that actually executed after the re-init.
		 *
		 * b670 -- OFF BY DEFAULT, BECAUSE IT HAS BEEN PAID FOR.
		 *
		 * b663 asked whether a re-init reloads the SP's program and b664
		 * proved the collapse is a REAL reset (state cleared, block back
		 * writable), so the answer is recorded: it does not. Leaving the
		 * probe in every boot now costs something measurable -- b669 put
		 * all three client-quad attempts within 128 lines of this call and
		 * every one wedged (`fences 0/4`, `rbbm busy HI`, CP_WAIT_FOR_IDLE),
		 * while the same control draw retires 4/4 everywhere else in the
		 * boot. The first draw after a domain reset is the casualty.
		 *
		 * So it runs only when asked: `op2reinit=1`. A diagnostic that has
		 * answered its question should not keep taking a payment out of
		 * every boot, and deleting it would throw away the ability to ask
		 * again on a later build.
		 */
		{
			static int reinitAsked = -1;
			if (reinitAsked < 0) {
				uint32_t rq = 0;
				PE_parse_boot_argn("op2reinit", &rq, sizeof(rq));
				reinitAsked = (rq != 0) ? 1 : 0;
			}
			if (reinitAsked != 0) {
				(void)op2_gpu8916_reinit_probe();
			}
		}
		/*
		 * b597 -- THE SECOND LAYER. Same target, same x, same width, HALF
		 * the height. It is drawn second, so it lands on top of the first
		 * layer's upper half, and the two are told apart by what they
		 * RENDER rather than where they sit -- which is the only way this
		 * geometry can express two layers (the vertex page has no y
		 * offset).
		 *
		 * `OP2_FB_LAYER_B_ROWS` is half of the band on purpose: the probe's
		 * rectangle is the whole `bh`, so a half-covered top gives a split
		 * that is exactly 1:1 and can be read off two buckets.
		 *
		 * b599 -- THE TAG IS THE VARIABLE. b597 asked for a different page
		 * here and b598 showed the page cannot reach the colour; the tag can,
		 * because `c0.z` is the red channel. Layer A above passes tag 0 (the
		 * sweep's own tag, unchanged from b596) and is therefore its own
		 * control in the same boot: if the probe still reads 635,904 of
		 * `ours`, the override never took, and if it reads 317,952 of
		 * `ours` plus 317,952 of `other ffffffff`, the second layer is
		 * white and the split is the measurement.
		 */
		if (OP2_FB_LAYER_B_ROWS != 0U) {
			uint32_t bhB = (OP2_FB_LAYER_B_ROWS < bh) ?
			    OP2_FB_LAYER_B_ROWS : bh;

			/*
			 * b598 -- THE SENTINEL GOES BETWEEN THE LAYERS, NOT ONLY
			 * BEFORE THE FIRST ONE.
			 *
			 * b597 could not read its own result: layer B reported
			 * `changed 0/4096`, and that is produced both by a page
			 * that renders the same cyan layer A had already put
			 * there and by a draw that wrote nothing at all. The
			 * fill was before layer A, so by the time B ran its
			 * rectangle was already the colour B might produce --
			 * an instrument built to notice a colour that is NOT
			 * there cannot notice a draw that reproduces the colour
			 * that IS.
			 *
			 * Re-filling B's rectangle with the sentinel makes the
			 * two worlds distinguishable with the buckets that
			 * already exist:
			 *   wrote its tag   -> `other` covers the rectangle,
			 *                      `untouched 0`
			 *   wrote nothing   -> `untouched` covers it,
			 *                      `other` stops at row 255
			 * Nothing about either draw changes; only the order of
			 * the fill, and the probe's numbers then say which.
			 */
			if (tgt != NULL) {
				op2_fb_band_fill(tgt, sw, bhB, OP2_FB_BAND_SENT);
			}
			(void)op2_gpu8916_draw_band(op2_fb_last_shown_id, 64,
			    bw, bhB, OP2_FB_LAYER_B_TAG,
			    OP2_FB_LAYER_B_ALPHA, OP2_FB_LAYER_B_CLIP,
			    OP2_FB_LAYER_B_VAR);
		}
		if (tgt != NULL) {
			nzAfter = op2_fb_sample_nz(tgt, 0x7fffffffu);
			IOLog("OP2 FB: b590 after: nz %u/%u content x %u..%u "
			    "y %u..%u\n", nzAfter, nzTotal,
			    (unsigned)op2_fb_samp_x0,
			    (unsigned)op2_fb_samp_x1,
			    (unsigned)op2_fb_samp_y0,
			    (unsigned)op2_fb_samp_y1);
			op2_fb_band_probe(tgt, sw, bh, OP2_FB_BAND_SENT);
			tgt->release();
		}
		op2_fb_band_nz0 = nzBefore;
		op2_fb_band_nz1 = nzAfter;
		op2_fb_band_tot = nzTotal;
		IOLog("OP2 FB: b590 M3 band into the COMPOSITOR's surface %u at "
		    "vsync %u -> %d dword(s); the band is %ux%u of a %ux%u "
		    "surface, and `present()` copies that surface over the "
		    "panel buffer\n",
		    (unsigned)op2_fb_last_shown_id, (unsigned)count, wrote,
		    (unsigned)bw, (unsigned)bh, sw, sh);
		IOLog("OP2 FB: b590 M3 source nz %u -> %u of %u (delta %d) on "
		    "surface %u -- this is the surface the compositor reads, so "
		    "panel_nz must follow within one present\n",
		    nzBefore, nzAfter, nzTotal,
		    (int)nzAfter - (int)nzBefore,
		    (unsigned)op2_fb_last_shown_id);
	}

	/*
	 * b652 -- THE CLIENT'S QUAD, DRAWN ONCE, AFTER THE BAND'S REPS ARE DONE.
	 *
	 * Placed here rather than at submit time because b651 measured that the
	 * submit precedes the first present by 3952 log lines, and rather than
	 * beside the band's draws because a full-screen quad drawn in the same
	 * rep would cover the band's sentinel rectangle and change what
	 * `op2_fb_band_probe` classifies -- b590's 40 readings would then be
	 * readings of this draw.
	 *
	 * Two numbers, and they answer different questions:
	 *
	 *   `changed` from drawSurface()  is over a 64x64 window (box is capped
	 *                                 at A306_DRAW_BOX_MAX), so it says
	 *                                 "fragments were produced"
	 *   the nz delta over the WHOLE   is the EXTENT witness: a quad covering
	 *   surface, sampled at stride 8  1242x2208 must move nearly every
	 *                                 sample, and a 64x64 corner must not
	 *
	 * `op2_fb_band_fill` covers the top 64 rows at the surface's own pitch,
	 * which is exactly the window drawSurface() compares, so `changed` is a
	 * count of dwords THIS submission wrote and nothing else (b515's rule).
	 */
	if (op2_fb_gputest_at != 0 &&
	    op2_fb_gputest_n >= OP2_FB_CLIENT_QUAD_AFTER &&
	    op2_fb_client_quad_n == 0 && op2_fb_last_shown_id != 0 &&
	    fb->fSurface != NULL) {
		OP2Surface *ctgt = op2_surface_copy(op2_fb_last_shown_id);

		/*
		 * b655 -- THE ONE-SHOT IS ARMED ON A LATCH, NOT ON A PRESENT.
		 *
		 * b654 spent its whole boot here. The guard above was satisfied
		 * by a present that arrived 3,046 lines BEFORE the client's
		 * submit, so `op2_gpu8916_client_quad_draw()` refused on an
		 * empty latch -- correctly -- and this line marked the one-shot
		 * done anyway. The draw had one chance and the chance was
		 * spent on nothing. The witness printed `nz 0 -> 0`, which
		 * reads exactly like "the quad wrote nothing", and no
		 * `b652 CLIENT QUAD ->` line exists anywhere in that capture.
		 *
		 * So the flag is set from the DRAW's own return value, and a
		 * present with no geometry leaves it at 0 for the next one.
		 * The `not armed` line is not decoration: without it the
		 * absence of the draw would be indistinguishable from the
		 * draw never having been asked for, which is the defect this
		 * whole block is being repaired for.
		 */
		if (ctgt != NULL && op2_gpu8916_client_quad_pending() == 0U) {
			if (op2_fb_client_quad_wait == 0) {
				op2_fb_client_quad_wait = 1;
				IOLog("OP2 FB: b655 client quad NOT ARMED at "
				    "this present -- no client geometry has "
				    "arrived yet, so nothing is drawn and the "
				    "one-shot stays armed. This is the b654 "
				    "case, recorded instead of swallowed; the "
				    "draw will be taken at the first present "
				    "after the client submits\n");
			}
			ctgt->release();
			ctgt = NULL;
		}
		if (ctgt != NULL) {
			uint32_t cw = ctgt->width;
			uint32_t ch = ctgt->height;
			uint32_t nz0, nz1, ctot, drew;

			/*
			 * b653 -- BLANK THE WHOLE SURFACE, NOT THE TOP 64 ROWS.
			 *
			 * b652 filled 64 rows with 0xa5a5a5a5 and read `nz` before
			 * and after. That instrument cannot work: `nz` counts
			 * NONZERO samples and the sentinel is nonzero, so on a
			 * surface that is already full (43056/43056) the reading
			 * is saturated and the delta is 0 whether the draw
			 * covered the screen or wrote nothing at all. b652
			 * reported `delta 0` and it meant nothing.
			 *
			 * Zero is a value this draw cannot produce: its program
			 * writes 0xff800000. So filling with 0 makes `nz` after
			 * the draw a count of exactly the samples the quad wrote
			 * -- full screen ~43056, a 64x64 corner at most 64. The
			 * two worlds are then distinguishable by one number, which
			 * is the only reason to take the reading.
			 *
			 * It costs one 11 MB fill and it blanks the panel for the
			 * length of one present, which is why it is a one-shot on
			 * a measurement boot and not part of any normal path.
			 */
			/*
			 * The ORDER is the instrument: fill first, THEN sample.
			 * b652 sampled before the fill, so its `before` was the
			 * saturated pre-existing surface and the delta carried no
			 * information about the draw even in principle. Sampling
			 * after the fill makes nz0 a positive control (it must
			 * read ~0, which proves the fill landed) and nz1 the
			 * count of samples the quad wrote.
			 */
			ctot = op2_fb_sample_total(ctgt);
			op2_fb_band_fill(ctgt, cw, ch, 0U);
			nz0 = op2_fb_sample_nz(ctgt, 0x7fffffffu);
			drew = op2_gpu8916_client_quad_draw(op2_fb_last_shown_id)
			    ? 1U : 0U;
			nz1 = op2_fb_sample_nz(ctgt, 0x7fffffffu);
			/*
			 * b655 -- THE FLAG FOLLOWS THE DRAW, NOT THE PRESENT.
			 * If the draw refused, the latch is still armed and
			 * the next present gets the chance this one did not
			 * take. b654 set this unconditionally and lost the
			 * only draw the boot had.
			 */
			if (drew != 0U) {
				op2_fb_client_quad_n = 1;
			}
			IOLog("OP2 FB: b653 client quad into surface %u "
			    "(%ux%u bpr %u) -- extent witness nz %u -> %u of "
			    "%u (delta %d) after a ZERO fill, drew %u; nz0 "
			    "must read near 0 (that is the fill's own "
			    "control) and nz1 is the area the quad wrote. "
			    "The panel should be red over the same area\n",
			    (unsigned)op2_fb_last_shown_id, cw, ch,
			    (unsigned)ctgt->bytesPerRow, nz0, nz1, ctot,
			    (int)nz1 - (int)nz0, (unsigned)drew);
			ctgt->release();
		}
	}

	IOLockLock(fb->fLock);
	for (unsigned int i = 0; i < fb->fClients->getCount(); i++) {
		IOMobileFramebufferUserClient *client =
		    (IOMobileFramebufferUserClient *)fb->fClients->getObject(i);
		client->notify(OP2_FB_NOTIFY_VSYNC, values, 6);
	}
	bool flush = fb->fDirty && (count % fb->fFlushTicks) == 0;
	IOLockUnlock(fb->fLock);
	sender->setTimeoutUS(OP2_FB_VSYNC_US);
	if (flush) {
		fb->presentPending();   /* safety net; SwapEnd normally presents at once */
	}

	/*
	 * b476: nobody is swapping, so nothing is presenting.
	 *
	 * Every 10 s, if no swap has arrived for 5 s, run the client-surface scan
	 * and present what it finds. The 5 s floor is well clear of a real frame
	 * interval at any rate this device can run, so a swap in progress is never
	 * pre-empted; and the flush above already returns early when fDirty is
	 * clear, which is the same condition.
	 */
	if (fb->fClientUI && (count % 600) == 0 && !flush) {
		uint64_t idle = now - op2_fb_last_swap_abs;
		if (op2_fb_last_swap_abs != 0 && idle > (5ULL * 19200000ULL)) {
			fb->presentClientScan(idle);
		}
	}

	/*
	 * b662 -- THE CPU PAINTS LAST, SO THE PANEL IS THE CPU'S ANSWER.
	 *
	 * Deliberately the final write in this callback: the GPU band block above
	 * has already drawn, and presentClientScan() above has already copied, so
	 * whatever lands here is what the pipe scans out until the next vsync.
	 * A red panel after this boot means the GPU is still the last writer (and
	 * the paint did not reach the panel); eight colour bars mean the CPU owns
	 * the display.
	 *
	 * Rows 0..511 only, i.e. the top quarter of the 2208-row panel: enough to
	 * be unmistakable, and 2.5 MB per present rather than the whole surface.
	 * Gated on the panel being up (op2_fb_last_shown_id != 0) for the same
	 * reason the band gate is -- before a surface has been shown there is no
	 * panel to paint.
	 */
	if (fb->fSurface != NULL && op2_fb_last_shown_id != 0) {
		if (op2_fb_cpu_bars(fb->fSurface, 512U)) {
			op2_fb_bars_drawn++;
			if (op2_fb_bars_drawn == 1U || (op2_fb_bars_drawn % 600U) == 0U) {
				IOLog("OP2 FB: b662 CPU BARS painted %llu time(s) "
				    "-- 8 columns x rows 0..511 of %ux%u at bpr "
				    "%u, in %s. A RED panel means the GPU is "
				    "still the last writer; EIGHT BARS means the "
				    "CPU owns the display\n",
				    op2_fb_bars_drawn, fb->fWidth, fb->fHeight,
				    fb->fRowBytes,
				    fb->fPhys != 0 ? "scanout" : "HEAP (not "
				    "displayed)");
			}
		}
	}
}

/* Minimum spacing between DSI kicks: a command-mode transfer must finish
 * before the next START, or the START is lost and the panel keeps a stale
 * frame. 15.6 ms at 19.2 MHz. Frames are deferred, never dropped. */
#define OP2_FB_MIN_KICK_TICKS 300000ULL

static uint64_t op2_fb_perf_n, op2_fb_perf_sum_us, op2_fb_perf_max_us;
/* op2_fb_perf_swapwait_* and op2_fb_perf_* now live with the B179 instrument
 * block above, so the timeline timer can read them without a forward
 * declaration. */
static bool op2_fb_hwscale_active = false;  /* VIG scaler currently programmed (must be cleared for copy path) */
static uint64_t op2_fb_hwscale_count = 0;
static void op2_fb_thumb(OP2Surface *s, uint64_t pc);

void
AppleCLCD::presentNowFired(OSObject *owner, __unused IOTimerEventSource *sender)
{
	((AppleCLCD *)owner)->presentPending();
}

/* Workloop context only (vsync timer or present-now timer). */
void
AppleCLCD::presentPending(void)
{
	uint64_t now = mach_absolute_time();
	bool early = false;
	if (op2_fb_last_kick != 0 && (now - op2_fb_last_kick) < OP2_FB_MIN_KICK_TICKS) {
		uint64_t wait_ticks = OP2_FB_MIN_KICK_TICKS - (now - op2_fb_last_kick);
		op2_fb_perf_deferred++;
		if (fPresentNow != NULL) {
			fPresentNow->setTimeoutUS((uint32_t)(wait_ticks * 10 / 192) + 50);
		}
		/* Too soon to kick, but copy the frame now (into the back buffer,
		 * which the panel is not reading) so the client can reuse its
		 * buffer; a deferred copy read it mid-render: the flashes. */
		if (!fDoubleBuffer) {
			return;
		}
		early = true;
	} else if (fFlipPending) {
		IOLockLock(fLock);
		bool dirty = fDirty;
		IOLockUnlock(fLock);
		if (!dirty) {
			flipAndKick();
			return;
		}
		/* A newer frame is waiting: it overwrites the back buffer and is
		 * kicked straight away below. */
		fFlipPending = false;
	}

	uint8_t *rec = NULL;
	IOLockLock(fLock);
	if (fDirty) {
		rec = (uint8_t *)IOMallocData(OP2_FB_SWAP_REC_SIZE);
		if (rec != NULL) {
			memcpy(rec, fPending, OP2_FB_SWAP_REC_SIZE);
			fDirty = false;
		}
	}
	IOLockUnlock(fLock);
	if (rec == NULL) {
		return;
	}

	uint32_t swapID = 0;
	memcpy(&swapID, rec + 0x40, 4);
	uint64_t t0 = mach_absolute_time();
	fEarlyCopy = early;
	fEarlyRejected = false;
	present(rec);
	fEarlyCopy = false;
	uint64_t us = ((mach_absolute_time() - t0) * 10) / 192;
	if (early && fEarlyRejected) {
		/* Not a back-buffer frame: put it back for the timer to present. */
		IOLockLock(fLock);
		if (!fDirty) {
			memcpy(fPending, rec, OP2_FB_SWAP_REC_SIZE);
			fDirty = true;
		}
		IOLockUnlock(fLock);
		IOFreeData(rec, OP2_FB_SWAP_REC_SIZE);
		return;
	}
	if (early) {
		op2_fb_perf_early++;
	}
	IOFreeData(rec, OP2_FB_SWAP_REC_SIZE);

	IOLockLock(fLock);
	if ((int32_t)(swapID - fCompletedSwapID) > 0) {
		fCompletedSwapID = swapID;
	}
	IOLockWakeup(fLock, &fCompletedSwapID, false);
	IOLockUnlock(fLock);

	op2_fb_perf_n++;
	op2_fb_perf_sum_us += us;
	if (us > op2_fb_perf_max_us) {
		op2_fb_perf_max_us = us;
	}
	if ((op2_fb_perf_n % 600) == 0) {
		IOLog("OP2 FB PERF: presents=%llu avg=%lluus max=%lluus deferred=%llu early=%llu swapwait waits=%llu timeouts=%llu dbl=%d\n",
		    op2_fb_perf_n, op2_fb_perf_sum_us / 600, op2_fb_perf_max_us,
		    op2_fb_perf_deferred, op2_fb_perf_early, op2_fb_swapwait_waits, op2_fb_swapwait_timeouts,
		    (int)fDoubleBuffer);
		op2_fb_perf_sum_us = 0;
		op2_fb_perf_max_us = 0;
	}
}

void
AppleCLCD::addClient(IOMobileFramebufferUserClient *client)
{
	IOLockLock(fLock);
	fClients->setObject(client);
	IOLockUnlock(fLock);
}

void
AppleCLCD::removeClient(IOMobileFramebufferUserClient *client)
{
	IOLockLock(fLock);
	unsigned int i = fClients->getNextIndexOfObject(client, 0);
	if (i != (unsigned int)-1) {
		fClients->removeObject(i);
	}
	IOLockUnlock(fLock);
}

static uint32_t
get32(const uint8_t *p, uint32_t off)
{
	uint32_t v;
	memcpy(&v, p + off, 4);
	return v;
}

/*
 * Content extent of the most recent op2_fb_sample_nz() call.
 *
 * nz alone cannot tell the ProgressUI boot splash apart from a real lock
 * screen. Measured: our splash logo (apple_logo_alpha at its raw 194x237,
 * centred) samples nz~456, and OP2's genuine iOS 12 lock screen samples
 * nz~618 on a black wallpaper (docs/milestone-19-lockscreen-homescreen-
 * verified.md:84). Those two ranges overlap, so any threshold that rejects
 * the logo also rejects the lock screen.
 *
 * What does separate them is where the content sits: the splash is one small
 * blob in the vertical middle (bbox x 524..717 y 929..1165 of 1242x2208,
 * i.e. 16% of the width), while a lock screen's clock and date span the
 * upper area at most of the width. Tracking the extent costs nothing -- the
 * sampler already visits these pixels.
 *
 * b588 -- the four variables are DEFINED near the top of this file, next to
 * the other things vsyncFired() reads, and forward-declared here by that
 * definition rather than repeated: a second `static uint32_t op2_fb_samp_x0;`
 * at file scope is a redefinition, not a redeclaration.
 */

static uint32_t
op2_fb_sample_nz(OP2Surface *s, uint32_t cap)
{
	uint32_t nz = 0;
	op2_fb_samp_x0 = 0xffffffffu; op2_fb_samp_x1 = 0;
	op2_fb_samp_y0 = 0xffffffffu; op2_fb_samp_y1 = 0;
	if (s == NULL) {
		return 0;
	}
	uintptr_t psrc = s->kernelAddress();
	uint32_t pbpe = s->bytesPerElement ? s->bytesPerElement : 4;
	if (psrc == 0 || pbpe != 4 || s->memory == NULL ||
	    s->width == 0 || s->height == 0 ||
	    (uint64_t)s->bytesPerRow < (uint64_t)s->width * 4 ||
	    (uint64_t)s->offset + (uint64_t)s->height * s->bytesPerRow > s->memory->getLength()) {
		return 0;
	}
	for (uint32_t y = 0; y < s->height && nz <= cap; y += 8) {
		const uint32_t *row = (const uint32_t *)(psrc + s->offset +
		    (uint64_t)y * s->bytesPerRow);
		for (uint32_t x = 0; x < s->width; x += 8) {
			if ((row[x] & 0x00ffffff) == 0) {
				continue;
			}
			if (++nz > cap) {
				break;
			}
			if (x < op2_fb_samp_x0) op2_fb_samp_x0 = x;
			if (x > op2_fb_samp_x1) op2_fb_samp_x1 = x;
			if (y < op2_fb_samp_y0) op2_fb_samp_y0 = y;
			if (y > op2_fb_samp_y1) op2_fb_samp_y1 = y;
		}
	}
	return nz;
}

/*
 * How many pixels op2_fb_sample_nz() visits for this surface -- the
 * denominator of every nz reading.
 *
 * A count without its denominator is a count that gets misread, and both of
 * this project's nz numbers were. `nz~5001` on a 1242x2208 surface was the
 * CAP (5000) plus one, i.e. "at least 11.6%", not 5,001 pixels of content; and
 * `panel_nz=410` looked like 20% of a 2,000-sample cap until the stride was
 * recomputed and it turned out to be 410 of 412 -- 99.5%. The two errors point
 * in opposite directions, which is why the fraction, not the count, is what
 * the log now prints.
 */
static uint32_t
op2_fb_sample_total(OP2Surface *s)
{
	if (s == NULL) {
		return 0;
	}
	return ((s->height + 7) / 8) * ((s->width + 7) / 8);
}

/*
 * Bottom-half non-zero sample (rows height/2..height, every 8th pixel).
 * Catches the "bottom half flashes black" frame: top half rendered, bottom
 * half still zeros because the GPU had not finished when we scanned out.
 * Same bounds discipline as op2_fb_sample_nz.
 */
static uint32_t
op2_fb_sample_nz_bottom(OP2Surface *s, uint32_t cap)
{
	uint32_t nz = 0;
	if (s == NULL) {
		return 0;
	}
	uintptr_t psrc = s->kernelAddress();
	uint32_t pbpe = s->bytesPerElement ? s->bytesPerElement : 4;
	if (psrc == 0 || pbpe != 4 || s->memory == NULL ||
	    s->width == 0 || s->height == 0 ||
	    (uint64_t)s->bytesPerRow < (uint64_t)s->width * 4 ||
	    (uint64_t)s->offset + (uint64_t)s->height * s->bytesPerRow > s->memory->getLength()) {
		return 0;
	}
	for (uint32_t y = s->height / 2; y < s->height && nz <= cap; y += 8) {
		const uint32_t *row = (const uint32_t *)(psrc + s->offset +
		    (uint64_t)y * s->bytesPerRow);
		for (uint32_t x = 0; x < s->width; x += 8) {
			if ((row[x] & 0x00ffffff) != 0 && ++nz > cap) {
				break;
			}
		}
	}
	return nz;
}

/*
 * b590 -- THE BAND'S OWN EXTENT, AND WHY A COLOUR IS NOT AN EXTENT.
 *
 * b589's band reached the panel (a cyan P, docs/11 §7.123) but it is narrow
 * where the geometry asked for 1242, and that number is an INFERENCE: `nz 212
 * -> 308` is a count on an 8-pixel grid and more than one (width, height) pair
 * fits it. The user's eye picked 32 -- "half the square's width" against the
 * 64-pixel box -- and an eye is not a measurement either.
 *
 * Three states have to be separated, and only a sentinel separates them:
 *
 *   the draw wrote nothing there     -> the sentinel survives
 *   the draw wrote BLACK there       -> zero, which a count of non-zero
 *                                       samples reads as "nothing"
 *   the draw wrote a colour there    -> neither
 *
 * b589 could not tell the first from the second, because both read as an
 * absence of non-zero samples -- and that is the whole reason its band could
 * have been 1242 wide and black, or 32 wide and cyan, with the same `+96`.
 * So the band's rows are filled with a value no program in this driver
 * produces (0xffab12cd) BEFORE the draw, and every pixel afterwards is
 * classified against it:
 *
 *   ours       opaque cyan within the dithering b579 recorded (G 0x77/0x78)
 *   zero       a black write
 *   other      a blend, or a third writer -- its value is printed
 *   untouched  the sentinel, i.e. the draw never reached that pixel
 *
 * The extent below is the bbox of everything that is NOT the sentinel, so it
 * does not depend on the colour at all: it is the same number whether the
 * band came out cyan, black or blended.
 *
 * The sentinel is also a ruler for the panel: 1242 rows of it are copied down
 * to 480 on the next present, so a boot that shows a full-width band of it
 * with a narrow cyan strip inside has measured the downsampler as well as the
 * draw -- and a boot that shows the strip alone has measured the draw.
 */
/*
 * True for a fragment of the probe's own output.
 *
 * b591 -- THE BYTE ORDER IS MEASURED, NOT ASSUMED, AND b590 GOT IT WRONG.
 * b590 tested R in bits 0..7 and B in bits 16..23, which is the reading a
 * dword has if you think of it as RGBA. It is not: this driver's fragments are
 * BGRA in memory, so byte 0 is B, byte 1 is G, byte 2 is R and byte 3 is A --
 * the same order RULES records from b554 ("0xffff0000 is RED, byte 2"). The
 * consequence was a label and not a measurement: the band's 8192 pixels were
 * counted as `other` and printed as `other first ff78ffff/8192`, which is the
 * fragment colour to the byte, so the extent and the untouched count were
 * right and only the bucket was wrong. 0xff78ffff is B=ff G=ff R=78 A=ff.
 */
static bool
op2_fb_band_ours(uint32_t v)
{
	const uint32_t b = v & 0xffU;
	const uint32_t g = (v >> 8) & 0xffU;
	const uint32_t r = (v >> 16) & 0xffU;

	return (v >> 24) == 0xffU && b >= 0xf0U && g >= 0xf0U &&
	    r >= 0x60U && r <= 0x90U;
}

/* The sentinel, over rows 0..h-1 of `w` columns, at the surface's own pitch. */
static void
op2_fb_band_fill(OP2Surface *s, uint32_t w, uint32_t h, uint32_t v)
{
	uintptr_t base;
	uint32_t y, x;

	if (s == NULL || w == 0U || h == 0U || s->memory == NULL) {
		IOLog("OP2 FB: b590 sentinel NOT written -- no surface\n");
		return;
	}
	if ((uint64_t)s->offset + (uint64_t)h * s->bytesPerRow >
	    s->memory->getLength() || (uint64_t)w * 4U > s->bytesPerRow) {
		IOLog("OP2 FB: b590 sentinel NOT written -- %ux%u does not fit "
		    "bpr %u of %llu bytes\n", w, h, s->bytesPerRow,
		    s->memory->getLength());
		return;
	}
	base = s->kernelAddress() + s->offset;
	for (y = 0; y < h; y++) {
		uint32_t *row = (uint32_t *)(base + (uint64_t)y * s->bytesPerRow);

		for (x = 0; x < w; x++) {
			row[x] = v;
		}
	}
	/* Clean+invalidate by VA: b586 measured that this, not the flush alone,
	 * is what makes a page the CPU wrote coherent for the GPU. */
	op2_civac((vm_offset_t)base, (vm_size_t)((uint64_t)h * s->bytesPerRow));
	IOLog("OP2 FB: b590 sentinel 0x%08x into rows 0..%u of %u columns, "
	    "bpr %u\n", v, h - 1U, w, s->bytesPerRow);
}

/*
 * b662 -- CAN THE CPU PAINT THE PANEL? THE ONE DISPLAY PATH THAT DOES NOT
 * GO THROUGH THE GPU.
 *
 * b554/b555 closed the FS program question structurally: the SP takes its
 * program ONCE PER BOOT and "the address does not reach the SP" -- three
 * addresses, no dword moved. Every boot from b643 to b661 moved a variable on
 * the writer's side of a latch that is a property of the part. So the GPU can
 * keep drawing its own uniform band forever and no register will change it.
 *
 * But the display does not need the GPU at all. `fSurface` is created with
 * op2_surface_create_physical(fPhys, ...) -- LK's framebuffer, the memory the
 * pipe actually scans out -- and op2_fb_band_fill() has been writing into it
 * from the CPU since b590. What has NEVER been established is whether a
 * CPU-only write is VISIBLE: every previous CPU write was immediately
 * overwritten by the GPU's own draw, and every read-back went through a
 * civac that cannot tell "the panel shows this" from "RAM holds this".
 *
 * So this paints a pattern the GPU never produces, at the END of the vsync
 * handler, so that nothing in this callback can overwrite it afterwards.
 * Eight bars of distinct saturated colour across the full width:
 *
 *   red, green, blue, white, yellow, cyan, magenta, black
 *
 * A red panel means the GPU is still the last writer. Eight bars means the
 * CPU owns the display, and then the console is glyph blitting and nothing
 * else -- M4's display half solved without the shader pipeline.
 *
 * Format is BGRA in memory: the marker 0xff800000 is A=ff, B=00, G=00, R=80,
 * so R is bits 16:23, G 8:15, B 0:7, A 24:31.
 */
static const uint32_t op2_fb_bars[8] = {
	0xffff0000U,    /* red     */
	0xff00ff00U,    /* green   */
	0xff0000ffU,    /* blue    */
	0xffffffffU,    /* white   */
	0xffffff00U,    /* yellow  */
	0xff00ffffU,    /* cyan    */
	0xffff00ffU,    /* magenta */
	0xff000000U,    /* black   */
};

static bool
op2_fb_cpu_bars(OP2Surface *s, uint32_t rows)
{
	uintptr_t base;
	uint32_t y, x, bar;

	if (s == NULL || s->memory == NULL || s->bytesPerRow == 0U ||
	    s->width == 0U || rows == 0U) {
		return false;
	}
	if (rows > s->height) {
		rows = s->height;
	}
	if ((uint64_t)s->offset + (uint64_t)rows * s->bytesPerRow >
	    s->memory->getLength()) {
		return false;
	}
	base = s->kernelAddress() + s->offset;
	for (y = 0; y < rows; y++) {
		uint32_t *row = (uint32_t *)(base + (uint64_t)y * s->bytesPerRow);

		for (x = 0; x < s->width; x++) {
			/* Eight equal columns; a division would be slower than a
			 * shift here and this runs per pixel. */
			bar = (x * 8U) / s->width;
			if (bar > 7U) {
				bar = 7U;
			}
			row[x] = op2_fb_bars[bar];
		}
	}
	op2_civac((vm_offset_t)base, (vm_size_t)((uint64_t)rows * s->bytesPerRow));
	return true;
}

/* What the draw did to the sentinel, over the same rectangle. */
static void
op2_fb_band_probe(OP2Surface *s, uint32_t w, uint32_t h, uint32_t sent)
{
	uintptr_t base;
	uint32_t y, x, i;
	uint32_t nSent = 0U, nZero = 0U, nOurs = 0U, nOther = 0U;
	uint32_t bx0 = 0xffffffffU, bx1 = 0U, by0 = 0xffffffffU, by1 = 0U;
	uint32_t ov[4] = { 0U, 0U, 0U, 0U }, oc[4] = { 0U, 0U, 0U, 0U };

	if (s == NULL || w == 0U || h == 0U || s->memory == NULL ||
	    (uint64_t)s->offset + (uint64_t)h * s->bytesPerRow >
	    s->memory->getLength() || (uint64_t)w * 4U > s->bytesPerRow) {
		IOLog("OP2 FB: b590 probe NOT run -- the rectangle does not fit\n");
		return;
	}
	base = s->kernelAddress() + s->offset;
	/* The GPU wrote here; read RAM, not a stale line. */
	op2_civac((vm_offset_t)base, (vm_size_t)((uint64_t)h * s->bytesPerRow));

	for (y = 0; y < h; y++) {
		const uint32_t *row =
		    (const uint32_t *)(base + (uint64_t)y * s->bytesPerRow);

		for (x = 0; x < w; x++) {
			const uint32_t v = row[x];

			if (v == sent) {
				nSent++;
				continue;
			}
			if (x < bx0) bx0 = x;
			if (x > bx1) bx1 = x;
			if (y < by0) by0 = y;
			if (y > by1) by1 = y;
			if (v == 0U) {
				nZero++;
			} else if (op2_fb_band_ours(v)) {
				nOurs++;
			} else {
				nOther++;
				for (i = 0U; i < 4U; i++) {
					if (oc[i] != 0U && ov[i] == v) {
						oc[i]++;
						break;
					}
					if (oc[i] == 0U) {
						ov[i] = v;
						oc[i] = 1U;
						break;
					}
				}
			}
		}
	}
	if (bx0 == 0xffffffffU) {
		IOLog("OP2 FB: b590 written NOTHING in %ux%u -- all %u px are "
		    "still the sentinel\n", w, h, nSent);
	} else {
		IOLog("OP2 FB: b590 written x %u..%u y %u..%u (%ux%u) -- ours "
		    "%u zero %u other %u untouched %u\n", bx0, bx1, by0, by1,
		    bx1 - bx0 + 1U, by1 - by0 + 1U, nOurs, nZero, nOther, nSent);
		IOLog("OP2 FB: b590 other first %08x/%u %08x/%u %08x/%u "
		    "%08x/%u\n", ov[0], oc[0], ov[1], oc[1], ov[2], oc[2],
		    ov[3], oc[3]);
	}

	/* The same rectangle, eight rows of it, run by run. A band clipped on its
	 * left edge and one clipped on its right are the same bbox and different
	 * rows, so the rows are what tells them apart.
	 *
	 * b599 -- AND THE ROWS ARE A FUNCTION OF `h`, NOT A CONSTANT LIST.
	 *
	 * b590 chose {0, 1, 63, 64, 128, 255} for a 256-row band and it was
	 * right for four boots. b596 doubled the band to 512 rows and none of
	 * the six was above 255 any more: the sample stopped covering its own
	 * subject, and on a boot with two layers it would have reported one
	 * layer six times and said nothing at all about the other. That is
	 * §7.116's shape one level down -- a fixed population read as if it
	 * still described a growing one.
	 *
	 * Eight rows evenly spread, so for 512 they are 0/64/128/192 (layer B)
	 * and 256/320/384/448 (layer A): four rows of each, which is the
	 * split this boot is measuring. The totals above do not depend on this
	 * list, so `ours`/`other`/`untouched` stay comparable with b590..b596
	 * row for row; only these per-row lines changed meaning.
	 *
	 * b600 -- THE ROW LINE HAD THE SAME BLINDNESS AS THE MAP, and it is
	 * the worse of the two because it reads as a measurement. On b599's
	 * two-layer boot row 0 printed `ours 0 zero 0 sent 0` for a row that
	 * was 1242 px of white: three buckets, four populations, and the
	 * fourth had no field, so a row with NOTHING in it and a row that is
	 * entirely `other` printed the same three zeroes. `other` is now
	 * counted and printed, between `zero` and `sent`. */
	for (i = 0U; i < OP2_FB_BAND_ROWS_N; i++) {
		const uint32_t r = (h * i) / OP2_FB_BAND_ROWS_N;
		uint32_t fx = 0xffffffffU, lx = 0U, nO = 0U, nZ = 0U, nS = 0U;
		uint32_t nX = 0U;
		/*
		 * b624 -- THREE COLUMNS OF THE SAME ROW, AND WHY THIS IS THE
		 * MEASUREMENT AND NOT A NICETY.
		 *
		 * b623's panel read showed a violet band with NO horizontal
		 * gradient while the 64-pixel control box read four distinct
		 * dwords. A photograph witnesses presence, order and extent; it
		 * cannot witness a level, and "no visible gradient" is a level
		 * claim. The page can settle it in one row: the dword at x=0,
		 * at x=w/2 and at x=w-1 is either three equal numbers (the
		 * varying is FLAT within the draw -- one value for the whole
		 * band, which is what a wallpaper cannot use) or three different
		 * ones (it varies with x). This is a reader only: the draw, the
		 * program, the geometry and the state are b623's, so nothing
		 * about what the GPU does changes and the b603-b613 shape rule
		 * is untouched.
		 */
		uint32_t v0 = 0U, vm = 0U, vl = 0U;
		const uint32_t *row;

		if (r >= h) {
			continue;
		}
		row = (const uint32_t *)(base + (uint64_t)r * s->bytesPerRow);
		for (x = 0; x < w; x++) {
			const uint32_t v = row[x];

			if (x == 0U) v0 = v;
			if (x == (w / 2U)) vm = v;
			if (x == (w - 1U)) vl = v;
			if (v == sent) {
				nS++;
				continue;
			}
			if (fx == 0xffffffffU) fx = x;
			lx = x;
			if (v == 0U) nZ++;
			else if (op2_fb_band_ours(v)) nO++;
			else nX++;
		}
		if (fx == 0xffffffffU) {
			IOLog("OP2 FB: b590 row %u all sentinel\n", r);
		} else {
			IOLog("OP2 FB: b590 row %u x %u..%u ours %u zero %u "
			    "other %u sent %u left 0x%08x mid 0x%08x right 0x%08x\n",
			    r, fx, lx, nO, nZ, nX, nS, v0, vm, vl);
		}
	}

	/* Eight rows of map: 48 columns of the rectangle, each cell classified
	 * by four samples. A 32-pixel strip is 1.2 cells wide here, which is
	 * coarse on purpose -- the numbers above are the measurement and this
	 * is the shape a reader can compare with the panel.
	 *
	 * b600 -- FOUR BUCKETS, BECAUSE THE PROBE ABOVE HAS FOUR.
	 *
	 * b599 drew a band that was half white and this map printed '#' for
	 * every cell. A sample that was neither the sentinel, nor zero, nor
	 * `ours` counted as a hit and as nothing else, so `nO >= nZ` was
	 * `0 >= 0` and the cell fell through to '#' -- a solid cyan map of a
	 * band that was half 0xffffffff. The map is the artefact a reader
	 * compares against the panel, so the blindness sat exactly where it
	 * could not be noticed. 'X' is `other` (and 'x' a partial cell, the
	 * way '+' and '-' are partial). The legend is printed once per probe
	 * so the capture says which glyph means what, rather than leaving it
	 * in a comment in this file. */
	IOLog("OP2 FB: b600 map legend . sentinel # ours X other 0 zero "
	    "-- four buckets, like the probe\n");
	for (i = 0U; i < OP2_FB_BAND_MAPR; i++) {
		char line[OP2_FB_BAND_MAPC + 1U];
		const uint32_t y0 = (h * i) / OP2_FB_BAND_MAPR;
		const uint32_t y1 = (h * (i + 1U)) / OP2_FB_BAND_MAPR;

		for (x = 0U; x < OP2_FB_BAND_MAPC; x++) {
			const uint32_t x0 = (w * x) / OP2_FB_BAND_MAPC;
			const uint32_t x1 = (w * (x + 1U)) / OP2_FB_BAND_MAPC;
			const uint32_t xm = (x0 + x1) / 2U;
			const uint32_t ym = (y0 + y1) / 2U;
			const uint32_t sx[4] = { x0, xm, x0, xm };
			const uint32_t sy[4] = { y0, y0, ym, ym };
			uint32_t k, nHit = 0U, nO = 0U, nZ = 0U, nX = 0U;

			for (k = 0U; k < 4U; k++) {
				const uint32_t v = *(const uint32_t *)
				    (base + (uint64_t)sy[k] * s->bytesPerRow +
				    (uint64_t)sx[k] * 4U);

				if (v == sent) continue;
				nHit++;
				if (v == 0U) nZ++;
				else if (op2_fb_band_ours(v)) nO++;
				else nX++;
			}
			line[x] = (nHit == 0U) ? '.' :
			    (nO >= nZ && nO >= nX) ? ((nHit == 4U) ? '#' : '+') :
			    (nZ >= nX) ? ((nHit == 4U) ? '0' : '-') :
			    ((nHit == 4U) ? 'X' : 'x');
		}
		line[OP2_FB_BAND_MAPC] = 0;
		IOLog("OP2 FB: b590 map r%u|%s|\n", i, line);
	}
}

/* op2_fb_swap_count and op2_fb_present_no_target moved to the B179 instrument
 * block above (the timeline timer reads them). */
static uint64_t op2_fb_direct_cur;   /* pipe SRC0 set by direct scanout, 0 = copy mode */

/*
 * b476: report every layer the swap record names, not only the one present()
 * picks.
 *
 * present() takes the FIRST enabled layer with a usable surface id and drops
 * the rest. Userland sends mask 0x80000007 -- three layers enabled -- and one
 * surface reaches the glass. That is the whole reason there is no wallpaper
 * under the UI and no status bar over it, and it is invisible from the log
 * because layers 1 and 2 have never been printed once.
 *
 * Fires on the first eight swaps and whenever the (mask, ids) signature
 * changes, because a wallpaper appearing is exactly such a change and it is
 * the event worth capturing. Bounded at 40 dumps: the ramoops window is
 * 256 KB and shared with the kernel console, which is also the panel.
 *
 * The sampler clobbers its own extent statics; present() re-measures and
 * re-snapshots them immediately after its own call, so the digitizer's view of
 * the boot splash is unaffected.
 */
static void
op2_fb_dump_layers(const uint8_t *rec, uint64_t swapId)
{
	uint32_t mask = get32(rec, 0xc8);
	if (mask == 0) {
		mask = get32(rec, 0x104);
	}

	uint32_t sig = mask;
	for (uint32_t l = 0; l < 3; l++) {
		uint32_t a = get32(rec, 0x44 + 4 * l);
		uint32_t b = get32(rec, 0x54 + 4 * l);
		sig = sig * 31u + (a != 0 ? a : b) * 7u + (a != 0 ? 1u : 0u);
	}

	static uint32_t sLastSig = 0xffffffffu;
	static uint32_t sDumps = 0;
	if (swapId > 8 && sig == sLastSig) {
		return;
	}
	sLastSig = sig;
	if (++sDumps > 40) {
		return;
	}

	IOLog("OP2 FB: b478 swap %llu layers mask 0x%x id44=%u id48=%u id4c=%u id54=%u id58=%u id5c=%u\n",
	    swapId, mask, get32(rec, 0x44), get32(rec, 0x48), get32(rec, 0x4c),
	    get32(rec, 0x54), get32(rec, 0x58), get32(rec, 0x5c));

	for (uint32_t l = 0; l < 3; l++) {
		uint32_t idA = get32(rec, 0x44 + 4 * l);
		uint32_t idB = get32(rec, 0x54 + 4 * l);
		uint32_t id = (idA != 0) ? idA : idB;
		uint32_t en = (mask & (1u << l)) ? 1u : 0u;
		if (id == 0) {
			IOLog("OP2 FB: b476 L%u en=%u id 0 (none)\n", l, en);
			continue;
		}
		OP2Surface *s = op2_surface_copy(id);
		if (s == NULL) {
			IOLog("OP2 FB: b476 L%u en=%u id %u (no surface)\n", l, en, id);
			continue;
		}
		/*
		 * b477: uncapped, and with the denominator. 5000 saturated at
		 * 11.6% of a 1242x2208 surface, so every full-screen frame
		 * printed the same `nz~5001` and the number could not separate
		 * "icons on black" from "a wallpaper covering the screen".
		 */
		uint32_t nz = op2_fb_sample_nz(s, 0x7fffffffu);
		IOLog("OP2 FB: b478 L%u en=%u id %u %ux%u bpr %u nz~%u/%u bbox x %u..%u y %u..%u\n",
		    l, en, id, s->width, s->height, s->bytesPerRow, nz,
		    op2_fb_sample_total(s),
		    op2_fb_samp_x0, op2_fb_samp_x1, op2_fb_samp_y0, op2_fb_samp_y1);
		s->release();
	}
}

/*
 * b476 one-shot: dump the first swap record as hex.
 *
 * The per-layer ids are known at 0x44..0x4c (fallback 0x54..0x5c) and the
 * enable mask at 0xc8 (fallback 0x104) -- both were derived from a record dump
 * on MSM8994 -- but nothing here knows where layers 1 and 2 keep their
 * destination rects, and composing them without that is guesswork. 0x40..0x140
 * covers the ids, the documented layer-0 source rect at 0x50, both mask
 * locations, and the region immediately after them where a second and third
 * rect would have to live. Printed once, on swap 1.
 */
static void
op2_fb_dump_record(const uint8_t *rec, uint64_t swapId)
{
	static bool sDone = false;
	if (sDone) {
		return;
	}
	sDone = true;
	IOLog("OP2 FB: b476 record swap %llu, 0x40..0x140\n", swapId);
	for (uint32_t off = 0x40; off < 0x140; off += 0x20) {
		IOLog("OP2 FB: b476 rec +%03x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		    off,
		    get32(rec, off + 0x00), get32(rec, off + 0x04),
		    get32(rec, off + 0x08), get32(rec, off + 0x0c),
		    get32(rec, off + 0x10), get32(rec, off + 0x14),
		    get32(rec, off + 0x18), get32(rec, off + 0x1c));
	}
}

/*
 * Swap records the latest frame submitted by userland (IOMobileFramebufferSwapEnd).
 */
void
AppleCLCD::swap(const uint8_t *rec)
{
	op2_fb_swap_count++;
	if (op2_fb_swap_count <= 8 || (op2_fb_swap_count % 100) == 0) {
		IOLog("OP2 FB: swap %llu (id40=%u, s44=%u, maskC8=0x%x)\n",
		    op2_fb_swap_count, get32(rec, 0x40),
		    get32(rec, 0x44), get32(rec, 0xc8));
	}
	if (op2_fb_swap_count <= 10 || (op2_fb_swap_count % 30) == 0) {
		setProperty("OP2SwapCount", op2_fb_swap_count, 64);
	}

	IOLockLock(fLock);
	memcpy(fPending, rec, OP2_FB_SWAP_REC_SIZE);
	fDirty = true;
	fLastSwapEndID = get32(rec, 0x40);
	IOLockUnlock(fLock);
	op2_fb_last_swap_abs = mach_absolute_time();

	/*
	 * b476: after the unlock, never inside it -- the sampler takes surface
	 * locks and present() takes them from the workloop without fLock held, so
	 * nesting them the other way round here would be a deadlock waiting for a
	 * frame rate to expose it.
	 */
	op2_fb_dump_record(rec, op2_fb_swap_count);
	op2_fb_dump_layers(rec, op2_fb_swap_count);

	/*
	 * b476: a second copy of the inventory, here because start()'s copy does
	 * not survive the ramoops ring. The values are ours now rather than LK's,
	 * but every field this file never writes is still LK's -- FORMAT,
	 * UNPACK_PATTERN, OPMODE, DST_FORMAT and the CTL0 stage map -- and those
	 * are exactly the ones a second pipe has to copy.
	 */
	{
		static bool sMdpAgain = false;
		if (!sMdpAgain) {
			sMdpAgain = true;
			op2_fb_dump_mdp("again", fMdpCtl, fMdpPP, fPipeHasScaler,
			    fPipeFlushBit);
		}
	}

	if (fPresentNow != NULL && fFlushTicks <= 1) {
		fPresentNow->setTimeoutUS(1);
	}
}

/*
 * Present active swap layers to the physical panel memory.
 *
 * In iOS 12 (iPhone 6 Plus, n56ap, 16H81), the swap record structure passed to
 * IOMobileFramebufferSwapEnd (selector 5, size 0x278) layout is:
 *   rec + 0x40: swap ID
 *   rec + 0x44: layer 0 surface ID (fallback 0x54)
 *   rec + 0x48: layer 1 surface ID (fallback 0x58)
 *   rec + 0x4c: layer 2 surface ID (fallback 0x5c)
 *   rec + 0x50: layer 0 source rect (int sx, sy, w, h)
 *   rec + 0xc8: layer enable bitmask (fallback 0x104)
 */
/*
 * VIG0 hardware downscale (MDP5 phase-step scaler): fetch a full 1242x2208
 * Retina surface and scale it to the 1080x1920 panel in the display pipe.
 * Zero CPU copy. Returns true when the pipe was programmed (caller skips the
 * CPU copy/flip); false selects the legacy CPU path (and switches the scaler
 * back off if a previous frame had turned it on).
 * Preconditions are verified at runtime every frame: boot-arg on, VIG pipe,
 * physically contiguous surface covering the whole frame, pipe OUT_SIZE
 * already the panel size. Register map: MDP5 VIG pipe +0x00 SRC_SIZE,
 * +0x04 SRC_IMG_SIZE, +0x0C OUT_SIZE, +0x14 SRC0, +0x24 STRIDE, +0x204
 * SCALE_CONFIG (X_EN|Y_EN + bilinear all components), +0x210/0x214
 * PHASE_STEP = 2^21 * src/dst per axis (Linux mdp5 calc_phase_step).
 */
/*
 * High-Quality Bilinear Subpixel Downsampler (1242x2208 -> 1080x1920):
 * 1080 = 54 blocks of 20 pixels; 1242 = 54 blocks of 23 pixels.
 * Uses exact fixed-point subpixel weights (w0 + w1 = 256) across color channels.
 * Bilinear area filtering eliminates aliasing, shimmering, and jagged edges.
 */
static inline __unused uint32_t   /* kept for reference; the per-frame CPU path must not blend */
op2_blend_pixel(uint32_t p0, uint32_t p1, uint32_t w0, uint32_t w1)
{
	uint32_t rb0 = p0 & 0x00FF00FFu;
	uint32_t ag0 = (p0 >> 8) & 0x00FF00FFu;
	uint32_t rb1 = p1 & 0x00FF00FFu;
	uint32_t ag1 = (p1 >> 8) & 0x00FF00FFu;
	uint32_t rb = ((rb0 * w0 + rb1 * w1) >> 8) & 0x00FF00FFu;
	uint32_t ag = (((ag0 * w0 + ag1 * w1) >> 8) & 0x00FF00FFu) << 8;
	return rb | ag;
}

/*
 * b476: say WHY the hardware scaler refused.
 *
 * Until now every refusal was silent, which makes "the scaler is not
 * programmed" indistinguishable from "the scaler was never asked" -- and the
 * two call for completely different work. On this board the answer turned out
 * to be structural rather than incidental: LK leaves RGB0 running, RGB0 has no
 * phase-step scaler, and VIG0 (which does) sits idle with SRC0 = 0. A line
 * saying so costs nothing and was worth a boot.
 */
static void
op2_fb_hwscale_refuse(OP2Surface *s, uint64_t direct_phys, uint64_t segLen,
    uint64_t frameLen, uint32_t outSize, const char *why)
{
	static uint32_t sTotal = 0;
	static const char *sPrevWhy = NULL;
	sTotal++;
	if (sTotal > 3 && (sTotal % 60) != 0 && why == sPrevWhy) {
		return;
	}
	sPrevWhy = why;
	IOLog("OP2 FB: b476 hwscale refused (%s) surf %u %ux%u bpr %u phys 0x%llx off %llu len %llu seg %llu out 0x%x #%u\n",
	    why,
	    (s != NULL) ? s->id : 0,
	    (s != NULL) ? s->width : 0,
	    (s != NULL) ? s->height : 0,
	    (s != NULL) ? s->bytesPerRow : 0,
	    direct_phys,
	    (s != NULL) ? (uint64_t)s->offset : 0ULL,
	    frameLen, segLen, outSize, sTotal);
}

static bool
op2_fb_try_hwscale(AppleCLCD *fb, OP2Surface *s, uint64_t direct_phys, uint64_t segLen)
{
	static int32_t sHwScale = -1;   /* -1 = boot-arg not yet parsed */
	if (sHwScale < 0) {
		uint32_t hw = 0;   /* Default 0: hardware scaler requires source inside LK carveout */
		PE_parse_boot_argn("op2fb_hwscale", &hw, sizeof(hw));
		sHwScale = (hw != 0) ? 1 : 0;
	}
	if (sHwScale <= 0) {
		return false;
	}

	const char *why = NULL;
	bool want = true;
	if (!fb->fPipeHasScaler) {
		want = false;
		why = "the active pipe carries no scaler";
	} else if (s == NULL) {
		want = false;
		why = "no surface";
	} else if (s->width != 1242 || s->height != 2208) {
		want = false;
		why = "geometry is not 1242x2208";
	} else if (fb->fActivePipe == NULL) {
		want = false;
		why = "no active pipe";
	}
	uint32_t outSize = 0;
	if (want) {
		outSize = fb->fActivePipe[0x0C / 4];
		if (outSize != (uint32_t)(((uint64_t)fb->fHeight << 16) | fb->fWidth)) {
			want = false;
			why = "pipe OUT_SIZE is not the panel size";
		}
	}
	uint64_t frameLen = 0;
	if (want) {
		if (s->bytesPerRow < (uint64_t)s->width * 4) {
			want = false;
			why = "bpr below width*4";
		} else {
			frameLen = (uint64_t)s->bytesPerRow * s->height;
			if (direct_phys == 0) {
				want = false;
				why = "surface has no physical address";
			} else if (s->offset + frameLen > segLen) {
				want = false;
				why = "frame crosses the segment";
			} else if (direct_phys < OP2_CARVEOUT_BASE ||
			    (direct_phys + s->offset + frameLen) > (OP2_CARVEOUT_BASE + OP2_CARVEOUT_SIZE)) {
				/*
				 * Qualcomm MSM8994 MDP5 hardware pipe DMA can ONLY access memory within
				 * the Little Kernel continuous splash carveout window (0x03400000 to 0x05600000).
				 * Fetching from general DRAM causes MDP5 AXI bus faults / underflows,
				 * wedging DSI command transfers and leaving the physical panel frozen.
				 *
				 * This is an MSM8994 lesson carried over unverified. It is also
				 * contradicted by this board's own operation: RGB0 fetches the
				 * panel buffer at 0x83200000 -- plain DRAM, 2 GB away from that
				 * carveout -- on every frame this device has ever drawn. Whether
				 * the rule holds for a surface allocated by IOMallocContiguous is
				 * the open question b476 is meant to expose, not settle.
				 */
				want = false;
				why = "address is outside the LK carveout";
			}
		}
	}
	if (!want) {
		if (op2_fb_hwscale_active) {
			fb->fActivePipe[0x204 / 4] = 0;
			op2_fb_hwscale_active = false;
		}
		op2_fb_hwscale_refuse(s, direct_phys, segLen, frameLen, outSize, why);
		return false;
	}
	/* Cache-clean the GPU-written source so the pipe fetches fresh pixels. */
	if (s->memory != NULL && s->offset < s->memory->getLength()) {
		uint64_t len = frameLen;
		if (s->offset + len > s->memory->getLength())
			len = s->memory->getLength() - s->offset;
		uintptr_t src = s->kernelAddress();
		if (src != 0 && op2_gpu_renders())
			op2_civac((vm_offset_t)(src + s->offset), (vm_size_t)len);
	}
	/*
	 * Isolation mode (op2fb_hwscale=2): 1:1 direct fetch of the surface's
	 * top-left 1080x1920 with the scaler OFF. If the panel refreshes with a
	 * cropped image, the pipe reads GPU memory fine and the scaler block is
	 * at fault; if it stays stale, the pipe cannot read this memory at all.
	 */
	{
		static int32_t sHwScaleMode = 0;    /* 1 = downscale, 2 = 1:1 fetch test */
		if (sHwScaleMode == 0) {
			uint32_t m = 1;
			PE_parse_boot_argn("op2fb_hwscale", &m, sizeof(m));
			sHwScaleMode = (m == 2) ? 2 : 1;
		}
		if (sHwScaleMode == 2) {
			fb->fActivePipe[0x204 / 4] = 0;   /* scaler off */
			fb->fActivePipe[0x00 / 4] = (uint32_t)(((uint64_t)fb->fHeight << 16) | fb->fWidth);
			fb->fActivePipe[0x04 / 4] = (uint32_t)(((uint64_t)fb->fHeight << 16) | fb->fWidth);
			fb->fActivePipe[0x14 / 4] = (uint32_t)(direct_phys + s->offset);
			fb->fActivePipe[0x24 / 4] = (uint32_t)s->bytesPerRow;
			op2_fb_hwscale_active = false;
			op2_fb_direct_cur = direct_phys + s->offset;
			static uint32_t sFetchLogged = 0;
			if (++sFetchLogged <= 5 || (sFetchLogged % 60) == 0) {
				IOLog("OP2 FB: VIG0 1:1 direct fetch surf %u at 0x%llx (%ux%u stride %u, switch #%u)\n",
				    s->id, direct_phys + s->offset, s->width, s->height, s->bytesPerRow, sFetchLogged);
			}
			return true;
		}
	}
	fb->fActivePipe[0x00 / 4] = (uint32_t)(((uint64_t)s->height << 16) | s->width);
	fb->fActivePipe[0x04 / 4] = (uint32_t)(((uint64_t)s->height << 16) | s->width);
	fb->fActivePipe[0x14 / 4] = (uint32_t)(direct_phys + s->offset);
	fb->fActivePipe[0x24 / 4] = (uint32_t)s->bytesPerRow;
	{
		uint32_t step = (uint32_t)(((uint64_t)(1u << 21) * 1242) / 1080);
		fb->fActivePipe[0x210 / 4] = step;
		fb->fActivePipe[0x214 / 4] = step;
		/*
		 * NOTE (evening): programming the C12 steps (0x218/0x21C) and the
		 * init phases (0x220-0x22C) wedged the pipe on MSM8994 (no frames,
		 * userland parked). The C03 steps alone drive the panel correctly,
		 * verified live. Leave the rest at reset/LK values.
		 */
	}
	fb->fActivePipe[0x204 / 4] = 0x00055153u;   /* X_EN|Y_EN, bilinear all components */
	op2_fb_hwscale_active = true;
	op2_fb_hwscale_count++;
	op2_fb_direct_cur = direct_phys + s->offset;
	static uint32_t sHwScaleLogged = 0;
	if (++sHwScaleLogged <= 5 || (sHwScaleLogged % 60) == 0) {
		IOLog("OP2 FB: VIG0 hardware downscale surf %u at 0x%llx (%ux%u stride %u, switch #%u)\n",
		    s->id, direct_phys + s->offset, s->width, s->height, s->bytesPerRow, sHwScaleLogged);
	}
	return true;
}

void
AppleCLCD::present(const uint8_t *rec)
{
	uint64_t pc = ++op2_fb_present_count;
	/*
	 * b476: a synthetic present carries no record, so it must not overwrite
	 * the last real one -- the timeline's REC line reads it, and a zeroed
	 * record there would erase the only evidence of what userland sent.
	 */
	if (!fForceScan) {
		memcpy(op2_fb_last_rec, rec, sizeof(op2_fb_last_rec));
	}
	op2_fb_last_pc = pc;
	if (!fConsolePaused) {
		int quiet = 0;
		fConsolePaused = true;
		if (PE_parse_boot_argn("op2fb_noconsole", &quiet, sizeof(quiet)) && quiet != 0) {
			PE_Video video;
			PE_current_console(&video);
			PE_initialize_console(&video, kPEDisableScreen);
		}
	}

	uint32_t mask = get32(rec, 0xc8);
	if (mask == 0) {
		mask = get32(rec, 0x104);
	}

	uint32_t target_id = 0;
	/* Check layers 0..2 for active surface */
	for (uint32_t l = 0; l < 3; l++) {
		if (mask & (1u << l)) {
			uint32_t id = get32(rec, 0x44 + 4 * l);
			if (id == 0) {
				id = get32(rec, 0x54 + 4 * l);
			}
			if (id >= 2 && id < OP2_SURFACE_MAX_ID) {
				target_id = id;
				break;
			}
		}
	}

	static uint32_t sLastPresentedID = 0;

	/* Fallback: if swap record had no surface ID specified, maintain previous active surface */
	if (target_id == 0 && !fForceScan && sLastPresentedID != 0) {
		target_id = sLastPresentedID;
	}

	if (target_id == 0 && fClientUI) {
		/*
		 * GPU-less or early swap policy: if swap record had no target
		 * surface, scan for an active client surface with non-zero pixels.
		 */
		OP2Surface *best = NULL;
		uint32_t best_nz = 100;
		uint32_t highest_fullscreen_id = 0;
		for (uint32_t sid = 2; sid < 256; sid++) {
			OP2Surface *cand = op2_surface_copy(sid);
			if (cand == NULL) {
				continue;
			}
			if (cand->width >= 1000 && cand->height >= 1000) {
				highest_fullscreen_id = cand->id;
				uint32_t nz = op2_fb_sample_nz(cand, 5000);
				if (nz > best_nz) {
					best_nz = nz;
					if (best != NULL) {
						best->release();
					}
					best = cand;
					cand = NULL;
				}
			}
			if (cand != NULL) {
				cand->release();
			}
		}
		if (best != NULL) {
			target_id = best->id;
			best->release();
		} else if (highest_fullscreen_id != 0) {
			target_id = highest_fullscreen_id;
		}
	}

	if (target_id == 0) {
		/* No layer resolved: mask parsing may be wrong for this userland. */
		if (++op2_fb_present_no_target <= 4 || (op2_fb_present_no_target % 60) == 0) {
			IOLog("OP2 FB: present #%llu no target (mask 0x%x id44=%u id48=%u id4c=%u)\n",
			    pc, mask, get32(rec, 0x44), get32(rec, 0x48), get32(rec, 0x4c));
		}
		return;
	}

	op2_fb_last_target = target_id;
	OP2Surface *s = (target_id == (fSurface ? fSurface->id : 1)) ? fSurface : op2_surface_copy(target_id);
	if (s == NULL) {
		return;
	}

	if (target_id != sLastPresentedID) {
		/* The render server double-buffers, so this flips every frame:
		 * log only the first few (IOLog per frame cost real CPU). */
		static uint32_t sSwitchLogged = 0;
		sLastPresentedID = target_id;
		if (++sSwitchLogged <= 6) {
			IOLog("OP2 FB: *** DISPLAY SWITCHED TO SURFACE %u (%ux%u) ***\n",
			    target_id, s->width, s->height);
		}
	}

	if (!fUserlandTookOver && target_id >= 2) {
		fUserlandTookOver = true;
		IOLog("OP2 FB: *** DISPLAY HAND-OFF TO USERLAND (surface %u, %ux%u) ***\n",
		    target_id, s->width, s->height);
	}

	uint32_t shown_id = target_id;
	if (fClientUI && s != fSurface && (op2_fb_sample_nz(s, 5000) == 0 || (s->height >= fHeight && op2_fb_sample_nz_bottom(s, 64) == 0))) {
		/*
		 * GPU-less policy (boot-arg op2fb_client_ui=1): the render
		 * server cannot composite without a GPU, so its target stays
		 * blank or half-black (status bar only). Clients still rasterize
		 * into their own full-screen surfaces on CPU; show the fullest
		 * one instead of a black or half-black frame.
		 */
		OP2Surface *best = NULL;
		uint32_t best_nz = 100; /* minimum content threshold */
		for (uint32_t sid = 2; sid < 256; sid++) {
			if (sid == target_id) {
				continue;
			}
			OP2Surface *cand = op2_surface_copy(sid);
			if (cand == NULL) {
				continue;
			}
			if (cand->width >= 1000 && cand->height >= 1000) {
				uint32_t nz = op2_fb_sample_nz(cand, 5000);
				if (nz > best_nz) {
					best_nz = nz;
					if (best != NULL) {
						best->release();
					}
					best = cand;
					cand = NULL;
				}
			}
			if (cand != NULL) {
				cand->release();
			}
		}
		if (best != NULL) {
			s->release(); /* s is a copy here, never fSurface */
			s = best;
			shown_id = best->id;
		}
	}
	static uint32_t sLastShown = 0;
	if (shown_id != sLastShown) {
		static uint32_t sShownLogged = 0;
		sLastShown = shown_id;
		op2_fb_last_shown = shown_id;
		setProperty("OP2LastShown", (uint64_t)shown_id, 32);
		if (++sShownLogged <= 6 || shown_id != target_id) {
			IOLog("OP2 FB: now showing surface %u (swap target %u)\n",
			    shown_id, target_id);
		}
	}

	/*
	 * b477: no cap. 5000 saturated at 11.6% of a 1242x2208 surface, so
	 * every full-screen frame reported the same `nz~5001` and the number
	 * could not say "icons on black" from "a wallpaper covering the
	 * screen". A full walk costs one load per 8x8 block -- 43k loads
	 * against a copy path that already touches 2.7M pixels.
	 */
	uint32_t shown_nz = op2_fb_sample_nz(s, 0x7fffffffu);
	op2_fb_last_nz = shown_nz;
	op2_fb_last_nz_total = op2_fb_sample_total(s);
	/*
	 * Snapshot the extent measured by the call above, so the digitizer can
	 * tell the boot splash apart from a real lock screen. Copied here rather
	 * than read from the sampler's statics because op2_fb_sample_nz is also
	 * called on candidate surfaces elsewhere in this function.
	 */
	op2_fb_last_cx0 = op2_fb_samp_x0;
	op2_fb_last_cx1 = op2_fb_samp_x1;
	op2_fb_last_cy0 = op2_fb_samp_y0;
	op2_fb_last_cy1 = op2_fb_samp_y1;
	op2_fb_last_cw  = s->width;

	/*
	 * One-shot: measure the bounding box of the first full-screen userland
	 * frame.
	 *
	 * The kernel splash draws apple_logo_alpha at its raw 194x237 pixels,
	 * which on a 480-wide panel is 40% of the width -- visually far larger
	 * than the logo iOS's own ProgressUI draws into its 1242x2208 surface.
	 * The two are supposed to be the same asset at the same size so the
	 * handoff is seamless; instead the screen visibly shrinks when userland
	 * takes over.
	 *
	 * Measuring the real userland logo gives the exact size to draw the
	 * splash at, rather than guessing a scale factor. Costs one 2.7 M-pixel
	 * scan, once per boot.
	 */
	{
		static bool sBBoxDone = false;
		if (!sBBoxDone && shown_nz > 0 && s->width >= fWidth && s->height >= fHeight) {
			uintptr_t base = s->kernelAddress();
			if (base != 0) {
				sBBoxDone = true;
				uint32_t minx = s->width, maxx = 0, miny = s->height, maxy = 0, hits = 0;
				for (uint32_t yy = 0; yy < s->height; yy++) {
					const uint32_t *row = (const uint32_t *)(base + s->offset +
					    (uint64_t)yy * s->bytesPerRow);
					for (uint32_t xx = 0; xx < s->width; xx++) {
						if ((row[xx] & 0x00FFFFFFu) != 0) {
							if (xx < minx) minx = xx;
							if (xx > maxx) maxx = xx;
							if (yy < miny) miny = yy;
							if (yy > maxy) maxy = yy;
							hits++;
						}
					}
				}
				IOLog("OP2 FB: userland content bbox x %u..%u y %u..%u in %ux%u (%u px)\n",
				    minx, maxx, miny, maxy, s->width, s->height, hits);
			}
		}
	}

	if (pc <= 10 || (pc % 30) == 0) {
		setProperty("OP2PresentCount", pc, 64);
		setProperty("OP2LastShown", (uint64_t)shown_id, 32);
		setProperty("OP2LastNZ", (uint64_t)shown_nz, 32);
		setProperty("OP2UserlandTookOver", fUserlandTookOver);
		setProperty("OP2HwScaleActive", op2_fb_hwscale_active);
		setProperty("OP2HwScaleCount", op2_fb_hwscale_count, 64);
	}

	/*
	 * Half-black flash diagnostic: a full-screen frame with visible content
	 * up top but a completely black bottom half means we scanned out a surface
	 * the GPU had not finished rendering (top rows done, bottom rows zeros).
	 * Legit frames are almost never empty across the entire bottom half, so
	 * log every occurrence (rate-limited) for correlation with on-screen flashes.
	 */
	if (shown_nz > 0 && s->width >= fWidth && s->height >= fHeight) {
		uint32_t bottom_nz = op2_fb_sample_nz_bottom(s, 64);
		if (bottom_nz == 0) {
			static uint32_t sHalfBlackLog = 0;
			if (++sHalfBlackLog <= 8 || (sHalfBlackLog % 30) == 0) {
				IOLog("OP2 FB: HALF-BLACK? present #%llu surf %u (%ux%u) top_nz~%u bottom_nz=0\n",
				    pc, target_id, s->width, s->height, shown_nz);
			}
		}
	}

	if (pc <= 4 || (pc % 60) == 0) {
		/* Rate-limited to protect the 256 KB ramoops window. */
		IOLog("OP2 FB: present #%llu surf %u (%ux%u bpr %u) mask 0x%x shown %u nz~%u\n",
		    pc, target_id, s->width, s->height, s->bytesPerRow, mask, shown_id, shown_nz);
	}

	static bool sHasNonZeroUI = false;
	if (shown_nz > 0) {
		sHasNonZeroUI = true;
		/*
		 * Rate-limited snapshot of the frame that is about to reach the
		 * panel. This is the only place a surface is guaranteed alive and
		 * populated, so it is the only safe place to read one for the
		 * ASCII dump. 45 s of wall clock, not a frame count: the whole
		 * point is to sample states that appear at unpredictable times
		 * (lock screen, home screen, first icon grid).
		 */
		uint64_t now_ascii = mach_absolute_time();
		/* 19.2 MHz counter, per this file's us = ticks*10/192 convention. */
		uint64_t gap_ascii = (now_ascii - op2_fb_ascii_surface_last) / 19200000ULL;
		if (op2_fb_ascii_surface_last == 0 || gap_ascii >= 45) {
			op2_fb_ascii_surface_last = now_ascii;
			op2_fb_ascii_surface(s, "live");
		}
	} else {
		/*
		 * Incoming frame has no visible RGB pixels.
		 * If we haven't seen a non-zero frame yet, preserve the Apple boot splash!
		 * If we've already seen a non-zero frame, preserve the active UI!
		 * Under NO circumstances should an all-zero buffer be scanned out or copied to the panel.
		 */
		static uint32_t sPreserveLog = 0;
		if (++sPreserveLog <= 5 || (sPreserveLog % 60) == 0) {
			IOLog("OP2 FB: preserving display (surface %u has no RGB pixels, non_zero=%d)\n",
			    shown_id, (int)sHasNonZeroUI);
		}
		if (s != fSurface) {
			s->release();
		}
		return;
	}

	uint64_t direct_phys = 0;
	IOPhysicalLength segLen = 0;
	if (s->memory != NULL) {
		direct_phys = (uint64_t)s->memory->getPhysicalSegment(0, &segLen);
	}
	op2_fb_last_direct_phys = direct_phys;

	bool directOK = direct_phys >= OP2_CARVEOUT_BASE &&
	    (direct_phys + s->offset + (uint64_t)s->bytesPerRow * s->height) <= (OP2_CARVEOUT_BASE + OP2_CARVEOUT_SIZE) &&
	    segLen >= (uint64_t)s->bytesPerRow * s->height &&
	    s->width == fWidth && s->height == fHeight && fActivePipe != NULL;
	if (fEarlyCopy) {
		/* Early copy is only safe into the back buffer: full frames with
		 * double buffering, never direct scanout (the panel would read the
		 * client's buffer) or partial updates (they write the front buffer).
		 * The hardware scaler is skipped here; such frames take the CPU copy. */
		bool ff = (s->width == 1242 && s->height == 2208) ||
		    (s->width >= fWidth && s->height >= fHeight);
		if (directOK || !fDoubleBuffer || !ff) {
			fEarlyRejected = true;
			if (s != fSurface) {
				s->release();
			}
			return;
		}
	}

	if (directOK) {
		/*
		 * Phase 8 ZERO-COPY HARDWARE DIRECT SCANOUT:
		 * Surface is physically contiguous in hardware DMA memory.
		 * Point MDP5 hardware pipe directly to the surface's physical address.
		 */
		if (direct_phys != op2_fb_direct_cur) {
			op2_fb_direct_cur = direct_phys;
			fActivePipe[0x14 / 4] = (uint32_t)direct_phys;
			fActivePipe[0x24 / 4] = s->bytesPerRow;
			fActivePipe[0x00 / 4] = (s->height << 16) | s->width;
			fActivePipe[0x04 / 4] = (s->height << 16) | s->width;
			fActivePipe[0x30 / 4] = 0x000236ffu;
			fActivePipe[0x34 / 4] = 0x03020001u;
			static uint32_t sDirectScanoutLogged = 0;
			if (++sDirectScanoutLogged <= 5 || (sDirectScanoutLogged % 60) == 0) {
				IOLog("OP2 FB: direct hardware scanout surf %u at 0x%llx (%ux%u stride %u, switch #%u)\n",
				    shown_id, direct_phys, s->width, s->height, s->bytesPerRow, sDirectScanoutLogged);
			}
		}
	} else if (!fEarlyCopy && op2_fb_try_hwscale(this, s, direct_phys, segLen)) {
		/* VIG0 scales the surface straight to the panel: no CPU copy,
		 * no back-buffer flip. Shared tail below releases, barriers, kicks. */
	} else {
		/*
		 * Copy / downsample path. Full-screen frames go to the back
		 * buffer (the one the panel is not reading) and are flipped in
		 * after the copy; partial frames update the front buffer as before.
		 */
		bool fullFrame = (s->width == 1242 && s->height == 2208) ||
		    (s->width >= fWidth && s->height >= fHeight);
		uint32_t dstIdx = (fDoubleBuffer && fullFrame) ? (fFrontBuf ^ 1) : fFrontBuf;
		uintptr_t dstPixels = fBufPixels[dstIdx] != 0 ? fBufPixels[dstIdx] : fPixels;
		uint64_t dstPhys = fBufPhys[dstIdx] != 0 ? fBufPhys[dstIdx] : fPhys;

		uintptr_t src = s->kernelAddress();
		uint32_t bpe = s->bytesPerElement ? s->bytesPerElement : 4;

		/* Record what the copy path actually saw, for the late TL line. */
		op2_fb_dbg_w = s->width;
		op2_fb_dbg_h = s->height;
		op2_fb_dbg_bpr = s->bytesPerRow;
		op2_fb_dbg_off = (uint64_t)s->offset;
		op2_fb_dbg_len = (s->memory != NULL) ? (uint64_t)s->memory->getLength() : 0;

		/*
		 * Evaluate the copy branch's silent guards here, independently of the
		 * branch itself, so counting them cannot change control flow.
		 */
		if (src == 0 || bpe != 4 || dstPixels == 0) {
			op2_fb_n_skip_src++;
		}
		if (s->memory != NULL && s->width > 0 && s->height > 0) {
			uint64_t lastb = (uint64_t)s->offset +
			    (uint64_t)(s->height - 1) * s->bytesPerRow +
			    (uint64_t)s->width * 4;
			if (lastb > s->memory->getLength()) {
				op2_fb_n_skip_bounds++;
			}
		}
		if (src != 0 && op2_gpu_renders() && s->memory != NULL && s->offset < s->memory->getLength()) {
			uint64_t len = (uint64_t)s->bytesPerRow * s->height;
			if (s->offset + len > s->memory->getLength())
				len = s->memory->getLength() - s->offset;
			op2_civac((vm_offset_t)(src + s->offset), (vm_size_t)len);
		}
		if (src != 0 && bpe == 4 && dstPixels != 0) {
			/*
			 * Measure the source as the COPY sees it, not as present()
			 * saw it a few dozen lines earlier. If these two disagree,
			 * the surface is being cleared between selection and copy --
			 * a completely different bug from "the copy writes black",
			 * and the two were indistinguishable in the earlier logs
			 * because only the earlier (selection-time) number survived.
			 */
			op2_fb_dbg_src_nz = op2_fb_sample_nz(s, 200);
			op2_fb_last_shown_id = s->id;
			op2_fb_n_copy++;
			/*
			 * The 54-block/20-pixel downsampler below is OP2-specific: it
			 * maps a 1242x2208 render surface onto a 1080x1920 panel and
			 * writes exactly 1080 pixels per row.
			 *
			 * It used to be selected on the SOURCE geometry alone. On the
			 * vivo's 480x854 panel the source is also 1242x2208, so the
			 * branch fired and wrote 1080 pixels into a 1920-BYTE (480 px)
			 * row stride: a 2400-byte overrun per row that overwrote the
			 * following rows and ran 2.4 KB past the end of the panel
			 * buffer. Gate it on the destination too, and give every other
			 * geometry a mapping that writes exactly fWidth pixels per row.
			 */
			if (s->width == 1242 && s->height == 2208 &&
			    fWidth == 1080 && fHeight == 1920) {
				static uint32_t sy_map[1920];
				static bool maps_ready = false;
				if (!maps_ready) {
					for (int32_t y = 0; y < 1920; y++) {
						sy_map[y] = (uint32_t)(((uint64_t)y * 2208 + 1104) / 1920);
					}
					maps_ready = true;
				}
				uint64_t last_retina = (uint64_t)s->offset + (uint64_t)2207 * s->bytesPerRow + (uint64_t)1242 * 4;
				if (s->memory != NULL && last_retina <= s->memory->getLength()) {
					uint64_t t0 = mach_absolute_time();
					for (int32_t y = 0; y < (int32_t)fHeight; y++) {
						uint32_t sy_coord = sy_map[y];
						const uint32_t *src_row = (const uint32_t *)(src + s->offset + (uint64_t)sy_coord * s->bytesPerRow);
						uint32_t *dst_row = (uint32_t *)(dstPixels + (uint64_t)y * fRowBytes);

						/*
						 * High-Speed 20-pixel Block Downsampler (1242 -> 1080):
						 * 1080 = 54 blocks of 20 pixels; 1242 = 54 blocks of 23 pixels.
						 * Block pattern: 7 contiguous pixels, skip 1, 7 contiguous pixels, skip 1, 6 contiguous pixels, skip 2.
						 * Aligned 64-bit pair loads/stores with zero lookup table overhead.
						 * (2026-11-16: restored. A per-pixel bilinear blend replaced it on 2026-11-15 and took ~335 ms a
						 * frame instead of ~6 ms -- the "everything is slow" of that week. Better quality belongs in
						 * the MDP scaler (op2fb_hwscale), not in a CPU loop.)
						 */
						for (int32_t b = 0; b < 54; b++) {
							const uint32_t *sp = src_row + b * 23;
							uint32_t *dp = dst_row + b * 20;

							const uint64_t *sp64 = (const uint64_t *)(uintptr_t)sp;
							uint64_t *dp64 = (uint64_t *)(uintptr_t)dp;

							/* Pixels 0..5 (3x 64-bit) + pixel 6 */
							dp64[0] = sp64[0];
							dp64[1] = sp64[1];
							dp64[2] = sp64[2];
							dp[6]   = sp[6];

							/* Pixel 7 (skip sp[7]) */
							dp[7]   = sp[8];

							/* Pixels 8..13 (3x 64-bit) from sp[9..14] */
							const uint64_t *sp_mid64 = (const uint64_t *)(uintptr_t)(sp + 9);
							uint64_t *dp_mid64 = (uint64_t *)(uintptr_t)(dp + 8);
							dp_mid64[0] = sp_mid64[0];
							dp_mid64[1] = sp_mid64[1];
							dp_mid64[2] = sp_mid64[2];

							/* Pixels 14..19 (3x 64-bit) from sp[16..21] (skip sp[15]) */
							const uint64_t *sp_end64 = (const uint64_t *)(uintptr_t)(sp + 16);
							uint64_t *dp_end64 = (uint64_t *)(uintptr_t)(dp + 14);
							dp_end64[0] = sp_end64[0];
							dp_end64[1] = sp_end64[1];
							dp_end64[2] = sp_end64[2];
							/* sp[22] is skipped */
						}
					}
					uint64_t dt = mach_absolute_time() - t0;
					uint32_t us = (uint32_t)((dt * 10) / 192);
					static uint32_t sDownsampleLogged = 0;
					if (++sDownsampleLogged <= 5 || (sDownsampleLogged % 60) == 0) {
						IOLog("OP2 FB: downsample 1242x2208->1080x1920 took %u us (frame #%u)\n", us, sDownsampleLogged);
					}
				}
			} else {
				/*
				 * Generic path. A render surface is almost always larger
				 * than the panel, and cropping the top-left would show
				 * only the corner of the UI (on a 480x854 panel that is
				 * the top-left 39% x 39% of SpringBoard's 1242x2208
				 * frame). Scale down by nearest-neighbour instead.
				 *
				 * Every store is bounded by fWidth, so this can never
				 * overrun a row the way the OP2 block path did.
				 */
				uint64_t last = (uint64_t)s->offset +
				    (uint64_t)(s->height - 1) * s->bytesPerRow +
				    (uint64_t)s->width * 4;
				if (s->width > 0 && s->height > 0 && s->memory != NULL &&
				    last <= s->memory->getLength()) {
					if (s->width > fWidth || s->height > fHeight) {
						for (int32_t y = 0; y < (int32_t)fHeight; y++) {
							/*
							 * 180-degree rotation (op2fb_rot180): map
							 * destination row y to the source row that
							 * is its vertical mirror, and reverse the
							 * column index inside the row. Destination
							 * stores stay sequential ascending; only the
							 * source index walks backwards, so this costs
							 * nothing beyond losing read prefetch.
							 */
							uint32_t sy_coord = fRotate180
							    ? (uint32_t)(((uint64_t)(fHeight - 1 - y) * s->height) / fHeight)
							    : (uint32_t)(((uint64_t)y * s->height) / fHeight);
							const uint32_t *src_row = (const uint32_t *)(src + s->offset +
							    (uint64_t)sy_coord * s->bytesPerRow);
							uint32_t *dst_row = (uint32_t *)(dstPixels + (uint64_t)y * fRowBytes);
							if (fRotate180) {
								for (int32_t x = 0; x < (int32_t)fWidth; x++) {
									uint32_t sx_coord = (uint32_t)(((uint64_t)(fWidth - 1 - x) * s->width) / fWidth);
									dst_row[x] = src_row[sx_coord];
								}
							} else {
								/*
								 * Point sampling throws away 60% of the
								 * image here: 1242 -> 480 is a 2.59x
								 * reduction, so the plain index below
								 * reads one source pixel out of every
								 * ~6.7 and the result looks soft and
								 * jagged. A 2x2 box average is the
								 * cheapest real low-pass -- four loads
								 * and three adds per destination pixel,
								 * no multiplies, no weights.
								 *
								 * Not bilinear: op2_blend_pixel() above
								 * exists and was deliberately taken off
								 * this path ("the per-frame CPU path must
								 * not blend"), so anything added here has
								 * to stay cheap. Gated by op2fb_box=1
								 * until its cost has been measured, since
								 * the post-handover phase is already
								 * CPU-bound.
								 */
								static int32_t sBox = -1;
								if (sBox < 0) {
									uint32_t b = 0;
									PE_parse_boot_argn("op2fb_box", &b, sizeof(b));
									sBox = (b != 0) ? 1 : 0;
								}
								if (sBox != 0) {
									uint32_t sy2 = (sy_coord + 1 < s->height)
									    ? sy_coord + 1 : sy_coord;
									const uint32_t *src_row2 =
									    (const uint32_t *)(src + s->offset +
									    (uint64_t)sy2 * s->bytesPerRow);
									for (int32_t x = 0; x < (int32_t)fWidth; x++) {
										uint32_t sx = (uint32_t)(((uint64_t)x * s->width) / fWidth);
										uint32_t sx2 = (sx + 1 < s->width) ? sx + 1 : sx;
										uint32_t p00 = src_row[sx];
										uint32_t p01 = src_row[sx2];
										uint32_t p10 = src_row2[sx];
										uint32_t p11 = src_row2[sx2];
										/* 4-way sum per 16-bit lane cannot carry into its neighbour */
										uint32_t rb = ((p00 & 0x00FF00FFu) + (p01 & 0x00FF00FFu) +
										    (p10 & 0x00FF00FFu) + (p11 & 0x00FF00FFu)) >> 2;
										uint32_t ag = (((p00 >> 8) & 0x00FF00FFu) +
										    ((p01 >> 8) & 0x00FF00FFu) +
										    ((p10 >> 8) & 0x00FF00FFu) +
										    ((p11 >> 8) & 0x00FF00FFu)) >> 2;
										dst_row[x] = (rb & 0x00FF00FFu) |
										    ((ag & 0x00FF00FFu) << 8);
									}
								} else {
									for (int32_t x = 0; x < (int32_t)fWidth; x++) {
										dst_row[x] = src_row[(uint32_t)(((uint64_t)x * s->width) / fWidth)];
									}
								}
							}
						}
					} else if (fRotate180) {
						/* Same panel-sized case as the memcpy below, but
						 * reversed on both axes, so it cannot stay a
						 * row-wise memcpy. */
						for (int32_t y = 0; y < (int32_t)s->height; y++) {
							const uint32_t *src_line = (const uint32_t *)(src + s->offset +
							    (uint64_t)(s->height - 1 - y) * s->bytesPerRow);
							uint32_t *dst_line = (uint32_t *)(dstPixels + (uint64_t)y * fRowBytes);
							for (int32_t x = 0; x < (int32_t)s->width; x++) {
								dst_line[x] = src_line[s->width - 1 - x];
							}
						}
					} else {
						uint32_t line_bytes = (uint32_t)s->width * 4;
						for (int32_t y = 0; y < (int32_t)s->height; y++) {
							const void *src_line = (const void *)(src + s->offset + (uint64_t)y * s->bytesPerRow);
							void *dst_line = (void *)(dstPixels + (uint64_t)y * fRowBytes);
							memcpy(dst_line, src_line, line_bytes);
						}
					}
				}
			}
		}

		/*
		 * Diagnostic: sample what actually landed in the panel buffer.
		 *
		 * panel_nz is reported only once per boot, from the deadline dump,
		 * so on its own it cannot distinguish "the copy wrote nothing"
		 * from "the copy wrote, and something cleared the buffer later".
		 * That ambiguity is exactly what made B95 hard to read.
		 */
		{
			static uint32_t sDstLog = 0;
			if (++sDstLog <= 6 || (sDstLog % 60) == 0) {
				const uint32_t *dpx = (const uint32_t *)dstPixels;
				uint64_t total = (uint64_t)fWidth * fHeight;
				uint32_t dnz = 0, ns = 0;
				for (uint64_t i = 0; i < total && ns < 2000; i += 997) {
					if ((dpx[i] & 0x00FFFFFFu) != 0) {
						dnz++;
					}
					ns++;
				}
				op2_fb_dbg_dst_nz = dnz;
				IOLog("OP2 FB: copy %ux%u -> %ux%u stride %u dst_nz=%u/%u\n",
				    s->width, s->height, fWidth, fHeight, fRowBytes, dnz, ns);
			}
		}

		/*
		 * b512: paint the readout pattern over whatever the copy produced.
		 * This is the only thing in the file that writes a shape whose
		 * appearance on the panel distinguishes "the pipe latched our
		 * geometry" from "the pipe is still scanning LK's". See
		 * op2_fb_draw_bands() for why horizontal vs diagonal is a
		 * sufficient discriminator.
		 */
		if (op2_fb_bands != 0) {
			op2_fb_draw_bands(dstPixels, fWidth, fHeight, fRowBytes);
		}

		/* Flip: make the freshly written buffer the scanout source. The
		 * FLUSH in op2_fb_kick_panel latches SRC0 before START. In early-copy
		 * mode the flip and kick wait for flipAndKick(). */
		__asm__ volatile("dsb sy" ::: "memory");
		if (fEarlyCopy) {
			fFlipPending = true;
			fFlipIdx = dstIdx;
			fFlipPixels = dstPixels;
			fFlipPhys = dstPhys;
		} else if (fActivePipe != NULL) {
			fActivePipe[0x00 / 4] = (fHeight << 16) | fWidth;
			fActivePipe[0x04 / 4] = (fHeight << 16) | fWidth;
			fActivePipe[0x08 / 4] = 0;
			fActivePipe[0x0c / 4] = (fHeight << 16) | fWidth;
			fActivePipe[0x10 / 4] = 0;
			fActivePipe[0x14 / 4] = (uint32_t)dstPhys;
			fActivePipe[0x24 / 4] = fRowBytes;
			fActivePipe[0x30 / 4] = 0x000236ffu;
			fActivePipe[0x34 / 4] = 0x03020001u;
			if (fPipeHasScaler) {
				fActivePipe[0x204 / 4] = 0;
			}
		}
		if (!fEarlyCopy) {
			op2_fb_direct_cur = 0;
			fFrontBuf = dstIdx;
			fPixels = dstPixels;
		}
	}

	if ((pc % 240) == 0)
		op2_fb_thumb(s, pc);

	if (s != fSurface) {
		s->release();
	}

	/* Memory barrier to ensure all write-combined stores drain to DRAM */
	__asm__ volatile("dsb sy" ::: "memory");

	/* Kick command-mode panel to send newly swapped frame to display GRAM */
	if (!fEarlyCopy) {
		op2_fb_kick_panel(fMdpCtl);
	}
}

/*
 * b476: present the fullest client surface when nobody is swapping.
 *
 * b476's census line is the reason this exists: `swap=2 begin=2 end_ok=2` for a
 * whole boot, with `nsent=1830` vsync notifications delivered to clients that
 * never asked for a third frame. b439 -- the earliest full log still on disk --
 * reads the same two, so this is not a regression, it is what the port has
 * always done. present() runs only when a swap arrives, so the GPU-less policy
 * of "show the fullest client surface" has never executed once, and the panel
 * has shown the ProgressUI boot logo on every boot of this project.
 *
 * The census is printed before the present because it is the question: a
 * surface that exists with nz~0 was never rasterised, and one with thousands of
 * pixels is a UI waiting to be shown. Either reading is worth more than another
 * guess about why the screen is stuck.
 *
 * Called from vsyncFired (workloop), the same context presentPending uses, so
 * there is no reentrancy: both are serialised by the workloop.
 */
/*
 * b477: the surface census, as a function of its own so it can run long after
 * the UI has arrived.
 *
 * The lesson from b476 is about sampling, not about surfaces. Its census ran
 * four times in the first forty seconds and found exactly one surface -- the
 * boot logo -- because that is what exists at forty seconds. The home screen
 * does not appear until about minute five, and by then the four samples were
 * spent. A measurement window shorter than the event it is waiting for cannot
 * report the event.
 *
 * So: sampled from the vsync timer every 60 s, up to 20 times, which covers a
 * fifteen-minute boot. Whole id space, no geometry filter, and a full-screen
 * surface is listed even when it is empty -- "allocated but never drawn" is a
 * different finding from "never allocated".
 */
static void
op2_fb_census(void)
{
	if (++op2_fb_census_n > 20) {
		return;
	}
	uint32_t found = 0, full = 0, listed = 0;
	uint32_t bestId = 0, bestNz = 0, bestTot = 0, bestW = 0, bestH = 0;
	uint64_t bestPct = 0;
	for (uint32_t sid = 2; sid < OP2_SURFACE_MAX_ID; sid++) {
		OP2Surface *cand = op2_surface_copy(sid);
		if (cand == NULL) {
			continue;
		}
		found++;
		bool fs = (cand->width >= 1000 && cand->height >= 1000);
		if (fs) {
			full++;
		}
		if (cand->width >= 64 && cand->height >= 64) {
			uint32_t tot = op2_fb_sample_total(cand);
			uint32_t nz = op2_fb_sample_nz(cand, 0x7fffffffu);
			/*
			 * Rank by FRACTION, not by count: a 1242x2208 surface
			 * visits 43k samples and a 1242x64 status bar visits
			 * 1,240, so a raw count always crowns the biggest
			 * surface whatever is drawn on it.
			 */
			uint64_t pct = tot ? (((uint64_t)nz * 1000) / tot) : 0;
			if (pct > bestPct) {
				bestPct = pct;
				bestNz = nz;
				bestTot = tot;
				bestId = cand->id;
				bestW = cand->width;
				bestH = cand->height;
			}
			if ((fs || nz > 0) && listed < 16) {
				listed++;
				IOLog("OP2 FB: b478 surf %u %ux%u bpr %u nz~%u/%u bbox x %u..%u y %u..%u\n",
				    cand->id, cand->width, cand->height,
				    cand->bytesPerRow, nz, tot,
				    op2_fb_samp_x0, op2_fb_samp_x1,
				    op2_fb_samp_y0, op2_fb_samp_y1);
			}
		}
		cand->release();
	}
	IOLog("OP2 FB: b478 census #%u %u surfaces, %u full-screen, fullest %u %ux%u nz~%u/%u (%llu.%llu%%) shown %u nz~%u/%u\n",
	    op2_fb_census_n, found, full, bestId, bestW, bestH, bestNz, bestTot,
	    bestPct / 10, bestPct % 10,
	    op2_fb_last_shown, op2_fb_last_nz, op2_fb_last_nz_total);
}

void
AppleCLCD::presentClientScan(uint64_t idleTicks)
{
	/* The early window only: four samples before the UI exists, so the log
	 * shows the table going from empty to populated. After that the vsync
	 * timer owns the cadence (once a minute). */
	if (op2_fb_census_n < 4) {
		op2_fb_census();
	}

	uint8_t *rec = (uint8_t *)IOMallocData(OP2_FB_SWAP_REC_SIZE);
	if (rec == NULL) {
		return;
	}
	memset(rec, 0, OP2_FB_SWAP_REC_SIZE);
	uint32_t before = op2_fb_last_shown;
	fForceScan = true;
	present(rec);
	fForceScan = false;
	IOFreeData(rec, OP2_FB_SWAP_REC_SIZE);
	IOLog("OP2 FB: b476 no swap for %llu s -- scan shows %u, was %u (nz~%u)\n",
	    idleTicks / 19200000ULL, op2_fb_last_shown, before, op2_fb_last_nz);
}

/* Workloop context. Finish an early-copied frame: point the pipe at the
 * back buffer, flip, kick. Caller guarantees the kick spacing has elapsed. */
void
AppleCLCD::flipAndKick(void)
{
	if (!fFlipPending) {
		return;
	}
	fFlipPending = false;
	__asm__ volatile("dsb sy" ::: "memory");
	if (fActivePipe != NULL) {
		fActivePipe[0x00 / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x04 / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x08 / 4] = 0;
		fActivePipe[0x0c / 4] = (fHeight << 16) | fWidth;
		fActivePipe[0x10 / 4] = 0;
		fActivePipe[0x14 / 4] = (uint32_t)fFlipPhys;
		fActivePipe[0x24 / 4] = fRowBytes;
		fActivePipe[0x30 / 4] = 0x000236ffu;
		fActivePipe[0x34 / 4] = 0x03020001u;
		if (fPipeHasScaler) {
			fActivePipe[0x204 / 4] = 0;
		}
	}
	op2_fb_direct_cur = 0;
	fFrontBuf = fFlipIdx;
	fPixels = fFlipPixels;
	__asm__ volatile("dsb sy" ::: "memory");
	op2_fb_kick_panel(fMdpCtl);
}

/*
 * Log a tiny grayscale thumbnail of the presented frame (48x27, one hex
 * digit per pixel) so the screen content is verifiable from the log alone:
 * UI vs black vs garbage, without eyes on the panel. Every 240th present.
 */
static void
op2_fb_thumb(OP2Surface *s, uint64_t pc)
{
	if (s == NULL || s->width < 48 || s->height < 27 || s->memory == NULL)
		return;
	uintptr_t psrc = s->kernelAddress();
	if (psrc == 0)
		return;
	uint64_t need = s->offset + (uint64_t)s->height * s->bytesPerRow;
	if (need > s->memory->getLength())
		return;
	uint32_t xs = s->width / 48, ys = s->height / 27;
	if (xs < 1)
		xs = 1;
	if (ys < 1)
		ys = 1;
	char line[128];
	for (uint32_t r = 0; r < 27; r++) {
		const uint32_t *row = (const uint32_t *)(psrc + s->offset +
		    (uint64_t)(r * ys) * s->bytesPerRow);
		for (uint32_t c = 0; c < 48; c++) {
			uint32_t px = row[c * xs];
			uint32_t lum = ((px & 0xff) + ((px >> 8) & 0xff) + ((px >> 16) & 0xff)) / 3;
			line[c] = "0123456789abcdef"[lum >> 4];
		}
		line[48] = '\0';
		IOLog("OP2 FB THUMB #%llu r%u: %s\n", pc, r, line);
	}
}

/*
 * Display getters for input/digitizer synchronization:
 */
extern "C" uint32_t op2_fb_get_last_shown(void);
extern "C" uint32_t op2_fb_get_last_nz(void);
extern "C" uint32_t op2_fb_get_last_content_w(void);
extern "C" uint32_t op2_fb_get_last_content_h(void);
extern "C" uint32_t op2_fb_get_last_width(void);

uint32_t
op2_fb_get_last_shown(void)
{
	return op2_fb_last_shown;
}

uint32_t
op2_fb_get_last_nz(void)
{
	return op2_fb_last_nz;
}

/*
 * Horizontal / vertical extent of the content in the last presented frame.
 *
 * This is what distinguishes the ProgressUI boot splash from a real lock
 * screen. The splash is a single 194x237 blob centred in a 1242-wide surface
 * (16% of the width); a lock screen's clock and date span most of the width.
 * Returns 0 when nothing was lit.
 */
uint32_t
op2_fb_get_last_content_w(void)
{
	if (op2_fb_last_cx1 < op2_fb_last_cx0) {
		return 0;
	}
	return op2_fb_last_cx1 - op2_fb_last_cx0 + 1;
}

uint32_t
op2_fb_get_last_content_h(void)
{
	if (op2_fb_last_cy1 < op2_fb_last_cy0) {
		return 0;
	}
	return op2_fb_last_cy1 - op2_fb_last_cy0 + 1;
}

uint32_t
op2_fb_get_last_width(void)
{
	return op2_fb_last_cw;
}

/*
 * Text-mode photograph of the panel.
 *
 * Every conclusion this port has drawn about the display came from pixel
 * *counts*, and a count cannot answer the one question that actually matters
 * for input: is the Lock Screen still up, or did the Home press dismiss it?
 * `nz` is nearly identical either way, and op2_lock_screen_lit() cannot tell
 * them apart by construction -- it answers "is a full-width UI drawn", which
 * is true of the Home Screen too.
 *
 * So print the panel as a coarse image and read it out of the log.
 *
 * 48 columns x 40 rows over a 480x854 panel: 10 px per column, 21 px per row,
 * close to the 2:1 cell of a terminal font. Each cell reports the MEAN of a
 * 3x3 sample.
 *
 * Mean, not maximum. The first cut used max on the reasoning that the Lock
 * Screen is thin white text on a dark wallpaper -- but `dst_nz` says the panel
 * is ~99.8% non-black, i.e. there is a full-screen wallpaper behind the UI, so
 * a max statistic saturates every cell and prints a solid block. The mean keeps
 * contrast in both polarities and reproduces the *layout* (status bar, clock,
 * button row, icon grid), which is what separates the Lock Screen from the Home
 * Screen. The header line carries the whole-frame mean as well, so the polarity
 * is known even when the ramp is ambiguous.
 *
 * Called from the digitizer's timer (workloop context), so IOLog is safe here.
 * op2_fb_dump_stats() is NOT safe the same way: it runs from the deadline dump
 * with interrupts disabled and must stay kprintf-only.
 */
#define OP2_ASCII_COLS 48
#define OP2_ASCII_ROWS 40

static inline uint32_t
op2_ascii_lum(uint32_t v)
{
	return ((v & 0xff) + ((v >> 8) & 0xff) + ((v >> 16) & 0xff)) / 3;
}

/*
 * ASCII dump of the PRESENTED SURFACE.
 *
 * Every ASCII dump before B201 read fPixels, and fPixels is only ever
 * written by the CPU copy path. When a frame takes the VIG0 hardware-scaler
 * path (op2fb_hwscale) or direct scanout, nothing writes fPixels at all, so
 * the dump showed the same frozen frame for the whole session: B200 logged
 * nz=5001 mean=8 identically across six Home attempts while the user was
 * photographing a live home screen. That is an instrumentation bug, not a
 * display bug, and it hid the answer to "did the press change the screen".
 *
 * The surface IS what the panel scans out, so dump that. Called from
 * present() while s is still owned, which is why this is not a timer --
 * a timer would have to dereference a surface that may already be released.
 *
 * Ramp renders CONTRAST (mx-mn), not darkness. A light UI with dark text and
 * a dark UI with bright icons both produce dense glyphs where there is
 * detail and spaces where there is not, so the layout (status bar, clock,
 * icon grid, dock) is legible without knowing the polarity up front.
 */
extern "C" void op2_fb_ascii_surface(OP2Surface *s, const char *tag);
uint64_t op2_fb_ascii_surface_last = 0;

extern "C" void
op2_fb_ascii_surface(OP2Surface *s, const char *tag)
{
	static const char ramp[] = " .:-=+*#%@";
	const char *what = tag ? tag : "?";

	if (s == NULL) {
		return;
	}
	uintptr_t psrc = s->kernelAddress();
	uint32_t bpe = s->bytesPerElement ? s->bytesPerElement : 4;
	uint32_t w = s->width, h = s->height, bpr = s->bytesPerRow;
	if (psrc == 0 || bpe != 4 || s->memory == NULL || w == 0 || h == 0 ||
	    bpr < w * 4 ||
	    (uint64_t)s->offset + (uint64_t)h * bpr > s->memory->getLength()) {
		IOLog("OP2 FB SASCII %s: rejected (src=%p bpe=%u mem=%p %ux%u bpr=%u off=%llu)\n",
		    what, (void *)psrc, bpe, (void *)s->memory, w, h, bpr,
		    (uint64_t)s->offset);
		return;
	}

	/* The GPU wrote this surface; invalidate so we read RAM, not a stale
	 * cache line. Same discipline as the copy path. */
	if (op2_gpu_renders()) {
		op2_civac((vm_offset_t)(psrc + s->offset), (vm_size_t)((uint64_t)h * bpr));
	}

	uint32_t cw = w / OP2_ASCII_COLS;
	uint32_t ch = h / OP2_ASCII_ROWS;
	if (cw == 0) cw = 1;
	if (ch == 0) ch = 1;

	IOLog("OP2 FB SASCII %s: surf %u %ux%u bpr=%u off=%llu nz=%u\n",
	    what, s->id, w, h, bpr, (uint64_t)s->offset, op2_fb_last_nz);

	char line[OP2_ASCII_COLS + 1];
	uint64_t sum_all = 0;
	uint32_t n_all = 0;
	uint32_t gmin = 255, gmax = 0;
	for (uint32_t r = 0; r < OP2_ASCII_ROWS; r++) {
		uint32_t y0 = r * ch;
		uint32_t y1 = y0 + ch - 1;
		if (y1 >= h) y1 = h - 1;
		for (uint32_t c = 0; c < OP2_ASCII_COLS; c++) {
			uint32_t x0 = c * cw;
			uint32_t x1 = x0 + cw - 1;
			if (x1 >= w) x1 = w - 1;
			uint32_t mn = 255, mx = 0;
			uint64_t sum = 0;
			uint32_t cnt = 0;
			/* Every 2nd pixel: a 25-px cell still contains any 2-px
			 * glyph stroke, and it halves the cost of a 2.7 Mpx scan. */
			for (uint32_t y = y0; y <= y1; y += 2) {
				const uint32_t *row = (const uint32_t *)(psrc + s->offset +
				    (uint64_t)y * bpr);
				for (uint32_t x = x0; x <= x1; x += 2) {
					uint32_t l = op2_ascii_lum(row[x]);
					sum += l;
					cnt++;
					if (l < mn) mn = l;
					if (l > mx) mx = l;
				}
			}
			uint32_t mean = cnt ? (uint32_t)(sum / cnt) : 0;
			sum_all += mean;
			n_all++;
			if (mn < gmin) gmin = mn;
			if (mx > gmax) gmax = mx;
			line[c] = ramp[((mx - mn) * 9) / 255];
		}
		line[OP2_ASCII_COLS] = '\0';
		IOLog("OP2 FB SASCII %s r%02u|%s|\n", what, r, line);
	}
	IOLog("OP2 FB SASCII %s: frame min=%u mean=%u max=%u (/255)\n", what,
	    gmin, n_all ? (uint32_t)(sum_all / n_all) : 0, gmax);
}

extern "C" void op2_fb_ascii_panel(const char *tag);

extern "C" void
op2_fb_ascii_panel(const char *tag)
{
	static const char ramp[] = " .:-=+*#%@";
	const char *what = tag ? tag : "?";

	if (op2_fb_instance == NULL || op2_fb_instance->fPixels == 0) {
		IOLog("OP2 FB ASCII %s: no panel buffer\n", what);
		return;
	}

	uint32_t w = op2_fb_instance->fWidth;
	uint32_t h = op2_fb_instance->fHeight;
	if (w < OP2_ASCII_COLS || h < OP2_ASCII_ROWS) {
		IOLog("OP2 FB ASCII %s: panel %ux%u too small\n", what, w, h);
		return;
	}

	const uint32_t *px = (const uint32_t *)op2_fb_instance->fPixels;
	uint32_t stride = op2_fb_instance->fRowBytes / 4;
	if (stride < w) {
		stride = w;
	}
	uint32_t cw = w / OP2_ASCII_COLS;
	uint32_t ch = h / OP2_ASCII_ROWS;
	if (cw == 0) cw = 1;
	if (ch == 0) ch = 1;

	IOLog("OP2 FB ASCII %s: panel %ux%u stride=%u shown=%u nz=%u cw=%u ch=%u\n",
	    what, w, h, stride, op2_fb_last_shown, op2_fb_last_nz,
	    op2_fb_get_last_content_w(), op2_fb_get_last_content_h());

	char line[OP2_ASCII_COLS + 1];
	uint64_t sum_all = 0;
	uint32_t n_all = 0;
	uint32_t gmin = 255, gmax = 0;
	for (uint32_t r = 0; r < OP2_ASCII_ROWS; r++) {
		uint32_t y0 = r * ch;
		uint32_t y1 = y0 + ch - 1;
		if (y1 >= h) y1 = h - 1;
		for (uint32_t c = 0; c < OP2_ASCII_COLS; c++) {
			uint32_t x0 = c * cw;
			uint32_t x1 = x0 + cw - 1;
			if (x1 >= w) x1 = w - 1;
			/*
			 * Scan the WHOLE cell for min/max/mean rather than a
			 * 3x3 cross. The vivo Lock Screen is a white background
			 * with thin dark text, so the only informative value is
			 * the darkest pixel in the cell -- and a sparse cross
			 * misses 2-px glyph strokes entirely.
			 */
			uint32_t mn = 255, mx = 0;
			uint32_t sum = 0, cnt = 0;
			for (uint32_t y = y0; y <= y1; y++) {
				const uint32_t *row = px + (uint64_t)y * stride;
				for (uint32_t x = x0; x <= x1; x++) {
					uint32_t l = op2_ascii_lum(row[x]);
					sum += l;
					cnt++;
					if (l < mn) mn = l;
					if (l > mx) mx = l;
				}
			}
			uint32_t mean = cnt ? (sum / cnt) : 0;
			sum_all += mean;
			n_all++;
			if (mn < gmin) gmin = mn;
			if (mx > gmax) gmax = mx;
			/*
			 * Render DARKNESS, not brightness: 0 = the cell is
			 * uniformly white (blank), 255 = the cell contains
			 * black. Text then reads as dense glyphs on a field of
			 * spaces instead of disappearing into a wall of '@'.
			 */
			line[c] = ramp[((255 - mn) * 9) / 255];
		}
		line[OP2_ASCII_COLS] = '\0';
		IOLog("OP2 FB ASCII %s r%02u|%s|\n", what, r, line);
	}
	IOLog("OP2 FB ASCII %s: frame min=%u mean=%u max=%u (/255)\n", what,
	    gmin, n_all ? (uint32_t)(sum_all / n_all) : 0, gmax);
}

/*
 * Cheap per-attempt brightness probe. Sparse (every 8th pixel) so it can be
 * called on every Home attempt without perturbing timing, but dense enough to
 * separate the states we care about: a white Lock Screen reads ~250, a dark
 * wallpaper or a black/off panel reads near 0. One number per attempt means
 * the log shows whether a press changed the screen even when the heavier
 * ASCII dumps have been evicted from the ring.
 */
extern "C" uint32_t op2_fb_panel_mean(void);

extern "C" uint32_t
op2_fb_panel_mean(void)
{
	if (op2_fb_instance == NULL || op2_fb_instance->fPixels == 0) {
		return 0;
	}
	const uint32_t *px = (const uint32_t *)op2_fb_instance->fPixels;
	uint32_t w = op2_fb_instance->fWidth;
	uint32_t h = op2_fb_instance->fHeight;
	uint32_t stride = op2_fb_instance->fRowBytes / 4;
	if (stride < w) {
		stride = w;
	}
	uint64_t sum = 0;
	uint32_t n = 0;
	for (uint32_t y = 0; y < h; y += 8) {
		const uint32_t *row = px + (uint64_t)y * stride;
		for (uint32_t x = 0; x < w; x += 8) {
			sum += op2_ascii_lum(row[x]);
			n++;
		}
	}
	return n ? (uint32_t)(sum / n) : 0;
}

extern "C" bool op2_fb_is_power_off(void);
extern "C" uint64_t op2_fb_get_last_kick(void);

bool
op2_fb_is_power_off(void)
{
	return (op2_fb_instance != NULL && op2_fb_instance->fPowerOff);
}

uint64_t
op2_fb_get_last_kick(void)
{
	return op2_fb_last_kick;
}

/*
 * Deadline-dump display verdict: proves lit-UI vs black pixels from the log
 * alone (no eyes needed). Samples panel memory directly; lock-free MMIO read.
 */
extern "C" void op2_fb_dump_stats(void);
extern "C" void
op2_fb_dump_stats(void)
{
	/* kprintf-only in here: the deadline dump runs with interrupts
	 * disabled and IOLog asserts there (run177). */
	uint32_t panel_nz = 0, samples = 0;
	uint64_t presents = op2_fb_present_count, kicks = op2_fb_kick_count;
	uint32_t shown = op2_fb_last_shown, w = 0, h = 0;
	uint32_t active_phys = (op2_fb_instance != NULL && op2_fb_instance->fActivePipe != NULL) ?
	    op2_fb_instance->fActivePipe[0x14 / 4] : 0;

	if (op2_fb_instance != NULL && op2_fb_instance->fPixels != 0) {
		w = op2_fb_instance->fWidth;
		h = op2_fb_instance->fHeight;
		const uint32_t *px = (const uint32_t *)op2_fb_instance->fPixels;
		uint64_t total = (uint64_t)w * h;
		for (uint64_t i = 0; i < total && samples < 2000; i += 997) {
			if ((px[i] & 0x00FFFFFFu) != 0) {
				panel_nz++;
			}
			samples++;
		}
	}
	printf("OP2 FB STATS: presents=%llu kicks=%llu shown=%u active_phys=0x%08x direct_phys=0x%08llx panel=%ux%u panel_nz=%u/%u lastnz=%u hwscale=%d hwscale_count=%llu\n",
	    presents, kicks, shown, active_phys, op2_fb_last_direct_phys, w, h, panel_nz, samples, op2_fb_last_nz, (int)op2_fb_hwscale_active, op2_fb_hwscale_count);
	/* Output directly via printf to be captured in persistent ramoops buffer */
	printf("OP2 FB LAST begin rec=%llu size=%u\n",
	    op2_fb_last_pc, (uint32_t)sizeof(op2_fb_last_rec));
	for (uint32_t off = 0; off + 16 <= (uint32_t)sizeof(op2_fb_last_rec); off += 16) {
		printf("OP2 FB LAST %u: %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
		    off,
		    op2_fb_last_rec[off+0], op2_fb_last_rec[off+1],
		    op2_fb_last_rec[off+2], op2_fb_last_rec[off+3],
		    op2_fb_last_rec[off+4], op2_fb_last_rec[off+5],
		    op2_fb_last_rec[off+6], op2_fb_last_rec[off+7],
		    op2_fb_last_rec[off+8], op2_fb_last_rec[off+9],
		    op2_fb_last_rec[off+10], op2_fb_last_rec[off+11],
		    op2_fb_last_rec[off+12], op2_fb_last_rec[off+13],
		    op2_fb_last_rec[off+14], op2_fb_last_rec[off+15]);
	}
	printf("OP2 FB LAST end\n");
}

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
		return false;
	}
	fTask = owningTask;
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService *provider)
{
	fFB = OSDynamicCast(AppleCLCD, provider);
	if (fFB == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fFB->addClient(this);
	return true;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	if (fFB != NULL) {
		fFB->removeClient(this);
		IOLockLock(fFB->fLock);
		mach_port_t old = fPort;
		fPort = MACH_PORT_NULL;
		IOLockUnlock(fFB->fLock);
		if (old != MACH_PORT_NULL) {
			releaseNotificationPort(old);
		}
	}
	terminate();
	return kIOReturnSuccess;
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, __unused UInt32 type,
    __unused io_user_reference_t refCon)
{
	mach_port_t old;
	IOLockLock(fFB->fLock);
	old = fPort;
	fPort = port;
	IOLockUnlock(fFB->fLock);
	if (old != MACH_PORT_NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

/* Called with the framebuffer lock held. */
void
IOMobileFramebufferUserClient::notify(uint32_t type, const uint64_t *values, uint32_t count)
{
	OSAsyncReference64 ref;

	if (type >= OP2_FB_NOTIFY_TYPES || fFunc[type] == 0 || fPort == MACH_PORT_NULL) {
		op2_fb_notify_skip++;
		return;
	}
	op2_fb_notify_sent++;
	bzero(ref, sizeof(ref));
	setAsyncReference64(ref, fPort, (mach_vm_address_t)fFunc[type], fRefcon[type], fTask);
	sendAsyncResult64WithOptions(ref, kIOReturnSuccess, (io_user_reference_t *)values, count,
	    kIOUserNotifyOptionCanDrop);
}

static uint64_t op2_fb_logged;        /* selectors already logged (< 64) */

IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	IOReturn ret = kIOReturnSuccess;
	uint64_t out[2] = { 0, 0 };
	uint32_t outCount = 0;

	if (args->structureOutputDescriptor == NULL && args->structureOutput != NULL) {
		bzero(args->structureOutput, args->structureOutputSize);
	}

	switch (selector) {
	case kOP2FBDebugCopyPanel: {
		/* screenshots without the render server: copy the scanout buffer (BGRA, fWidth x fHeight, fRowBytes) */
		uint64_t len = (uint64_t)fFB->fHeight * fFB->fRowBytes;
		if (fFB->fPixels == 0) {
			ret = kIOReturnNotReady;
		} else if (args->structureOutputDescriptor != NULL) {
			IOMemoryDescriptor *md = args->structureOutputDescriptor;
			if (md->getLength() < len) {
				ret = kIOReturnNoSpace;
			} else if ((ret = md->prepare()) == kIOReturnSuccess) {
				md->writeBytes(0, (const void *)fFB->fPixels, len);
				md->complete();
				args->structureOutputDescriptorSize = (uint32_t)len;
			}
		} else {
			ret = kIOReturnNoSpace;
		}
		out[0] = fFB->fWidth;
		out[1] = fFB->fRowBytes;
		outCount = 2;
		break;
	}
	case kOP2FBGetLayerDefaultSurface:
		out[0] = op2_surface_port_in_task(fFB->fSurface, fTask);
		outCount = 1;
		break;
	case kOP2FBSwapBegin:
		op2_fb_begin_count++;
		IOLockLock(fFB->fLock);
		out[0] = ++fFB->fSwapID;
		IOLockUnlock(fFB->fLock);
		outCount = 1;
		break;
	case kOP2FBSwapEnd: {
		uint8_t rec[OP2_FB_SWAP_REC_SIZE];
		bzero(rec, sizeof(rec));
		if (args->structureInputDescriptor != NULL ||
		    args->structureInputSize < 0x278) {
			op2_fb_end_bad++;
			if (args->structureInputDescriptor != NULL) {
				op2_fb_end_desc++;
			}
			ret = kIOReturnBadArgument;
			break;
		}
		uint32_t cplen = args->structureInputSize < sizeof(rec) ? (uint32_t)args->structureInputSize : (uint32_t)sizeof(rec);
		memcpy(rec, args->structureInput, cplen);
		op2_fb_end_ok++;
		fFB->swap(rec);
		break;
	}
	case kOP2FBGetID:
		out[0] = 1;
		outCount = 1;
		break;
	case kOP2FBGetDisplaySize:
		/*
		 * On iPhone 6 Plus (n56ap), UIKit renders at 3x Retina (1242x2208).
		 * Reporting 1242x2208 matches native n56ap display geometry and
		 * prevents CoreAnimation from dropping [1242x2208] render surfaces.
		 */
		out[0] = 1242;
		out[1] = 2208;
		outCount = 2;
		break;
	case kOP2FBRequestPowerChange:
		if (args->scalarInputCount >= 1) {
			bool off = args->scalarInput[0] == 0;
			static int sKeepOn = -1;
			if (sKeepOn == -1) {
				sKeepOn = 1;
				PE_parse_boot_argn("op2fb_keepon", &sKeepOn, sizeof(sKeepOn));
			}
			if (sKeepOn != 0 && off) {
				IOLog("OP2 FB: userland display sleep requested (op2fb_keepon active, panel stays on)\n");
				break;
			}
			IOLockLock(fFB->fLock);
			if (off != fFB->fPowerOff) {
				fFB->fPowerOff = off;
				fFB->fFadeStep = 0;
				fFB->fDirty = true;     /* on: redraw the latest frame */
			}
			IOLockUnlock(fFB->fLock);
			IOLog("OP2 FB: display %s\n", off ? "off" : "on");
		}
		break;
	case kOP2FBIsMainDisplay:
		out[0] = 1;
		outCount = 1;
		break;
	case kOP2FBGetDotPitch:
		out[0] = OP2_FB_DOT_PITCH;
		outCount = 1;
		break;
	case kOP2FBSurfaceIsReplaceable:
		out[0] = 1;
		outCount = 1;
		break;
	case kOP2FBSupportedFrameInfo:
		if (args->scalarInputCount >= 1 && args->scalarInput[0] > 0) {
			ret = kIOReturnBadArgument;
			break;
		}
		out[0] = 1; /* 1 mode supported */
		outCount = 1;
		if (args->structureOutput != NULL && args->structureOutputSize >= 64) {
			uint32_t *fi = (uint32_t *)args->structureOutput;
			fi[0] = 1242;                 /* Retina logical display width */
			fi[1] = 2208;                 /* Retina logical display height */
			fi[2] = 60;                   /* refresh rate 60 Hz */
			fi[3] = 0;                    /* flags */
			fi[4] = OP2_FB_FORMAT_BGRA;   /* format */
			fi[5] = 1242 * 4;             /* 4968 */
		}
		break;
	case kOP2FBChangeFrameInfo:
		ret = kIOReturnSuccess;
		break;
	case kOP2FBNotifications:
		if (args->scalarInputCount >= 3 && args->scalarInput[2] < OP2_FB_NOTIFY_TYPES) {
			uint32_t type = (uint32_t)args->scalarInput[2];
			bool changed = (fFunc[type] != args->scalarInput[0]);
			IOLockLock(fFB->fLock);
			fFunc[type] = args->scalarInput[0];
			fRefcon[type] = args->scalarInput[1];
			IOLockUnlock(fFB->fLock);
			if (changed) {
				/* backboardd flaps these thousands of times per
				 * run (type 5 on/off per commit); log the first
				 * 8 so the 260KB ring keeps the TL history. */
				static int op2_fb_note_logged = 0;
				if (op2_fb_note_logged < 8) {
					char name[32];
					op2_fb_note_logged++;
					proc_selfname(name, sizeof(name));
					IOLog("OP2 FB: %s notifications type %u %s\n",
					    name, type,
					    args->scalarInput[0] ? "on" : "off");
				}
			}
		}
		break;
	case kOP2FBSwapWait: {
		/* (swap token, timeout, flags): block until the frame for this
		 * token has been copied out of the render server's buffer, so it
		 * cannot start drawing into memory we are still reading. */
		uint64_t want = args->scalarInputCount >= 1 ? args->scalarInput[0] : 0;
		static uint32_t sWaitLogged = 0;
		if (sWaitLogged < 6) {
			sWaitLogged++;
			IOLog("OP2 FB: SwapWait(%llu, %llu, %llu) ended=%u done=%u\n", want,
			    args->scalarInputCount >= 2 ? args->scalarInput[1] : 0,
			    args->scalarInputCount >= 3 ? args->scalarInput[2] : 0,
			    fFB->fLastSwapEndID, fFB->fCompletedSwapID);
		}
		if (!fFB->fSwapWaitEnabled || want == 0) {
			break;
		}
		uint32_t w = (uint32_t)want;
		IOLockLock(fFB->fLock);
		int32_t ahead = (int32_t)(fFB->fLastSwapEndID - w);
		if (ahead >= 0 && ahead < 16 && (int32_t)(w - fFB->fCompletedSwapID) > 0) {
			uint64_t deadline = 0;
			clock_interval_to_deadline(50, kMillisecondScale, &deadline);
			op2_fb_swapwait_waits++;
			while ((int32_t)(w - fFB->fCompletedSwapID) > 0) {
				if (IOLockSleepDeadline(fFB->fLock, &fFB->fCompletedSwapID,
				    deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
					op2_fb_swapwait_timeouts++;
					break;
				}
			}
		}
		IOLockUnlock(fFB->fLock);
		break;
	}
	default:
		break;
	}

	for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = i < outCount ? out[i] : 0;
	}
	static uint64_t op2_fb_logged_high = 0;
	bool should_log = false;
	if (selector < 64) {
		if (!(op2_fb_logged & (1ULL << selector))) {
			op2_fb_logged |= 1ULL << selector;
			should_log = true;
		}
	} else if (selector < 128) {
		uint32_t bit = selector - 64;
		if (!(op2_fb_logged_high & (1ULL << bit))) {
			op2_fb_logged_high |= 1ULL << bit;
			should_log = true;
		}
	}
	if (should_log) {
		char name[32];
		proc_selfname(name, sizeof(name));
		IOLog("OP2 FB: %s sel %u in %u/%u out %u/%u -> 0x%x\n", name, selector,
		    args->scalarInputCount, args->structureInputSize,
		    args->scalarOutputCount, args->structureOutputSize, ret);
	}
	return ret;
}
#endif /* ARM64_BOARD_CONFIG_MSM8994 || ARM64_BOARD_CONFIG_MSM8916 */
