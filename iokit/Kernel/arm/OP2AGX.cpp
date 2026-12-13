/*
 * OP2AGX.cpp - user client for the AGX accelerator stub (MSM8916).
 *
 * Why this exists
 * ---------------
 * The Metal driver for the A8 identity is AGXMetalA8, and its binary lives in
 * the dyld shared cache rather than on disk. Its own strings name the kernel
 * contract it expects:
 *
 *     acceleratorPort
 *     IOConnectCallStructMethod method:%u for:%s
 *     getDriverInfo
 *     *** Could not query driver information from the KMD
 *
 * and the call site, read out of the cache at 0x1a16ff074, is exact:
 *
 *     mov w8, #0x1c8        ; 456-byte reply
 *     str x8, [sp, #0x38]   ; size pointer
 *     add x4, sp, #0x50     ; output buffer
 *     add x5, sp, #0x38
 *     mov x0, x19           ; connection
 *     mov x2, #0            ; no input
 *     mov x3, #0
 *     mov w1, #0xb          ; selector 11 = getDriverInfo
 *     bl  IOConnectCallStructMethod
 *     cbnz w0, <log "*** Could not query driver information from the KMD">
 *     ldrb w8, [sp, #0x134] ; 0x134 - 0x50 = 0xE4
 *     cbz  w8, <log checkDeviceConnectionSanity line 70>
 *
 * 0xE4 is the only byte of the reply the function tests, and a zero there is a
 * hard failure, so a zeroed answer can never get past it. This client sets
 * exactly that byte and leaves the rest zero, so the next complaint still
 * names a real field.
 *
 * It touches no hardware, allocates nothing and has no timer, so the worst
 * failure mode is that the driver rejects the answers and logs why.
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8916)

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <sys/proc.h>
#include <string.h>

#include "OP2AGX.h"
#include "OP2KMD.h"
#include "OP2GPU8916.h"

/*
 * b514 -- F4b-2a. The name -> program table lives in OP2GPU8916.cpp next to the
 * ir3 programs it selects, because the table's values ARE those programs and a
 * second copy of the names anywhere else would be a place for them to drift.
 */
extern "C" int op2_c3_fs_select(const char *name);
extern "C" uint32_t op2_c3_fs_expect(void);
extern "C" const char *op2_c3_fs_name(void);
/* b515 -- which copy of the program carries the selection, and the sentinel. */
extern "C" void op2_c3_fs_where(uint32_t where);
extern "C" void op2_c3_fs_arm(bool armed);
/*
 * b555 -- one tick per SUB_SHADED submission. The flip that moves the FS's
 * declared address is counted here rather than in drawInto() because the
 * b532 fill draws are nested inside an arm's own drawInto with the arm flag
 * still set: a counter there would count up to 160 draws for one arm.
 */
extern "C" void op2_c3_fs_arm_tick(void);
/*
 * b554 -- the name WITHOUT the draw. The plugin has to be able to say which
 * program it wants before the first draw of the boot, because b553 measured
 * that the first draw is where the program is decided. Select-without-drawing
 * is the only shape of that request the kernel can accept.
 */
extern "C" int op2_c3_fs_declare(const char *name);
/*
 * b588 -- THE DRAW LOCK, taken by the ENTRY POINT rather than by drawSurface.
 *
 * The name has to be inside the lock with the draw: b587 logged the sweep's
 * `b584 C arm 20` between the framebuffer's own control draw and its surface
 * draw, i.e. one thread's `gOP2FsWhere` was rewritten while another thread was
 * inside drawSurface() using it. Taking the lock here covers the name and the
 * draw as one unit; drawSurface() refuses to run without it.
 */
extern "C" bool op2_gpu8916_draw_begin(void);
extern "C" void op2_gpu8916_draw_end(void);
/*
 * b651 -- M6.3's two new couplings, both declared where a reader will look for
 * the draw's other dependencies. `op2_gpu8916_client_quad` sets one draw's
 * geometry; `op2_fb_band_target` names the surface the compositor actually
 * shows, because the submission cannot carry an id (see its own comment).
 */
extern "C" void op2_gpu8916_client_quad(float w, float h);
extern "C" uint32_t op2_fb_band_target(void);

OSDefineMetaClassAndStructors(OP2AGXUserClient, IOUserClient);

bool
OP2AGXUserClient::initWithTask(task_t owningTask, void *securityToken,
    UInt32 type, OSDictionary *properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityToken, type,
	    properties)) {
		return false;
	}
	/*
	 * A client that opens and calls nothing is a different defect from a
	 * client that never opens, and without this line the log cannot tell
	 * them apart: both would show zero "sel" lines.
	 */
	IOLog("OP2 AGX: user client opened (type=%u)\n", (unsigned)type);
	return true;
}

IOReturn
OP2AGXUserClient::clientClose(void)
{
	IOLog("OP2 AGX: user client closed\n");
	terminate();
	return kIOReturnSuccess;
}

/* One line per selector the first time it is used, plus a count thereafter. */
static uint64_t op2_agx_seen;
static uint32_t op2_agx_calls;

/*
 * ORDERED TRACE (b489).
 *
 * The first-occurrence log below cannot answer "which call failed". It records
 * each selector once, so a second call to the same selector with different
 * arguments is invisible -- and the return code was never recorded at all.
 *
 * MTLIOAccelDevice's -initWithAcceleratorPort: makes a short fixed sequence
 * (IOServiceOpen type=1, then a 16-byte owner name, then a 600-byte reply) and
 * then returns nil. The order and the rc are the entire question, so the first
 * few dozen calls are logged in full, in order, with their results.
 */
#define OP2_AGX_TRACE 96
static uint32_t op2_agx_trace;

/*
 * Our own ABI (OP2KMD.h). Kept separate from the AGX path above because the
 * two have opposite purposes: the AGX selectors are answered to LEARN what
 * Apple's driver wants, these are answered to SERVE our own plugin. Mixing
 * them would mean one day changing a field for a probe and breaking the
 * renderer.
 */
static IOReturn
op2_kmd_get_info(IOExternalMethodArguments *args)
{
	struct op2_kmd_info info;
	OP2GPU8916::Info   g;

	if (args->structureOutput == NULL ||
	    args->structureOutputSize < sizeof(info)) {
		IOLog("OP2 KMD: GET_INFO needs %u bytes of output, got %u\n",
		    (unsigned)sizeof(info),
		    (unsigned)args->structureOutputSize);
		return kIOReturnBadArgument;
	}

	memset(&info, 0, sizeof(info));
	info.version   = OP2_KMD_VERSION;
	info.max_fence = 0xffffffffu;

	if (OP2GPU8916::getInfo(&g)) {
		info.ring_phys  = g.ringPhys;
		info.ring_dwords = g.ringBytes / 4;
		info.gpu_id     = g.hwVersion;
		if (g.ringUp) {
			info.flags |= OP2_KMD_F_RING_UP;
		}
		info.flags |= OP2_KMD_F_SMMU_BYPASS;
	}

	memcpy(args->structureOutput, &info, sizeof(info));
	IOLog("OP2 KMD: GET_INFO ver=%u gpu=0x%08x ring=%u dw @0x%llx "
	    "flags=0x%x\n",
	    info.version, info.gpu_id, info.ring_dwords,
	    (unsigned long long)info.ring_phys, info.flags);
	return kIOReturnSuccess;
}

static IOReturn
op2_kmd_log(IOExternalMethodArguments *args)
{
	const struct op2_kmd_log *in = (const struct op2_kmd_log *)args->structureInput;
	char buf[201];
	uint32_t n;

	if (in == NULL || args->structureInputSize < 8) {
		return kIOReturnBadArgument;
	}
	n = in->len;
	if (n > sizeof(buf) - 1) {
		n = sizeof(buf) - 1;
	}
	memcpy(buf, in->msg, n);
	buf[n] = '\0';
	/* Strip a trailing newline; IOLog adds its own. */
	while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) {
		buf[--n] = '\0';
	}
	IOLog("OP2 METAL: %s\n", buf);
	return kIOReturnSuccess;
}

/*
 * F4, first increment (docs/11 §8): a fill that proves the plumbing.
 *
 * The verdict is printed as a fraction, not as a flag. "ok 1" on its own has
 * been wrong in both directions in this project: a submission that never ran
 * and a fill that landed in the wrong place both look like success until the
 * read-back is counted. So the line carries fences landed / 4, wrong / words,
 * the first dword, the surface's physical address and the time.
 */
static IOReturn
op2_kmd_submit(IOExternalMethodArguments *args)
{
	struct op2_kmd_submit in;
	struct op2_kmd_submit_out out;
	OP2GPU8916::FillResult r;
	bool ok = false;
	/* b515 -- a refusal is a successful call with a refusal status. */
	bool refused = false;
	/* b588 -- set when this call holds the draw lock; released at done:. */
	bool locked = false;

	if (args->structureInput == NULL ||
	    args->structureInputSize < sizeof(in)) {
		IOLog("OP2 KMD: SUBMIT needs %u bytes of input, got %u\n",
		    (unsigned)sizeof(in),
		    (unsigned)args->structureInputSize);
		return kIOReturnBadArgument;
	}
	memcpy(&in, args->structureInput, sizeof(in));
	if (in.version != OP2_KMD_VERSION) {
		IOLog("OP2 KMD: SUBMIT version %u, want %u\n",
		    (unsigned)in.version, (unsigned)OP2_KMD_VERSION);
		return kIOReturnBadArgument;
	}

	memset(&out, 0, sizeof(out));
	out.version = OP2_KMD_VERSION;

	/*
	 * b554 -- F4b-2a, THE NAME ALONE.
	 *
	 * b553 proved the program is decided by the page's content at the FIRST
	 * draw of the boot, and b552 proved that draw is 65 draws before the
	 * first submission that carried a name. So a name that can only travel
	 * inside a draw is a name that always arrives too late -- that is the
	 * lifecycle defect, and this branch is the whole fix for it.
	 *
	 * There is deliberately no surface, no draw and no arm here: this call
	 * must be safe to make at +load, before the plugin has a device, a
	 * queue or a texture. It refuses an unknown name by name, exactly as
	 * SUB_SHADED does, and leaves the selection untouched on a refusal.
	 */
	if (in.kind == OP2_KMD_SUB_DECLARE) {
		int d;

		locked = op2_gpu8916_draw_begin();
		in.fsName[sizeof(in.fsName) - 1] = '\0';
		d = op2_c3_fs_declare(in.fsName);
		out.ok     = (d >= 0) ? 1u : 0u;
		out.status = (d >= 0) ? 0u : kIOReturnNotFound;
		/*
		 * b554 -- BOTH FLAGS, AND THE SUCCESS ONE IS NOT OPTIONAL.
		 *
		 * The tail of this function returns kIOReturnSuccess only when
		 * `ok || refused`. A declare sets neither `landed` nor any of
		 * the fill/draw results, so `ok` is false by default -- and a
		 * SUCCESSFUL declare would then have returned kIOReturnError,
		 * which is the b515 trap running in the other direction: IOKit
		 * does not copy the structure output back on an error return,
		 * so the plugin would have read out.ok 0 / status 0x0 for a
		 * declare that worked. `ok` is set from the same expression
		 * that sets out.ok so the two cannot disagree.
		 *
		 * `refused` stays what it was for SUB_SHADED: a refusal is a
		 * successful call whose request was refused, reported in
		 * out.status rather than by the method result.
		 */
		ok      = (d >= 0);
		refused = (d < 0);
		goto done;
	}

	/*
	 * b650 -- M6.3: THE CLIENT'S GEOMETRY, CARRIED AND RECORDED, NOT DRAWN.
	 *
	 * The client's quad has never been submitted. b649 recorded its SHAPE --
	 * 4 vertices, stride 64, position float4 at offset 0, indices 0 1 2 2 3 0,
	 * viewport 1242x2208 -- but not its VALUES, because the plugin's float log
	 * truncates at eight floats and vertex 0 alone fills them.
	 *
	 * This branch answers exactly one question: do the client's bytes survive
	 * the trip. It draws nothing, so a wrong colour cannot be blamed on the
	 * transport and a correct transport cannot be claimed from a colour. Every
	 * vertex is logged as raw dwords -- hex, not %f, because the kernel has no
	 * FP and a float format here would be a second assumption -- so the host
	 * decodes the numbers the client actually wrote.
	 *
	 * `out.vGot`/`out.iGot` are the readback of that question from the kernel's
	 * side. If the plugin says it sent 256 and these say 0, the wire is the
	 * defect; if both say 256, the wire is proven and anything wrong later is
	 * the stream.
	 */
	if (in.kind == OP2_KMD_SUB_QUAD) {
		uint8_t  vbuf[OP2_KMD_VMAX_BYTES];
		uint8_t  ibuf[OP2_KMD_IMAX_BYTES];
		uint32_t vb = in.vBytes;
		uint32_t ib = in.iBytes;
		uint32_t stride = in.vStride;
		uint32_t v;

		if (vb > OP2_KMD_VMAX_BYTES) {
			vb = OP2_KMD_VMAX_BYTES;
		}
		if (ib > OP2_KMD_IMAX_BYTES) {
			ib = OP2_KMD_IMAX_BYTES;
		}
		if (stride > OP2_KMD_VMAX_STRIDE) {
			stride = OP2_KMD_VMAX_STRIDE;
		}
		memset(vbuf, 0, sizeof(vbuf));
		memset(ibuf, 0, sizeof(ibuf));
		if (vb != 0U) {
			memcpy(vbuf, in.vData, vb);
		}
		if (ib != 0U) {
			memcpy(ibuf, in.iData, ib);
		}
		out.vGot   = vb;
		out.iGot   = ib;
		out.ok     = 1u;
		out.status = 0u;
		ok = true;

		IOLog("OP2 KMD: b650 QUAD -- client geometry arrived: vCount %u "
		    "vStride %u vBytes %u (clamped %u) iCount %u iBytes %u "
		    "(clamped %u); stride 0 or bytes short of a whole vertex "
		    "prints fewer than four\n",
		    (unsigned)in.vCount, (unsigned)in.vStride,
		    (unsigned)in.vBytes, (unsigned)vb,
		    (unsigned)in.iCount, (unsigned)in.iBytes, (unsigned)ib);
		for (v = 0; v < OP2_KMD_VMAX_VERTS; v++) {
			uint32_t w[16];
			uint32_t n = stride / 4U;

			if (stride == 0U || (v + 1U) * stride > vb) {
				break;
			}
			if (n > 16U) {
				n = 16U;
			}
			memcpy(w, vbuf + v * stride, n * 4U);
			IOLog("OP2 KMD: b650 QUAD v%u %08x %08x %08x %08x %08x "
			    "%08x %08x %08x\n", (unsigned)v,
			    w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
			if (n > 8U) {
				IOLog("OP2 KMD: b650 QUAD v%u %08x %08x %08x "
				    "%08x %08x %08x %08x %08x\n", (unsigned)v,
				    w[8], w[9], w[10], w[11],
				    w[12], w[13], w[14], w[15]);
			}
		}
		{
			uint16_t ix[6];

			memcpy(ix, ibuf, ib < sizeof(ix) ? ib : sizeof(ix));
			IOLog("OP2 KMD: b650 QUAD indices %u %u %u %u %u %u\n",
			    (unsigned)ix[0], (unsigned)ix[1], (unsigned)ix[2],
			    (unsigned)ix[3], (unsigned)ix[4], (unsigned)ix[5]);
		}

		/*
		 * b651 -- AND NOW DRAW IT.
		 *
		 * The extent is taken from the vertices themselves, not assumed
		 * from the viewport: if the client's quad were smaller than the
		 * viewport, drawing the viewport would be a claim about the
		 * client that this boot has not measured. `min` is carried
		 * because the geometry writer has no origin offset -- a quad
		 * that does not start at (0,0) cannot be expressed by it, and
		 * that limitation has to be visible rather than silently
		 * producing a shifted rectangle.
		 *
		 * The measurement window stays 64x64, as the band's does. The
		 * geometry covers the viewport, so `outside` will be 1 BY
		 * CONSTRUCTION here; it is the proof the draw wrote beyond the
		 * window, not a fault.
		 */
		{
			OP2GPU8916::DrawResult d;
			float fx[OP2_KMD_VMAX_VERTS], fy[OP2_KMD_VMAX_VERTS];
			float x0 = 0.0f, y0 = 0.0f, w = 0.0f, h = 0.0f;
			uint32_t tgt;
			uint32_t nv = 0U;
			uint32_t bits[4];

			for (v = 0; v < OP2_KMD_VMAX_VERTS; v++) {
				float p[2];

				if (stride < 8U || (v + 1U) * stride > vb) {
					break;
				}
				memcpy(p, vbuf + v * stride, sizeof(p));
				fx[v] = p[0];
				fy[v] = p[1];
				nv++;
			}
			if (nv != 0U) {
				x0 = fx[0];
				y0 = fy[0];
				w = fx[0];
				h = fy[0];
				for (v = 1U; v < nv; v++) {
					if (fx[v] < x0) x0 = fx[v];
					if (fy[v] < y0) y0 = fy[v];
					if (fx[v] > w)  w  = fx[v];
					if (fy[v] > h)  h  = fy[v];
				}
				w -= x0;
				h -= y0;
			}
			/*
			 * Bits, not decimals: the kernel has no FP, so a %f here
			 * would be a second assumption. The host decodes.
			 */
			memcpy(&bits[0], &x0, 4);
			memcpy(&bits[1], &y0, 4);
			memcpy(&bits[2], &w, 4);
			memcpy(&bits[3], &h, 4);
			IOLog("OP2 KMD: b651 QUAD extent x0 0x%08x y0 0x%08x "
			    "w 0x%08x h 0x%08x (float bits) from %u verts\n",
			    bits[0], bits[1], bits[2], bits[3], (unsigned)nv);

			/*
			 * b652 -- LATCH BEFORE THE CHECK, NOT AFTER IT.
			 *
			 * b651 latched, checked the target, and cleared on the
			 * refusal path, so the rectangle measured above was
			 * thrown away because the DESTINATION was not ready. That
			 * conflates "the geometry is wrong" with "it is too
			 * early", and b651 measured the second: the client
			 * submits 3952 lines before this boot's first present.
			 *
			 * So the latch survives the refusal and the draw happens
			 * at the present site (op2_gpu8916_client_quad_draw).
			 */
			op2_gpu8916_client_quad(w, h);

			tgt = op2_fb_band_target();
			if (tgt == 0U) {
				IOLog("OP2 KMD: b652 QUAD -- NO DRAW YET: nothing "
				    "has been presented, so there is no surface "
				    "to draw into. The extent above is LATCHED, "
				    "not discarded -- it will be drawn at the "
				    "first present\n");
				goto done;
			}
			if (nv < 3U || w <= 0.0f || h <= 0.0f) {
				/* No area: disarm, or the present site draws a
				 * degenerate quad every boot. */
				op2_gpu8916_client_quad(0.0f, 0.0f);
				IOLog("OP2 KMD: b652 QUAD -- NO DRAW: %u vertices "
				    "give no area\n", (unsigned)nv);
				goto done;
			}

			locked = op2_gpu8916_draw_begin();
			memset(&d, 0, sizeof(d));
			ok = OP2GPU8916::drawSurface(tgt, 64U, &d);
			/* One draw: cleared on both paths, the b560 reason. */
			op2_gpu8916_client_quad(0.0f, 0.0f);

			out.ok       = ok ? 1u : 0u;
			out.landed   = d.landed;
			out.changed  = d.changed;
			out.total    = d.total;
			out.first    = d.first;
			out.outside  = d.outside;
			out.minRow   = d.minRow;
			out.maxRow   = d.maxRow;
			out.minCol   = d.minCol;
			out.maxCol   = d.maxCol;
			out.tailWait = d.tailWait;
			out.tailZpass = d.tailZpass;
			out.tailFlush = d.tailFlush;
			IOLog("OP2 KMD: b651 QUAD -> surface %u fences %u/4 "
			    "changed %u/%u first 0x%08x outside %u "
			    "r%u-%u c%u-%u tail %u/%u/%u\n",
			    (unsigned)tgt, (unsigned)d.landed,
			    (unsigned)d.changed, (unsigned)d.total,
			    (unsigned)d.first, (unsigned)d.outside,
			    (unsigned)d.minRow, (unsigned)d.maxRow,
			    (unsigned)d.minCol, (unsigned)d.maxCol,
			    (unsigned)d.tailWait, (unsigned)d.tailZpass,
			    (unsigned)d.tailFlush);
		}
		goto done;
	}

	if (in.kind == OP2_KMD_SUB_DRAW || in.kind == OP2_KMD_SUB_SHADED) {
		OP2GPU8916::DrawResult d;
		int fsIdx = 0;
		/*
		 * b588 -- the name and the draw are one critical section.
		 */
		locked = op2_gpu8916_draw_begin();

		/*
		 * b514 -- F4b-2a. The fragment name selects the program. A name
		 * the table does not carry is refused HERE, before any state is
		 * touched, and it is refused by name in the log. Defaulting to
		 * entry 0 would make a typo look exactly like a working mapping,
		 * which is the one failure this rung exists to exclude.
		 */
		if (in.kind == OP2_KMD_SUB_SHADED) {
			in.fsName[sizeof(in.fsName) - 1] = '\0';
			in.vsName[sizeof(in.vsName) - 1] = '\0';
			fsIdx = op2_c3_fs_select(in.fsName);
			if (fsIdx < 0) {
				IOLog("OP2 KMD: F4b-2a name \"%s\" is not in the "
				    "program table -- REFUSING, not defaulting "
				    "(vs \"%s\")\n", in.fsName, in.vsName);
				out.ok = 0;
				out.status = kIOReturnNotFound;
				/*
				 * b515 -- RETURN SUCCESS FOR A REFUSAL.
				 *
				 * b514 returned kIOReturnError here and the
				 * plugin never saw the status: IOKit does not
				 * copy the structure output back when the
				 * method returns an error, so `out` arrived
				 * all zeros and the plugin reported
				 * "ACCEPTED (WRONG -- the table defaulted)"
				 * for a refusal that was correct. The call
				 * itself SUCCEEDED -- the request was
				 * refused, and out.status is where a refused
				 * request is reported. So the refusal flag,
				 * not the return code, carries it.
				 */
				refused = true;
				goto done;
			}
			op2_c3_fs_where(in.fsWhere);
			op2_c3_fs_arm(true);
			op2_c3_fs_arm_tick();
		}

		memset(&d, 0, sizeof(d));
		ok = OP2GPU8916::drawSurface(in.surface_id, in.words, &d);
		out.ok       = ok ? 1u : 0u;
		out.landed   = d.landed;
		out.words    = 0;
		out.wrong    = 0;
		out.first    = d.first;
		out.us       = d.us;
		out.phys     = d.phys;
		out.box      = d.box;
		out.total    = d.total;
		out.changed  = d.changed;
		out.outside  = d.outside;
		out.minRow   = d.minRow;
		out.maxRow   = d.maxRow;
		out.minCol   = d.minCol;
		out.maxCol   = d.maxCol;
		out.ctlLanded  = d.ctlLanded;
		out.ctlChanged = d.ctlChanged;
		out.ctlTotal   = d.ctlTotal;
		out.ctlFirst   = d.ctlFirst;
		out.tailWait   = d.tailWait;
		out.tailZpass  = d.tailZpass;
		out.tailFlush  = d.tailFlush;
		out.status   = ok ? 0u : kIOReturnError;

		/*
		 * The verdict in one line, and it is the footprint rather than
		 * a colour: a draw changes box*box dwords at the surface's
		 * stride and nothing outside them. `outside 1` invalidates the
		 * rest, so it is printed next to the count and not after it.
		 */
		IOLog("OP2 KMD: draw id %u box %u -> ok %u fences %u/4 "
		    "changed %u/%u box r%u-%u c%u-%u outside %u first 0x%08x "
		    "phys 0x%llx %u us\n",
		    (unsigned)in.surface_id, (unsigned)d.box, (unsigned)out.ok,
		    (unsigned)d.landed, (unsigned)d.changed, (unsigned)d.total,
		    (unsigned)d.minRow, (unsigned)d.maxRow,
		    (unsigned)d.minCol, (unsigned)d.maxCol,
		    (unsigned)d.outside, (unsigned)d.first,
		    (unsigned long long)d.phys, (unsigned)d.us);
		IOLog("OP2 KMD: control fences %u/4 changed %u/%u first "
		    "0x%08x\n", (unsigned)d.ctlLanded,
		    (unsigned)d.ctlChanged, (unsigned)d.ctlTotal,
		    (unsigned)d.ctlFirst);
		/*
		 * b505 -- the tail ladder, as one word the runner can count:
		 * `tail wait zpass flush`. Any of the three being 0 names the
		 * packet the CP stopped at, because a fence behind a waiting
		 * packet only lands if that packet retired.
		 */
		IOLog("OP2 KMD: draw tail wait %u zpass %u flush %u\n",
		    (unsigned)d.tailWait, (unsigned)d.tailZpass,
		    (unsigned)d.tailFlush);

		/*
		 * b514 -- the F4b-2a verdict, and it is a COMPARISON rather than
		 * a colour report: the program placed at the FS offset predicts
		 * `expect`, and the dword that came back is either that or not.
		 * A program that was placed but never executed cannot pass by
		 * finding the right value already in memory, because the target
		 * is prefilled and the two programs disagree.
		 */
		if (in.kind == OP2_KMD_SUB_SHADED) {
			/*
			 * b515 -- THE VALUE IS NOT THE VERDICT; THE WRITE IS.
			 *
			 * b514 compared `first` alone and printed MATCH for
			 * fo0 on a submission that wrote nothing: the box
			 * already held 0xffffffff from the draw before it, so
			 * the right value was there to be found. A read-back
			 * that can pass without being written is not a
			 * measurement of the program. `changed` is now part of
			 * the test, and the case where the value is right but
			 * nothing was written gets its own label instead of
			 * being folded into MATCH.
			 */
			bool wrote = (d.changed > 0U);
			bool right = (d.first == op2_c3_fs_expect());

			IOLog("OP2 KMD: F4b-2a fs \"%s\" prog %d where %u "
			    "expect 0x%08x -> first 0x%08x changed %u/%u %s "
			    "(vs \"%s\")\n",
			    op2_c3_fs_name(), fsIdx, (unsigned)in.fsWhere,
			    op2_c3_fs_expect(), (unsigned)d.first,
			    (unsigned)d.changed, (unsigned)d.total,
			    (wrote && right) ? "MATCH" :
			    (right ? "MATCH-WITHOUT-A-WRITE" : "MISMATCH"),
			    in.vsName);
		}
		goto done;
	}

	if (in.kind != OP2_KMD_SUB_FILL) {
		IOLog("OP2 KMD: SUBMIT kind %u not implemented\n",
		    (unsigned)in.kind);
		out.status = kIOReturnUnsupported;
		goto done;
	}

	memset(&r, 0, sizeof(r));
	locked = op2_gpu8916_draw_begin();
	ok = OP2GPU8916::fillSurface(in.surface_id, in.offset, in.words,
	    in.pattern, &r);
	out.ok     = ok ? 1u : 0u;
	out.landed = r.landed;
	out.words  = r.words;
	out.wrong  = r.wrong;
	out.first  = r.first;
	out.us     = r.us;
	out.phys   = r.phys;
	out.status = ok ? 0u : kIOReturnError;

	IOLog("OP2 KMD: fill id %u off %u words %u/%u pat 0x%08x -> ok %u "
	    "fences %u/4 wrong %u first 0x%08x phys 0x%llx %u us\n",
	    (unsigned)in.surface_id, (unsigned)in.offset,
	    (unsigned)r.words, (unsigned)in.words, (unsigned)in.pattern,
	    (unsigned)out.ok, (unsigned)r.landed, (unsigned)r.wrong,
	    (unsigned)r.first, (unsigned long long)r.phys, (unsigned)r.us);

done:
	/* The arm is per-submission: the next draw must not inherit it. */
	op2_c3_fs_arm(false);
	if (locked) {
		op2_gpu8916_draw_end();
	}
	if (args->structureOutput != NULL &&
	    args->structureOutputSize >= sizeof(out)) {
		memcpy(args->structureOutput, &out, sizeof(out));
	}
	return (ok || refused) ? kIOReturnSuccess : kIOReturnError;
}

static IOReturn
op2_kmd_call(uint32_t selector, IOExternalMethodArguments *args)
{
	switch (selector) {
	case OP2_KMD_GET_INFO:
		return op2_kmd_get_info(args);

	case OP2_KMD_LOG:
		return op2_kmd_log(args);

	case OP2_KMD_SUBMIT:
		return op2_kmd_submit(args);

	case OP2_KMD_ARENA:
	case OP2_KMD_ALLOC:
	case OP2_KMD_FREE:
	case OP2_KMD_WAIT:
	case OP2_KMD_SURFACE:
		/*
		 * Present and named, but not yet implemented. Naming them in the
		 * log is deliberate: a plugin that calls one of these and gets
		 * kIOReturnUnsupported learns exactly which one is missing,
		 * instead of a generic failure.
		 */
		if (selector < 64 || !(op2_agx_seen & (1ULL << (selector & 63)))) {
			IOLog("OP2 KMD: sel 0x%x not implemented yet\n",
			    (unsigned)selector);
		}
		return kIOReturnUnsupported;

	default:
		IOLog("OP2 KMD: sel 0x%x unknown\n", (unsigned)selector);
		return kIOReturnUnsupported;
	}
}

/*
 * A size is not an ABI. Every IOAccel struct method starts with a version or
 * a magic word, and answering it needs the VALUE, not the length -- so dump
 * the leading dwords of the input as well. IOLog truncates near 250 chars,
 * hence six dwords and no more.
 */
static void
op2_agx_dump(const char *tag, const void *p, uint32_t len)
{
	uint32_t v[6] = {0, 0, 0, 0, 0, 0};
	uint32_t n = len / 4;

	if (p == NULL || n == 0) {
		return;
	}
	if (n > 6) {
		n = 6;
	}
	memcpy(v, p, n * 4);
	IOLog("OP2 AGX:  %s len=%u %08x %08x %08x %08x %08x %08x\n",
	    tag, len, v[0], v[1], v[2], v[3], v[4], v[5]);
}

IOReturn
OP2AGXUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	op2_agx_calls++;

	/* Our own ABI, above AGX's selector space. */
	if (selector >= OP2_KMD_SEL_BASE) {
		return op2_kmd_call(selector, args);
	}

	op2_agx_trace++;
	if (op2_agx_trace <= OP2_AGX_TRACE) {
		char tn[32] = {0};
		proc_selfname(tn, sizeof(tn));
		IOLog("OP2 AGX: T%u %s sel=%u in=%u out=%u scal=%u/%u ind=%d\n",
		    (unsigned)op2_agx_trace, tn, selector,
		    (unsigned)args->structureInputSize,
		    (unsigned)args->structureOutputSize,
		    (unsigned)args->scalarInputCount,
		    (unsigned)args->scalarOutputCount,
		    args->structureInputDescriptor != NULL ? 1 : 0);
	}

	if (selector < 64 && !(op2_agx_seen & (1ULL << selector))) {
		op2_agx_seen |= (1ULL << selector);
		char name[32] = {0};
		proc_selfname(name, sizeof(name));
		IOLog("OP2 AGX: %s sel %u in=%u out=%u scal=%u/%u ind=%d\n",
		    name, selector,
		    (unsigned)args->structureInputSize,
		    (unsigned)args->structureOutputSize,
		    (unsigned)args->scalarInputCount,
		    (unsigned)args->scalarOutputCount,
		    args->structureInputDescriptor != NULL ? 1 : 0);

		/*
		 * The request itself. A descriptor means the driver passed an
		 * out-of-line buffer, which is the interesting case: that is
		 * how a client hands over a page list or a command buffer.
		 */
		if (args->structureInputDescriptor != NULL) {
			uint32_t tmp[8];
			IOByteCount got = args->structureInputDescriptor->
			    readBytes(0, tmp, sizeof(tmp));
			op2_agx_dump("in.desc", tmp, (uint32_t)got);
		} else {
			op2_agx_dump("in", args->structureInput,
			    (uint32_t)args->structureInputSize);
		}
		if (args->scalarInputCount > 0) {
			IOLog("OP2 AGX:  scal %08llx %08llx %08llx %08llx\n",
			    (unsigned long long)(args->scalarInputCount > 0 ?
			    args->scalarInput[0] : 0),
			    (unsigned long long)(args->scalarInputCount > 1 ?
			    args->scalarInput[1] : 0),
			    (unsigned long long)(args->scalarInputCount > 2 ?
			    args->scalarInput[2] : 0),
			    (unsigned long long)(args->scalarInputCount > 3 ?
			    args->scalarInput[3] : 0));
		}
	}

	/*
	 * Answer like an accelerator that has nothing to report: success, and
	 * every output zeroed. The driver validates what it reads, so a zeroed
	 * answer will make it complain -- and the complaint names the field.
	 */
	for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = 0;
	}
	if (args->structureOutputDescriptor != NULL) {
		IOByteCount len = args->structureOutputDescriptor->getLength();
		for (IOByteCount off = 0; off < len; off += 8) {
			static const uint64_t zero = 0;
			args->structureOutputDescriptor->writeBytes(off, &zero,
			    len - off < 8 ? len - off : 8);
		}
	} else if (args->structureOutput != NULL &&
	    args->structureOutputSize > 0) {
		memset(args->structureOutput, 0, args->structureOutputSize);
	}

	/* See the header comment: byte 0xE4 of getDriverInfo must be non-zero. */
	if ((selector == 11 || args->structureOutputSize == 0x1c8) &&
	    args->structureOutput != NULL &&
	    args->structureOutputSize >= 0xe8) {
		((uint8_t *)args->structureOutput)[0xe4] = 1;
		IOLog("OP2 AGX:  getDriverInfo -> out[0xE4]=1 (%u bytes)\n",
		    (unsigned)args->structureOutputSize);
	}

	if (op2_agx_trace <= OP2_AGX_TRACE) {
		IOLog("OP2 AGX: T%u rc=0x%x sel=%u\n",
		    (unsigned)op2_agx_trace, kIOReturnSuccess, selector);
	}
	return kIOReturnSuccess;
}

OP2AGXUserClient *
op2_agx_user_client(IOService *provider, task_t owningTask, void *securityToken,
    UInt32 type, OSDictionary *properties)
{
	OP2AGXUserClient *uc = new OP2AGXUserClient;

	/*
	 * Log the REQUEST, before the client exists. MTLIOAccelDevice's
	 * initialiser opens the accelerator twice: once with type=1 for the
	 * device and once with type=2 for something else. If the second open
	 * never appears in the log, that open is where it stopped -- and
	 * without this line a failed open is indistinguishable from one that
	 * was never attempted.
	 */
	IOLog("OP2 AGX: newUserClient requested type=%u\n", (unsigned)type);

	if (uc == NULL) {
		return NULL;
	}
	if (!uc->initWithTask(owningTask, securityToken, type, properties) ||
	    !uc->attach(provider) || !uc->start(provider)) {
		IOLog("OP2 AGX: user client create failed\n");
		uc->release();
		return NULL;
	}
	return uc;
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
