/*
 * OP2KMD.h - the ABI between our Metal plugin and this kernel.
 *
 * WHY THIS EXISTS AND WHY IT IS NOT AGX'S ABI
 * -------------------------------------------
 * Apple's AGXMetalA8 / AGXGLDriver speak a private contract (getDriverInfo,
 * a 600-byte device info, "GL/C" contexts). b485 served it: backboardd opened
 * a user client and called selectors 7 and 2. That proved the door works, and
 * proved it leads nowhere -- those clients are AGX machine code and will emit
 * commands an Adreno 306 cannot execute. They are a probe, not a consumer.
 *
 * So the plugin we ship is ours, and it talks to our selectors. We own both
 * ends of this wire, which means no reverse-engineering to define it, no
 * version skew, and no obligation to implement anything CoreAnimation does not
 * call.
 *
 * SELECTOR SPACE
 * --------------
 * Everything here starts at 0x100, deliberately above the AGX selectors we have
 * observed (2, 7, 9, 11) so that a probing AGX driver -- which we still allow,
 * because its calls are free information -- cannot collide with us.
 *
 * MEMORY MODEL
 * ------------
 * The GPU SMMU is in BYPASS on this device (b284: both context banks have
 * SCTLR.M = 0), so there is no IOVA translation and every buffer the GPU reads
 * must be physically contiguous. Rather than make every buffer a kernel
 * allocation, the kernel owns ONE arena; userland maps it once and addresses
 * everything by offset. One mapping, one lifetime, no per-BO bookkeeping.
 */
#ifndef _OP2KMD_H_
#define _OP2KMD_H_

#include <stdint.h>

#define OP2_KMD_VERSION        1
#define OP2_KMD_SEL_BASE       0x100

enum {
	OP2_KMD_GET_INFO = OP2_KMD_SEL_BASE,   /* 0x100 */
	OP2_KMD_ARENA,                         /* 0x101 */
	OP2_KMD_ALLOC,                         /* 0x102 */
	OP2_KMD_FREE,                          /* 0x103 */
	OP2_KMD_SUBMIT,                        /* 0x104 */
	OP2_KMD_WAIT,                          /* 0x105 */
	OP2_KMD_SURFACE,                       /* 0x106 */
	OP2_KMD_LOG,                           /* 0x107 */
};

/* Flags in op2_kmd_info.flags. */
#define OP2_KMD_F_RING_UP      (1u << 0)  /* CP ring started and kicked   */
#define OP2_KMD_F_ARENA        (1u << 1)  /* arena allocated and mapped   */
#define OP2_KMD_F_SMMU_BYPASS  (1u << 2)  /* no translation; phys == iova */
#define OP2_KMD_F_SCANOUT      (1u << 3)  /* a panel is being scanned out */

struct op2_kmd_info {
	uint32_t version;      /* OP2_KMD_VERSION */
	uint32_t gpu_id;       /* RBBM identity, e.g. 0x03000600 for a306 */
	uint32_t ring_dwords;  /* size of the CP ring in dwords */
	uint32_t arena_bytes;  /* 0 until OP2_KMD_ARENA has succeeded */
	uint64_t ring_phys;    /* ring base, physical (SMMU bypass) */
	uint64_t arena_phys;   /* arena base, physical */
	uint32_t max_fence;    /* highest fence id the kernel will issue */
	uint32_t flags;        /* OP2_KMD_F_* */
};

/*
 * The arena. `clientMemoryForType(0)` on the user client maps it; the offset
 * here is only a sanity check that both ends agree on what was mapped.
 */
struct op2_kmd_arena {
	uint32_t version;
	uint32_t bytes;
	uint64_t phys;
};

/* A buffer inside the arena. Offsets are byte offsets from the arena base. */
struct op2_kmd_alloc {
	uint32_t version;
	uint32_t bytes;
	uint32_t align;        /* 0 -> 256 */
	uint32_t flags;
};

struct op2_kmd_bo {
	uint32_t version;
	uint32_t handle;       /* opaque; 0 on failure */
	uint32_t offset;       /* from arena base */
	uint32_t bytes;
	uint64_t phys;         /* arena_phys + offset, for packets */
};

struct op2_kmd_free {
	uint32_t version;
	uint32_t handle;
};

/*
 * Submission.
 *
 * The original shape of this struct was "offset/bytes describe a command range
 * inside the arena that the plugin has already filled; the kernel copies it to
 * the ring and kicks". That is where F4 ends up, but the arena does not exist
 * yet and a command range would need the plugin to speak PM4 -- so the first
 * increment submits a KIND instead, and the kernel builds the packets.
 *
 * OP2_KMD_SUB_FILL is deliberately the smallest kind that can prove the chain
 * end to end: a surface id (from F3), a physical address (the kernel's), a ring
 * submission, a fence, and a value that has to appear in the surface. Nothing
 * in it is a shader, so a failure names the plumbing rather than a draw.
 */
#define OP2_KMD_SUB_FILL       1u   /* write `pattern` into `words` of a surface */

/*
 * F4b-1: the 3D pipe draws a box into the surface. `words` is the box edge in
 * pixels, not a count of dwords -- a draw has a geometry and a fill has a
 * length, and conflating the two would make one struct mean two things.
 */
#define OP2_KMD_SUB_DRAW       2u   /* draw a `words` x `words` box into a surface */

/*
 * F4b-2a: the draw, with the fragment PROGRAM chosen by the name the display
 * list asked for. Same geometry, same surface, same everything else as
 * OP2_KMD_SUB_DRAW -- `fsName` is the only new input, and it is the only thing
 * that decides which ten dwords the FS executes.
 *
 * A name the kernel does not know is REFUSED BY NAME (status != 0, ok 0) rather
 * than defaulted. A silent default would make a typo indistinguishable from a
 * working mapping, which is the failure mode this rung exists to exclude.
 */
#define OP2_KMD_SUB_SHADED     3u   /* draw a box with the program `fsName` names */

/*
 * b554 -- F4b-2a, THE NAME WITHOUT A DRAW.
 *
 * b553 closed the argument about WHERE the program is decided: the page's
 * content at the FIRST DRAW of the boot is what the SP runs, and every later
 * write to that page -- a fresh copy every draw, a fresh address every draw --
 * is invisible to it. b552 showed the first draw happens 65 draws before the
 * first named submission, so the name arrived after the decision.
 *
 * That is a lifecycle defect, not a register one: `fsName` only reached the
 * kernel inside a submission that also drew, and by then the draw it would
 * have named had already happened. This kind separates the two. It names a
 * program and draws NOTHING, so the plugin can say the name at `+load` --
 * which b552's own log shows is 65 draws ahead of the first fetch.
 *
 * It is deliberately the same refusal contract as SUB_SHADED: an unknown name
 * is refused BY NAME, ok 0 and status != 0, and the selection is left exactly
 * as it was. A declare that silently defaulted would be indistinguishable from
 * one that worked, and the whole point of this rung is to tell those apart.
 *
 * `surface_id` is unused and must be 0: a declare has no target.
 */
#define OP2_KMD_SUB_DECLARE    4u   /* select the program `fsName` names; draw nothing */

/*
 * b650 -- M6.3, THE CLIENT'S GEOMETRY CROSSES THE USER/KERNEL LINE.
 *
 * Every draw this driver has made so far used the KERNEL's own vertex page and
 * a square box for geometry. The client's quad has never been submitted, and
 * `drawIndexedPrimitives` is still a log-only stub. b649 recorded what the quad
 * IS -- 4 vertices at stride 64, position `float4` at offset 0, six u16 indices
 * `0 1 2 2 3 0`, viewport 1242x2208 -- but not what the vertices ARE, because
 * the plugin's float log truncates at eight floats and vertex 0 alone fills
 * them.
 *
 * This kind carries the bytes. It DRAWS NOTHING, deliberately: "does the
 * client's geometry reach the kernel intact" and "does a draw built from it
 * paint the quad" are different questions, and a boot that answered both at
 * once could not tell a broken transport from a broken stream. The kernel logs
 * every vertex it received, so the transport question is answered with the
 * client's own numbers rather than with a colour.
 *
 * The payload is fixed-size on purpose. A pointer into user memory would need a
 * copyin path this KMD does not have, and adding one to carry 268 bytes would
 * be a second change in the same boot. 4 x 64 is exactly one vertex per corner
 * of the client's quad at the stride the pipeline declares; anything larger is
 * refused and counted, never silently truncated.
 */
#define OP2_KMD_SUB_QUAD       5u   /* carry the client's vertices and indices; draw nothing */

#define OP2_KMD_VMAX_VERTS     4u
#define OP2_KMD_VMAX_STRIDE    64u
#define OP2_KMD_VMAX_BYTES     (OP2_KMD_VMAX_VERTS * OP2_KMD_VMAX_STRIDE)
#define OP2_KMD_IMAX_BYTES     12u  /* 6 indices x u16 */

struct op2_kmd_submit {
	uint32_t version;
	uint32_t kind;         /* OP2_KMD_SUB_* */
	uint32_t surface_id;   /* IOSurfaceID, as IOSurfaceGetID returns it */
	uint32_t offset;       /* bytes into the surface */
	uint32_t words;        /* dwords to write (clamped by the kernel) */
	uint32_t pattern;      /* the dword written */

	/*
	 * b514 -- F4b-2a. The function names the b494 display list recorded,
	 * NUL-terminated, truncated to fit. `fsName` SELECTS the program;
	 * `vsName` is carried and logged but selects nothing yet, because this
	 * boot varies one thing. Fields are appended, so every earlier offset
	 * is unchanged and a FILL submission is unaffected.
	 */
	char     fsName[32];
	char     vsName[32];

	/*
	 * b515 -- WHERE the fragment program has to be for the SP to execute it.
	 *
	 * b514 put the selected program at page offset 984, which is where
	 * fd3's fsoff says the FS lives (SP_FS_OBJ_OFFSET = 123, in 8-byte
	 * units), and the control draw in the SAME submission still produced
	 * 0xffffffff. So the SP does not execute the bytes at 984, and the
	 * driver has been shipping a second copy of the FS into block 6
	 * (CP_LOAD_STATE, type SHADER) since b343 without knowing which one
	 * runs. This field selects which copy carries the selected program:
	 *
	 *   0  page at 984 only      (b514's arm, the baseline)
	 *   1  the block-6 upload only
	 *   2  BOTH
	 *
	 * Arm 2 is the control: if it also reads 0xffffffff then 0.5 never
	 * reaches the output at all, and the question is not the location.
	 */
	uint32_t fsWhere;

	/*
	 * b650 -- the client's geometry. Appended, so every earlier offset is
	 * unchanged and a FILL/DRAW/SHADED/DECLARE submission is unaffected.
	 *
	 * `vStride` is the pipeline's own stride (b649 measured 64). `vBytes`
	 * and `iBytes` say how much of the arrays below is real; the kernel
	 * clamps them and reports back what it actually read, so "the plugin
	 * sent nothing" and "the kernel dropped it" cannot read the same.
	 */
	uint32_t vCount;       /* vertices the client bound */
	uint32_t vStride;      /* bytes per vertex */
	uint32_t vBytes;       /* valid bytes in vData */
	uint32_t iCount;       /* indices the client drew */
	uint32_t iBytes;       /* valid bytes in iData */
	uint8_t  vData[OP2_KMD_VMAX_BYTES];
	uint8_t  iData[OP2_KMD_IMAX_BYTES];
};

struct op2_kmd_submit_out {
	uint32_t version;
	uint32_t ok;           /* 1 = the submission ran and was read back */
	uint32_t landed;       /* fences that retired, 0..4 */
	uint32_t words;        /* dwords actually written */
	uint32_t wrong;        /* dwords that did not read back as `pattern` */
	uint32_t first;        /* the first dword read back */
	uint32_t us;           /* submit to fence, microseconds */
	uint32_t status;       /* 0, or the reason ok is 0 */
	uint64_t phys;         /* the surface's physical address */

	/*
	 * F4b-1 only. The fill leaves these zero, and a reader can tell which
	 * kind ran from `total`: a fill never sets it.
	 *
	 * `outside` is the guard on the draw: 1 means a checksum over every
	 * dword OUTSIDE the box moved, i.e. the stream wrote where its scissor
	 * did not cover. When it is 1 nothing else here means anything.
	 */
	uint32_t box;          /* the edge of the square asked for, px */
	uint32_t total;        /* box * box, the dwords the box holds */
	uint32_t changed;      /* dwords inside the box that changed */
	uint32_t outside;      /* 1 if anything outside the box changed */
	uint32_t minRow, maxRow, minCol, maxCol;  /* where the changes are */

	/*
	 * The control draw: the same stream into a page the kernel owns, run
	 * BEFORE the surface is touched. Without it, `changed 0` cannot be
	 * attributed -- "the draw is broken" and "this memory hangs the pipe"
	 * produce the same number.
	 */
	uint32_t ctlLanded;
	uint32_t ctlChanged;
	uint32_t ctlTotal;
	uint32_t ctlFirst;

	/*
	 * b505 -- where in the tail the CP stopped. Three waiting packets sit
	 * between the draw and the last fence, and these three bits say which
	 * one held it, without any of them being removed from the stream:
	 *
	 *   tailWait 0               the pipe never went idle
	 *   tailWait 1, tailZpass 0  the Z pass counter never arrived
	 *   tailWait 1, tailZpass 1  the blocker is CACHE_FLUSH
	 *   tailFlush 1              the draw retired
	 */
	uint32_t tailWait;
	uint32_t tailZpass;
	uint32_t tailFlush;

	/*
	 * b650 -- what the kernel actually received, so a null result is
	 * attributable. `vGot` is the number of vertex bytes the kernel copied
	 * out of the submission, and `iGot` the index bytes. If the plugin's
	 * log says it sent 256 and this says 0, the transport is the defect;
	 * if both say 256, the transport is proven and anything wrong after
	 * that is the stream, not the wire.
	 */
	uint32_t vGot;
	uint32_t iGot;
};

struct op2_kmd_fence {
	uint32_t version;
	uint32_t id;           /* 0 if submission was refused */
	uint32_t status;       /* 0 = pending/ok, else an errno-like code */
	uint32_t rptr;         /* CP read pointer at the time of the report */
};

struct op2_kmd_wait {
	uint32_t version;
	uint32_t id;
	uint32_t timeout_ms;   /* 0 -> the kernel's default */
	uint32_t flags;
};

/* Bind an IOSurface as a render target or a texture. */
struct op2_kmd_surface {
	uint32_t version;
	uint32_t surface_id;   /* IOSurfaceID */
	uint32_t usage;        /* 0 = render target, 1 = texture */
	uint32_t flags;
};

struct op2_kmd_surface_out {
	uint32_t version;
	uint32_t width;
	uint32_t height;
	uint32_t row_bytes;
	uint64_t phys;         /* the surface's base, for packets */
	uint32_t pixel_format;
	uint32_t status;
};

/*
 * Logging, from the plugin into the kernel's console.
 *
 * This exists because there is no other channel. NSLog/os_log go to the
 * unified log, which a kernel serial console cannot see, and a file on the
 * data partition cannot be read without a shell on the device. A plugin whose
 * only diagnostic is "the screen is wrong" is unworkable, so it talks to us
 * the same way it does everything else: through the user client.
 *
 * `len` is the number of bytes in `msg`, NOT including a terminator; the
 * kernel adds one. IOLog truncates near 250 chars, so 200 is the practical
 * maximum per call.
 */
struct op2_kmd_log {
	uint32_t version;
	uint32_t len;
	char     msg[200];
};

#endif /* _OP2KMD_H_ */
