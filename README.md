# XNU for the vivo Y21L — Qualcomm MSM8916 / Adreno 306

Branch **`msm8916`**. A specialised fork of Apple's open-source **Darwin/XNU**
(`xnu-4903.270.47`, macOS 10.14.6 / iOS 12.5.7 era), re-targeted to boot on the
**vivo Y21L (PD1309F_EX)**, Qualcomm **MSM8916**, **Adreno 306**, and to drive a
real **iOS 12.5.7** userspace (`16H81`, iPhone 6 Plus / `n56ap` binaries).

**This branch boots to the iOS home screen** using CPU compositing. The GPU is
brought up far enough for controlled experiments but does **not** yet render the
wallpaper. See [GPU](#gpu-adreno-306) for what is and is not established.

> **A note on the `OP2` prefix.** Almost every file added by this port is named
> `OP2*`, for *OnePlus 2*. That is a **historical naming convention**, inherited
> from the reference port this work was seeded from, which targets an MSM8994 /
> Adreno 430 handset. **The prefix does not identify the silicon a file drives.**
>
> - `iokit/Kernel/arm/OP2GPU8916.cpp` — **this device** (MSM8916 / A306).
> - `iokit/Kernel/arm/OP2GPU.cpp` — **legacy MSM8994 / Adreno 430**. Preserved,
>   not maintained, not built into the MSM8916 kernel path in any meaningful way.
> - `pexpert/pexpert/arm64/MSM8916.h` — **this device**.
> - `pexpert/pexpert/arm64/MSM8994.h` — legacy.
>
> Renaming these files would break the diff against the reference tree and
> against the historical evidence in the host repository's `docs/11`, so the
> names stay. Read the file, not the prefix.

The host-side build system, shim, image builder and diagnostic runners live in
the companion repository, [`tulsiojha/vivo-port`](https://github.com/tulsiojha/vivo-port).
`xnu/` is a **nested git repository** — the outer repository's `git status` says
nothing about changes here.

---

## Target hardware

| | |
|---|---|
| Device | vivo Y21L, model **PD1309F_EX** |
| SoC | Qualcomm **MSM8916** |
| CPU | 4 × **Cortex-A53**, AArch64; booted with `cpus=2` |
| RAM | ~1 GiB at physical base `0x80000000` |
| GPU | **Adreno 306** (a3xx), `kgsl-3d0@01c00000` |
| GPU power domain | `gdsc@185901c` (GCC oxili) |
| IOMMU | `qcom,iommu@1f00000`, `gfx_iommu`, secure id 18 |
| Display | MDSS DSI command mode, NT35510S, **480 × 854** |
| SpringBoard surface | **1242 × 2208**, BGRA, bpr 5120 |
| Storage | eMMC 5.0 via Qualcomm SDHCI, HFS+ root |
| Touch | Synaptics RMI4 / 3202, BLSP I²C-5, `0x20` |
| USB | ChipIdea HSUSB @ `0x78d9000` |
| UART | msm-lsuart @ `0x78b0000` |

Device-tree source: `vivo.dtb`, extracted from the device. Register maps:
`pexpert/pexpert/arm64/MSM8916.h`.

## Platform adaptations

| Subsystem | Apple stock (A8 / T7000) | This port (`ARM64_BOARD_CONFIG_MSM8916`) |
|---|---|---|
| Translation granule | 16 KB pages | **native 4 KB pages** (`ARM_PGSHIFT=12`), 3-level tables |
| Physical memory | fixed Apple carveouts at `0x800000000`+ | Qualcomm DRAM from `0x80000000`; port maps from `0x90000000` |
| Interrupt controller | Apple AIC | **ARM GICv2** MMIO distributor + CPU interface |
| Timer | Apple decremeter | **ARM generic virtual timer** (`CNTV_CTL_EL0`, PPI 20) |
| SMP | Apple power sequencer | **SCM boot-address call** (PSCI unusable on this firmware) |
| Storage | Apple NVMe / NAND | **Qualcomm SDHCI eMMC** (`bsd/dev/op2_emmc.c`) |
| Filesystem | APFS / HFS+ kext | **built-in HFS+** (`bsd/op2_hfs/`) |
| Display | AppleCLCD / IOMobileFramebuffer | **MDSS command-mode panel**, CPU downsampler 1242×2208 → 480×854 |
| GPU | Apple AGX | **Adreno 306** (`OP2GPU8916.cpp`), native a3xx KMD |
| Touch | Apple Multitouch SPI | **Synaptics RMI4** + `OP2Buttons` consumer HID |
| Memory governance | restrictive daemon profiles | 256 MB task footprint floor, protecting daemons on ~1 GiB |

## Boot: ARM32 → ARM64 handoff

The bootloader on this device is **32-bit ARM LK**, not the 64-bit LK the
reference device has. The handoff therefore needs an SMC state switch before an
AArch64 payload can execute; stock LK performs it, so **no custom bootloader is
required**.

Sequence: LK → `shim/` (AArch64) → XNU.

The shim is responsible for the USB console, replaying the previous boot's
ramoops ring, building the ADT and `boot_args`, and jumping. It is built
out-of-tree in the host repository. Because the bootloader refuses
`fastboot boot` while locked, images go through the **boot partition** and are
triggered with `fastboot reboot`.

`osfmk/arm64/start.s` holds the early AArch64 entry vector, the MMU bootstrap
and the CPU 1 secondary entry point; `osfmk/arm/arm_init.c` does architecture
init and 4 KB translation-table setup.

## Interrupts and time

GICv2 distributor and CPU interface are driven by
`iokit/Kernel/arm/OP2InterruptController.cpp`. SGI 0 carries cross-core TLB
invalidations and AST scheduling. Time comes from the ARM generic virtual timer;
the host-side accounting is in `osfmk/arm64/sleh.c`.

Measured caveat: the vtimer runs at roughly **565 ticks/s**, not 1 kHz. Anything
that converts ticks to seconds must use the measured rate, not an assumption.

## Storage and root filesystem

`bsd/dev/op2_emmc.c` is a Darwin block/character driver exposing
`/dev/emmcroot0` and `/dev/remmcroot0`. It defaults to **read-only** and enables
writes only with `emmcrw=1` / `rootrw=1`. It implements hardware `CMD12` abort
handling, explicit DAT0 polling, and bounded retries on CRC/timeout faults.

The root filesystem is **HFS+ on the eMMC `system` partition**
(`rd=emmcroot0 emmcroot=system`). `bsd/op2_hfs/` provides the HFS+ driver and the
macOS 10.14 compatibility KPIs it needs.

Note: `/private/var` lives on the system partition, so **every system flash
reverts runtime state**. That has bitten the diagnostic workflow more than once.

## Display and touch

`iokit/Kernel/arm/OP2Framebuffer.cpp` owns scanout: a 480 × 854 BGRA buffer at
pitch 1920. `iokit/Kernel/arm/OP2Surface.cpp` tracks the client's surfaces; the
current path copies SpringBoard's 1242 × 2208 surface over scanout on every
present with a CPU downsampler. This is why the UI renders without any GPU
rendering.

The framebuffer also declares the kernel's **one and only** accelerator class
(`IOAcceleratorES` → `AGXAccelerator`). `OP2AGX.cpp` supplies the user client
that class returns.

`iokit/Kernel/arm/OP2Digitizer.cpp` drives the Synaptics panel and publishes a
`OP2Buttons` Consumer HID service (page `0x0C`, usage `0x40`).

## GPU: Adreno 306

**Read this section as a status report, not a capability claim.** The GPU stack
is eight independent stages, and they are at very different points:

| # | stage | state | evidence |
|---|---|---|---|
| 1 | **Hardware initialisation** — GDSC power domain, GCC oxili clocks, identification | **done on silicon** | id/revision registers readable |
| 2 | **Firmware loading** — `a300_pm4` + `a300_pfp` into CP RAM | **done, verified** | micro-engine RAM read back word-for-word |
| 3 | **Ring buffer and command submission** — circular ring, `CP_MEM_WRITE` fences | **done** | `fences 4/4`, tail packets returned |
| 4 | **GPU execution** — a controlled 64 × 64 draw that writes its destination | **done** | `changed 4096/4096` with four fences |
| 5 | **Texture sampling** — synthetic page, constant UV | **done** | `0xff800009` / `0xff800223` exact, uniform |
| 6 | **Per-fragment coordinate / varying** | **not achieved** | coordinate in no probed GPR; `ldlv` wedges the SP |
| 7 | **IOSurface integration** | **done** | three UVs → three different surface texels (b688 `uv_honoured`); four strips each read their own texel, four correct samples with scissor placement and 4/4 fences (b694 `strip_ramp`) |
| 8 | **Metal userspace integration / CoreAnimation** | **not started** | contract decoded only |

**Current diagnostic state (b700–b703f booted STATE_PERSISTED, b703d2 attempt-3 and b703g booted GPU_FAILURE, b703h booted INVALID_TEST [invalid_no_rowhist], b703i built, host repo `docs/11` §7.273–§7.299).** The
fragment slot read (SRC1 of `mul.f32 r0.x/y/z, r<n>.x`) returns the previous
draw's RGB output, per channel, regardless of render target — persistent SP
state across fenced draws (b700–b702). b703a booted `STATE_PERSISTED`: a
fragment program switch (slot 0 `fo6` → `fo21`, marker `0x69`) does **not**
clear it. b703b booted `STATE_PERSISTED [decl2_persist_map_na]`: emitting the
band's in-stream FS declaration (`SP_FS_OBJ_START` + `CP_LOAD_STATE` FS SHADER
10 dwords + FS CONSTANTS 16 dwords = 34 dwords, `A306_B703B_DECL2`) a second
time per band submission does **not** clear it either — 20 `b703b DECL2 prog`
witnesses all `dw 34 34`, fo21 `0x69bf8000`, fo7 `0x60bf8000`, fo18 `0x50bf8099`,
fo20 `0x58bf8000` on surface 1. b703c booted `STATE_PERSISTED [hlsq_persist_map_na]`:
an extra in-stream HLSQ control-state reload (`HLSQ_CONTROL_0..3` + VS/FS
control + `HLSQ_FLUSH`, 10 dwords, `A306_B703C_HLSQ`) does **not** clear it
either — 20 `b703c HLSQ prog` witnesses all `dw 10`, same readings. b703d booted
`STATE_PERSISTED [vs_persist_map_na]`: the bind's own VERTEX stage declaration
(`SP_VS_OBJ_START` + `CP_LOAD_STATE` VS SHADER + VS CONSTANTS, 34 dwords,
`A306_B703D_VS`) in the band's own draw stream immediately before its FS
declaration does **not** clear it either — 20 `b703d VS prog` witnesses all
`dw 34 fs 34`, same readings. b703e booted `STATE_PERSISTED [inv_persist_map_na]`:
`CP_INVALIDATE_STATE` (0x3b) payload `0x7fff` — the 2-dword packet {hdr
0xc0003b00, pay 0x00007fff} immediately after the 2-dword primer at the top of
the band's own draw stream (`A306_B703E_INV`) — does **not** clear it either —
20 `b703e INV prog` witnesses all `dw 2 at 2`, same readings. b703f booted
`STATE_PERSISTED [fp_persist_map_na]`: `SP_FS_CTRL_REG1` (0x22e1) ← `0x3f001805`
(`CONSTLENGTH` 5, `CONSTFOOTPRINT` 6, `HALFPRECVAROFFSET` 63 — fd3's per-draw
word; the bind wrote `0x3f001404`) written in the band's own draw stream
immediately before its FS declaration (`A306_B703F_FP`) does **not** clear it
either — 19 clean `b703f FP prog` witnesses `dw 2 reg 0x22e1 val 0x3f001805 cl 5
fp 6`, same readings. **b703d2** moves one variable
against b703a: inside the band's own submission, right before its draw, a
VS-only (no-FS) draw — fd3's binning-branch FS state (`SP_FS_LENGTH` 0,
`FS_CTRL_REG0` 0x2, `FS_CTRL_REG1` 0, `OBJ_OFFSET` 128<<16, `SP_SP_CTRL`
BINNING|SLEEPMODE), `GRAS_SC_CONTROL` `RB_TILING_PASS`, `RB_RENDER_CONTROL`
`DISABLE_COLOR_PIPE`, a VS-only `CP_DRAW_INDX` with the band's vertices,
`CP_WAIT_FOR_IDLE`, then the band's own FS/SP/GRAS/RB state restored (46 dw,
`SP_FS_CTRL_REG0` 0x05341014, `SP_FS_CTRL_REG1` 0x3f001404) — with two
read-back witnesses `b703d2 VSO prog` (13 dw) and `b703d2 RST prog` (46 dw).
Kernel built rc 0 (10,560,272 B), 77 fixtures PASS. **b703d2 booted
`GPU_FAILURE [gpu_band_refused]`** (docs/11 §7.291): the gate does not exclude
the 64×64 control draw (`drawInto(..., "control", ...)`, `gOP2C3Geom = &kGeom64`,
band globals still set), so the block landed in the control's stream — the
witness `rc` is `0x0003c020` (w 64), `b637 RBRCOTHER ... w 64` printed and the
band's `b637 RBRC ... w 1242` never did — and the control's draw hung the pipe
(f0/f1/f2 landed, tail `CP_WAIT_FOR_IDLE` parked, RBBM `0xe0684003` busy
`HI,CP_ME,CP_NRT,PC_DCALL,VFD,VPC,HLSQ,GPU_NOHC,GPU`, RPTR frozen at 16 /
10608; 10 of 10 band attempts refused, no band surface draw submitted). The
question is unanswered. Attempt 2 added `gOP2C3Geom == &gOP2DrawGeom` to the gate,
confining the block to the band's own stream, and booted `GPU_FAILURE [gpu_no_retire]`
(docs/11 §7.292–§7.293): 0 VSO/RST witnesses and 0 `b637 RBRCOTHER ... w 64` confirm the
control-stream fix, but neither boot reached the band's own stream — boot 1's ramoops tail
starts already wedged (`RPTR=10800 WPTR=13320`, RBBM `0xe0684003`, 8 control `fences 0/4`,
8 refused; the `b531 WRAP` did not recover the pipe) and boot 2's clean init wedged on the
first plain `b532 fill` (`fences 3/4`, RPTR frozen 6656 across 40 fills). The block never
executed; 504,797 B capture, cycle exit 0. Attempt 3 (after the operator power-cycled,
same images) booted `GPU_FAILURE [gpu_band_refused]` (docs/11 §7.294): boot 1 wedged in
baseline traffic at the same `RPTR=10800`; boot 2's clean init (62 fills 4/4) reached the
band's own stream for fo21 with the block in it — `b637 RBRC 0x0003c260 … w 1242`,
`b703d2 VSO prog … rc 0x0003d260`, `b703d2 RST prog … rc 0x0003c260`, `w=254` (189 + 65) —
the control retired 4/4, and then the band's own draw after the VS-only sequence hung the
pipe (`surface: fences 3/4`, f0/f1/f2 landed, f3 never, `b587 M3 … landed 3 changed 0/4096
first 0xffab12cd`, RBBM `0xe0684003`, parked at `CP_WAIT_FOR_IDLE`); 9 of 10 band attempts
refused, no band histogram — the question is still unanswered.

**b703g** put the same 65-dw block in a submission of its own (`drawSurface()`'s band branch
calls `drawInto(..., "vso", &vso)` before the band's `drawInto`; `gOP2B703GSep` opens the gate
and skips the band's `CP_DRAW_INDX` in that stream only, so F2 follows the restore and the
band's draw is b703a's stream byte for byte) and booted `GPU_FAILURE [gpu_vso_no_retire]`
(docs/11 §7.295–§7.296): boot 1 already parked at `RPTR=10800` (0 VSO/RST witnesses, 8
refused); boot 2 clean (62 fills 4/4, 130 control 4/4), control seq 258 retired 4/4, then the
"vso" stream `start=10470 w=250` (189 − 4 + 65) carried `b637 RBRC 0x0003c260 w 1242`, `VSO
prog … rc 0x0003d260`, `RST prog … rc 0x0003c260`, and `vso: fences 3/4` — F0/F1/F2 landed,
F3 never — `RPTR=WPTR=10720`, RBBM `0xe0004003` busy `HI,CP_ME,CP_NRT,HLSQ,GPU_NOHC,GPU`, tail
`wait=0 zpass=0 flush=0 parked at CP_WAIT_FOR_IDLE`. F2 follows the restore, so the block's own
`CP_WAIT_FOR_IDLE` passed (the pipe was idle after the VS-only draw) and the stream's own tail
wait parked: **the restore's 46 dwords leave the pipe unable to go idle with no draw after
them** — the band's draw of attempt 3 was a bystander. The band's draw was still submitted
(`start=10720 w=189`, `surface: fences 0/4 RPTR=10800 WPTR=10909`, `b587 M3 … landed 0 changed
0/4096 first 0xffab12cd`) and refused; fo7/fo18/fo20 died in their control draws. 1,002,909 B
capture, cycle exit 0, fixtures 80 / 39 distinct / PASS. What clears the state is still open:
the next levers are the block's (a)-(d) with **no restore** (confirming the VS-only draw alone
lets the tail retire) and a bisect of the restore's 46 dwords (the two `CP_LOAD_STATE` packets
against the SP/FS/GRAS/RB writes), beside the pre-planned invalidate-before-declaration
placement, `SP_FS_OBJ_OFFSET`/`START`, `HLSQ_FS_CONTROL` `CONSTLENGTH` and a program whose
constant index wraps differently.

**b703h** removed the restore (docs/11 §7.297–§7.298; `A306_B703H_NORST` 1, the "vso" stream
204 dw, no RST witness) and booted `INVALID_TEST [invalid_no_rowhist]`: the "vso" submission
retires 4/4 in 9 of 9 witnesses (`b703h VSO sub fences 4/4 changed 0/4096 tail 111`, RBBM
`0x80004001` busy `HI,CP_NRT,GPU`, tail `wait=1 zpass=1 flush=1`) — the restore's 46 dw was the
b703g wedge — and the band's draw after it retires 4/4 `changed 4096/4096`, but the slot read is
a new 3-class parity pattern (fo21 `0x69bf8000` ×2080 + `0x6900ff00` ×1260 + `0x69000000` ×756;
fo7 `0x60bf8000` ×2080 + `0x6000ff00` ×1260 + `0x60000000` ×756; fo18 `0x50bf8000` ×2080 +
`0x5000ff00` ×1260 + `0x50000000` ×728 + `0x50000098` ×20; fo20 flat `0x58bf8000` ×4096). The
band's stream does not write SP_SP_CTRL (`0x22c0`) or SP_FS_LENGTH (`0x22ff`), so that draw ran
with the VSO block's `0x00180000` and 0 (every earlier boot: `0x00100000` and 5); the read is
confounded between the VS-only draw's own execution and the leftover SP state. The verdict
refused on one truncated cols record (seq 286 slot `0x69000000`, 36 of 64 pairs); with the map
repaired the same script reaches `INCONCLUSIVE [vso_unexpected]`. **b703i** (`A306_B703I_RST2` 1,
built and packaged, not flashed; §7.299) restores ONLY those two registers — SP_SP_CTRL ←
`0x00100000`, SP_FS_LENGTH ← 5 — after the block's `CP_WAIT_FOR_IDLE` (4 dw, "vso" stream 208
dw, witness `b703i RST2 prog <name> dw 4 spc 0x00100000 len 5`): the band's read should return to
the b703a..f pattern (`STATE_PERSISTED [vso_rst2_persist_map_na]`), or the 3-class read is the
VS-only draw's own doing (`INCONCLUSIVE [vso_unexpected]`).

**Stage 5 working does not imply stage 6.** A constant-UV fetch proves the
sampler, descriptor and texture page agree; it says nothing about whether the
rasteriser produces a varying coordinate per fragment. That distinction is the
single most expensive lesson in this port, and `docs/11` in the host repository
records the boots that established it.

### Driver architecture

`OP2GPU8916.cpp` is a native KMD — no DRM user client, no Vulkan.

- **Power/clock**: on MSM8916 the clock tree is **GCC** and there is **no RPM GPU
  clock vote**. Not one address from the MSM8994 driver transfers.
- **CP bring-up**: VBIF/RBBM/CP programmed from mainline `a3xx_hw_init()`'s
  **a306 branches**; both microcodes loaded, then verified by reading the ME's
  RAM back. The ring is created first (CP_RB_BASE = ring physical address),
  then the ME is unhalted and submits; `fences 4/4` on every draw.
- **Soft reset**: `a3xx_recover()`'s soft reset is **not** performed — silicon
  showed it kills the boot at that instruction, and the ME already reads halted.
  It survives behind `op2_gpu_reset=1`.
- **Programs**: `kOp2FsProgs[]`, hand-encoded IR3 fragment programs, 10 dwords
  each (`A306_INSTRLEN` = 5), written into a page that the draw's bind names.
- **Texture**: a synthetic 64 × 4 RGBA8 page whose texel `(x,y)` encodes itself
  as `0xff80yyxx`, plus sampler and descriptor state. The sampler also reaches
  the client's real IOSurface (b688: three UVs → three different texels) and
  four scissored strips each read their own texel (b694).

### Register truth

Every constant comes from this device's own sources — `vivo.dtb`, the MSM8916
GCC clock driver, and Mesa/freedreno's **`a3xx.xml`**. **Do not** take an A330,
A430, A640 or A740 configuration and adjust it: the generations differ in the
command processor, the power model, the IOMMU and the rasteriser's coordinate
path, and several of the differences are exactly where this port's open problem
lives.

### What is not established

- No wallpaper, no animations, no CoreAnimation GPU composition.
- No per-fragment shading. Any shader reading a varying (`ldlv`) wedges the SP.
- No general Metal application compatibility. Nothing here should be read as
  Metal support.

## AGX / Metal compatibility

There is exactly **one** accelerator class in this kernel
(`IOAcceleratorES` → `AGXAccelerator`, declared in `OP2Framebuffer.cpp`).
`OP2AGX.cpp` provides the **user client** that class returns instead of
`kIOReturnNotReady`.

This exists to *measure the contract*, not to claim compatibility. Metal's plugin
(`AGXMetalA8`, in the dyld shared cache) does not touch hardware directly: it
opens a user client and issues `IOConnectCallStructMethod`, and its first request
is selector 11 — a 456-byte `getDriverInfo` reply. If that fails, it gives up with
*"Could not query driver information from the KMD"*. Answering it is how the
contract gets read out. `OP2AGX.h` carries the detail.

An earlier version of this file defined a second accelerator class here, which
would have registered the same metaclass name twice. It no longer does.

## Build configuration

Machine flags: `xnu/makedefs/MakeInc.def`

```
MACHINE_FLAGS_ARM64_MSM8916 = -DARM64_BOARD_CONFIG_MSM8916 -mcpu=generic
```

Build via the host repository (preferred — it sets the SDK and toolchain):

```bash
tools/build-xnu-msm8916.sh
```

or directly:

```bash
make SDKROOT=macosx.internal \
     ARCH_CONFIGS=ARM64 \
     KERNEL_CONFIGS=DEVELOPMENT \
     MACHINE_CONFIGS=MSM8916
```

Output:

```
BUILD/obj/DEVELOPMENT_ARM64_MSM8916/kernel.development.msm8916
```

`cpus=2`, not 4: the `qcom,arm-cortex-acc` release works for core 1, but core 2
stalls CPU 0 inside the ACC block and burns the whole boot. Two cores is the
largest configuration currently known to boot, and it keeps the dualq scheduler
healthy.

## Kernel directory structure

```
bsd/dev/op2_emmc.c                  Qualcomm SDHCI eMMC block device
bsd/op2_hfs/                        HFS+ driver and macOS 10.14 shims
bsd/dev/op2_rpm.c                   RPM (SMD) client — LEGACY path, MSM8994
iokit/Kernel/arm/
  OP2GPU8916.cpp / .h               Adreno 306 KMD          ← this device
  OP2GPU8916Ucode.h                 a300_pm4 / a300_pfp microcode
  OP2Framebuffer.cpp                MDSS scanout, AGXAccelerator class
  OP2Surface.cpp                    client surface tracking, downsampler
  OP2AGX.cpp / .h                   AGX user client (contract measurement)
  OP2GPU.cpp / .h                   Adreno 430 driver — LEGACY, MSM8994
  OP2CPU.cpp                        SMP nub and secondary core lifecycle
  OP2Digitizer.cpp                  Synaptics touch + consumer HID
  OP2Battery.cpp                    PMIC fuel gauge / IOPMPowerSource
  OP2I2C.cpp                        BLSP I²C
  OP2InterruptController.cpp        GICv2
  OP2PlatformExpert.cpp             platform expert, device-tree matching
osfmk/arm64/start.s                 early AArch64 entry, MMU, CPU1 entry
osfmk/arm/arm_init.c                arch init, 4 KB translation tables
osfmk/arm64/sleh.c                  exception vectors, timer dispatch
osfmk/arm64/op2_snapshot.c          pre-reset daemon/dyld state capture
pexpert/pexpert/arm64/MSM8916.h     this device's register maps
pexpert/pexpert/arm64/MSM8994.h     LEGACY, not this device
```

## Boot arguments

Defaults that matter, from `out/cmdline-good.txt` in the host repository:

| argument | meaning |
|---|---|
| `rd=emmcroot0 emmcroot=system emmcrw=1` | HFS+ root on the eMMC `system` partition, read-write |
| `cpus=2` | two Cortex-A53 cores; the largest configuration known to boot |
| `cs_enforcement_disable=1` | lets the port's own daemons run |
| `launchd_unsecure_cache=1` | lets iOS 12 `launchd` load patched services |
| `op2fb_scanout=1 op2fb_client_ui=1` | client surface compositing to scanout |
| `op2fb_keepon=1` | keep the panel awake during testing |
| `op2_gpu=…` | GPU enable mask |
| `op2gt=1` | **arms the GPU band** — without it no band draw runs and every string check still passes |
| `op2_deadline=N` | hang detector: no console output and no eMMC reads for N seconds |
| `op2_maxboot=N` | unconditional wall-clock cap, then reset |

`op2_deadline` and `op2_maxboot` are the only watchdog that works on this
device. There is **no usable TWRP**; recovery is a software deadline plus asking
the operator to power-cycle.

## Known limitations

- **No GPU wallpaper or animation.** The UI is composited by the CPU.
- **No per-fragment varying.** `ldlv` wedges the SP; reproducible since the first
  varying experiments.
- **No Metal application support.** Contract decoded, implementation absent.
- **Console can go silent on long boots** with no panic while the display keeps
  running — the kernel is alive. A short capture is not automatically a fault.
- **`lsd` / `logd` / `mstreamd` SIGSEGV** at a rising rate, which truncates some
  boots. Re-run before concluding a regression.
- **Legacy MSM8994 code is present and unmaintained.** `OP2GPU.cpp`,
  `OP2GPU.h`, `pexpert/.../MSM8994.h` and the RPM path describe hardware this
  device does not have. They are preserved deliberately, not by accident.
- **Single GPU context.** A second pipe/context is not available; it is not
  required for the wallpaper, but it is not there.
- **`setFragmentTexture:atIndex:` is a zero stub**, so client textures arrive by
  another route.

## Documentation

The evidence for every GPU claim lives in the host repository:

- `docs/08-gpu-plan.md` — the GPU roadmap and current status.
- `docs/11-metal-plugin-contract.md` — the forensic log; §7 is the evidence
  index, and it keeps failed experiments rather than deleting them.
- `docs/00-device-analysis.md` — hardware constants.

If a comment in this tree and a measurement in those documents disagree, **the
measurement wins**, and the comment is a bug.

## License

Apple Public Source License (APSL 2.0). See `LICENSE`.
