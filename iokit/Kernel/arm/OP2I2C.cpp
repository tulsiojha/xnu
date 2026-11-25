/*
 * Polled BLSP1 QUP2 I2C master for OnePlus 2 (MSM8994) + Synaptics S3320 probe.
 *
 * Touch controller: Synaptics S3320 (RMI4) at 7-bit addr 0x20 on i2c_2
 * (BLSP1 QUP2, base 0xf9924000, 400 kHz from 19.2 MHz XO-derived core clk).
 * I2C pins GPIO 6 (SDA) / GPIO 7 (SCL), func 3. ATTN on GPIO 96.
 * Reference: OnePlusOSS android_kernel_oneplus_msm8994 (5.1.1):
 *   drivers/i2c/busses/i2c-qup.c (QUP programming),
 *   drivers/clk/qcom/clock-gcc-8994.c + clock-local2.c (GCC CBCR/RCG),
 *   arch/arm64/boot/dts/14049_HW_14 device trees (bus/pins/GPIOs).
 *
 * Stage 1: pinmux + clocks + QUP init + RMI4 PDT/F01/F11 probe, all polled
 * (no interrupts). Evidence goes to the kernel log (ramoops).
 */

#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8994)
#include <IOKit/IOService.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern "C" void op2_digitizer_post(uint32_t touchDown, uint32_t x_fp16, uint32_t y_fp16, uint32_t z_raw);
extern "C" void op2_digitizer_queue_probe(void);
extern "C" void op2_home_button_post(uint32_t down);
extern "C" bool op2_fb_is_power_off(void);
extern "C" uint64_t op2_fb_get_last_kick(void);

/* Physical bases (MSM8994) */
#define OP2_QUP2_PHYS           0xf9924000ULL
#define OP2_QUP2_SIZE           0x1000
#define OP2_GCC_PHYS            0xfc400000ULL
#define OP2_GCC_SIZE            0x2000
#define OP2_TLMM_PHYS           0xfd510000ULL
#define OP2_TLMM_SIZE           0x4000

/* GCC registers (clock-gcc-8994.c) */
#define OP2_GCC_BLSP1_AHB_CBCR          0x05C4
#define OP2_GCC_BLSP1_QUP2_I2C_CBCR     0x06C8
#define OP2_GCC_BLSP1_QUP2_I2C_CMD_RCGR 0x06E0
#define OP2_GCC_BLSP1_QUP2_I2C_CFG_RCGR 0x06E4
#define OP2_GCC_CBCR_ENABLE             (1U << 0)
#define OP2_GCC_CBCR_CLK_OFF            (1U << 31)

/* TLMM (pinctrl-msm-tlmm.c, 8974 family: gp offset 0x1000, stride 0x10) */
#define OP2_TLMM_GP_OFF(pin)    (0x1000 + (pin) * 0x10)
#define OP2_TLMM_CFG(pin)       (OP2_TLMM_GP_OFF(pin) + 0x0)
#define OP2_TLMM_INOUT(pin)     (OP2_TLMM_GP_OFF(pin) + 0x4)
#define OP2_TLMM_CFG_FUNC_SHFT  2
#define OP2_TLMM_CFG_DRV_SHFT   6

/* QUP registers (i2c-qup.c) */
enum {
	kQupConfig       = 0x00,
	kQupState        = 0x04,
	kQupIoMode       = 0x08,
	kQupSwReset      = 0x0C,
	kQupOperational  = 0x18,
	kQupErrorFlags   = 0x1C,
	kQupErrorFlagsEn = 0x20,
	kQupOutFifoCnt   = 0x10C,
	kQupOutFifoBase  = 0x110,
	kQupMxReadCnt    = 0x208,
	kQupInFifoCnt    = 0x214,
	kQupInFifoBase   = 0x218,
	kQupI2cClkCtl    = 0x400,
	kQupI2cStatus    = 0x404,
};

enum {
	kQupResetState   = 0,
	kQupRunState     = 1,
	kQupPauseState   = 3,
	kQupStateMask    = 3,
	kQupStateValid   = 1U << 2,
	kQupOpReset      = 0xFF0,
	kQupI2cStatReset = 0xFFFFFC,
	kQupOutSvc       = 1U << 8,
	kQupInSvc        = 1U << 9,
	kQupMxInputDone  = 1U << 11,
	kQupPackEn       = 1U << 15,
	kQupUnpackEn     = 1U << 14,
	kQupMiniCoreI2c  = 2U << 8,
	kQupNVal         = 0xF,
	kQupOutStart     = 1U << 8,
	kQupOutData      = 2U << 8,
	kQupOutStop      = 3U << 8,
	kQupOutRec       = 4U << 8,
	kQupI2cNack      = 1U << 3,
	kQupInNotEmpty   = 1U << 5,
	kQupErrEn        = 0x7C,
	kI2cStatBusActive = 1U << 8,
	kI2cStatErrMask  = 0x38000FC,
};

/* 400 kHz from 19.2 MHz: fs_div = (19200000/400000/2)-3 = 21, hs_div = 3 */
#define OP2_QUP_CLK_CTL_400K    ((3U << 8) | 21U)
#define OP2_SYNA_ADDR           0x20

class OP2I2C : public IOService {
	OSDeclareDefaultStructors(OP2I2C);

	volatile uint32_t *fQup;
	volatile uint32_t *fGcc;
	volatile uint32_t *fTlmm;

	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	static inline uint32_t rd(volatile uint32_t *b, uint32_t off);
	static inline void wr(volatile uint32_t *b, uint32_t off, uint32_t v);
	bool gccBranchOn(uint32_t cbcr);
	bool qupPollState(uint32_t want);
	bool qupSetState(uint32_t state);
	void qupReset(void);
	/* Combined write-then-read (repeated START, no STOP between).
	 * Returns 0 on success, 1 on NACK (no device), -1 on HW error. */
	int qupWrRd(uint8_t addr, const uint8_t *wbuf, uint32_t wlen,
	    uint8_t *rbuf, uint32_t rlen);
	int synaRead(uint8_t reg, uint8_t *buf, uint32_t len);
	int synaWrite(uint8_t reg, uint8_t val);
	void synaProbe(void);
	bool synaInit(void);
	void pollLoop(void) __attribute__((noreturn));
	static void pollThread(void *param, wait_result_t res) __attribute__((noreturn));
};

OSDefineMetaClassAndStructors(OP2I2C, IOService);

uint32_t
OP2I2C::rd(volatile uint32_t *b, uint32_t off)
{
	__asm__ volatile("dsb sy" ::: "memory");
	return b[off / 4];
}

void
OP2I2C::wr(volatile uint32_t *b, uint32_t off, uint32_t v)
{
	b[off / 4] = v;
	__asm__ volatile("dsb sy" ::: "memory");
}

bool
OP2I2C::gccBranchOn(uint32_t cbcr)
{
	uint32_t v = rd(fGcc, cbcr);
	IOLog("OP2I2C: GCC CBCR 0x%x before 0x%08x\n", cbcr, v);
	wr(fGcc, cbcr, v | OP2_GCC_CBCR_ENABLE);
	for (int i = 0; i < 1000; i++) {
		v = rd(fGcc, cbcr);
		if ((v & OP2_GCC_CBCR_CLK_OFF) == 0) {
			IOLog("OP2I2C: GCC CBCR 0x%x on (0x%08x)\n", cbcr, v);
			return true;
		}
		IOSleep(1);
	}
	IOLog("OP2I2C: GCC CBCR 0x%x stuck OFF (0x%08x)\n", cbcr, v);
	return false;
}

bool
OP2I2C::qupPollState(uint32_t want)
{
	for (int i = 0; i < 2000; i++) {
		uint32_t s = rd(fQup, kQupState);
		if ((s & kQupStateValid) && ((s & kQupStateMask) == want)) {
			return true;
		}
		if ((i & 0xFF) == 0xFF) {
			IOSleep(1);
		}
	}
	return false;
}

bool
OP2I2C::qupSetState(uint32_t state)
{
	wr(fQup, kQupState, state);
	return qupPollState(state);
}

void
OP2I2C::qupReset(void)
{
	wr(fQup, kQupSwReset, 1);
	qupPollState(kQupResetState);
	wr(fQup, kQupConfig, 0);
	wr(fQup, kQupOperational, kQupOpReset);
	wr(fQup, kQupErrorFlagsEn, kQupErrEn);
	wr(fQup, kQupConfig, kQupMiniCoreI2c | kQupNVal);
	wr(fQup, kQupI2cClkCtl, 0);
	wr(fQup, kQupI2cStatus, kQupI2cStatReset);
}

int
OP2I2C::qupWrRd(uint8_t addr, const uint8_t *wbuf, uint32_t wlen,
    uint8_t *rbuf, uint32_t rlen)
{
	uint16_t entries[40];
	uint32_t n = 0;

	if (wlen + rlen + 4 > sizeof(entries) / sizeof(entries[0])) {
		return -1;
	}
	/* Write phase: START+W, DATA..., last DATA (rd follows) or STOP */
	entries[n++] = (uint16_t)(kQupOutStart | (uint16_t)(addr << 1));
	for (uint32_t i = 0; i < wlen; i++) {
		uint16_t tag = kQupOutData;
		if (i == wlen - 1 && rlen == 0) {
			tag = kQupOutStop;
		}
		entries[n++] = (uint16_t)(tag | wbuf[i]);
	}
	/* Read phase: START+R, REC+len */
	if (rlen > 0) {
		entries[n++] = (uint16_t)(kQupOutStart | (uint16_t)(addr << 1) | 1);
		entries[n++] = (uint16_t)(kQupOutRec | (rlen & 0xFF));
	}

	qupReset();
	wr(fQup, kQupIoMode, kQupPackEn | kQupUnpackEn);
	if (rlen > 0) {
		wr(fQup, kQupMxReadCnt, rlen);
	}
	if (!qupSetState(kQupRunState)) {
		IOLog("OP2I2C: RUN(1) failed, state 0x%x\n",
		    rd(fQup, kQupState));
		return -1;
	}
	wr(fQup, kQupI2cClkCtl, OP2_QUP_CLK_CTL_400K);
	if (!qupSetState(kQupPauseState)) {
		IOLog("OP2I2C: PAUSE failed, state 0x%x\n",
		    rd(fQup, kQupState));
		return -1;
	}
	/* Fill OUT FIFO: two 16-bit entries per 32-bit write, low first */
	for (uint32_t i = 0; i < n; i += 2) {
		uint32_t w = entries[i];
		if (i + 1 < n) {
			w |= (uint32_t)entries[i + 1] << 16;
		}
		wr(fQup, kQupOutFifoBase, w);
	}
	if (!qupSetState(kQupRunState)) {
		IOLog("OP2I2C: RUN(2) failed, state 0x%x\n",
		    rd(fQup, kQupState));
		return -1;
	}

	/* Poll completion: service flags or bus idle; watch error regs */
	uint32_t want = (rlen > 0) ? (kQupMxInputDone | kQupInSvc) : kQupOutSvc;
	bool done = false;
	uint32_t istatus = 0, estatus = 0, op = 0;
	for (int i = 0; i < 500; i++) {
		istatus = rd(fQup, kQupI2cStatus);
		estatus = rd(fQup, kQupErrorFlags);
		op = rd(fQup, kQupOperational);
		if (istatus & kI2cStatErrMask) {
			break;
		}
		if (estatus & 0x7F) {
			break;
		}
		if (op & want) {
			done = true;
			break;
		}
		IOSleep(1);
	}
	/* Ack (W1C) service flags */
	wr(fQup, kQupOperational, kQupOutSvc | kQupInSvc);
	if (istatus & kI2cStatErrMask) {
		IOLog("OP2I2C: I2C_STATUS error 0x%08x (NACK=%d)\n",
		    istatus, (estatus & kQupI2cNack) != 0);
		return (estatus & kQupI2cNack) ? 1 : -1;
	}
	if (estatus & 0x7F) {
		IOLog("OP2I2C: QUP ERROR_FLAGS 0x%08x (NACK=%d)\n",
		    estatus, (estatus & kQupI2cNack) != 0);
		return (estatus & kQupI2cNack) ? 1 : -1;
	}
	if (!done) {
		IOLog("OP2I2C: timeout op=0x%x istatus=0x%x\n", op, istatus);
		return -1;
	}

	/* Drain IN FIFO (UNPACK strips tags; 2 bytes per word) */
	if (rlen > 0) {
		uint32_t pos = 0;
		uint32_t dval = 0;
		for (uint32_t i = 0; i < rlen; i++) {
			if ((i & 1) == 0) {
				if ((rd(fQup, kQupOperational) & kQupInNotEmpty) == 0) {
					IOLog("OP2I2C: IN FIFO underrun at %u/%u\n",
					    i, rlen);
					return -1;
				}
				dval = rd(fQup, kQupInFifoBase);
				rbuf[pos++] = (uint8_t)(dval & 0xFF);
			} else {
				rbuf[pos++] = (uint8_t)((dval >> 16) & 0xFF);
			}
		}
	}
	return 0;
}

int
OP2I2C::synaRead(uint8_t reg, uint8_t *buf, uint32_t len)
{
	return qupWrRd(OP2_SYNA_ADDR, &reg, 1, buf, len);
}

int
OP2I2C::synaWrite(uint8_t reg, uint8_t val)
{
	uint8_t w[2] = { reg, val };
	return qupWrRd(OP2_SYNA_ADDR, w, 2, NULL, 0);
}

/* S3320 register map (fixed, from synaptics_driver_s3320.c) */
enum {
	kSynaF01Data = 0x04, /* data0=status, data1=irq flags */
	kSynaF01Ctrl = 0x0E, /* ctrl0=device control */
	kSynaF01Cmd  = 0x26, /* cmd0: 0x01 = soft reset */
	kSynaF12Data = 0x06, /* 8 bytes/finger, 10 fingers */
	kSynaF12Irq  = 0x04, /* F12 interrupt flag bit in data01 */
};

bool
OP2I2C::synaInit(void)
{
	/* Device control: normal operation + nosleep + configured (0x84).
	 * Writing the configured bit clears "reset occurred" status. */
	uint8_t ctrl0 = 0;
	if (synaRead(kSynaF01Ctrl, &ctrl0, 1) != 0) {
		IOLog("OP2I2C: init: ctrl0 read failed\n");
		return false;
	}
	uint8_t mode = (uint8_t)((ctrl0 & 0xF8) | 0x84);
	if (synaWrite(kSynaF01Ctrl, mode) != 0) {
		IOLog("OP2I2C: init: mode write failed\n");
		return false;
	}
	/* Clear pending interrupts, then enable all sources (0x7F) */
	uint8_t clr = 0;
	if (synaRead((uint8_t)(kSynaF01Data + 1), &clr, 1) != 0) {
		IOLog("OP2I2C: init: irq clear failed\n");
		return false;
	}
	if (synaWrite((uint8_t)(kSynaF01Ctrl + 1), 0x7F) != 0) {
		IOLog("OP2I2C: init: irq enable failed\n");
		return false;
	}
	uint8_t st[2] = { 0xA5, 0xA5 };
	if (synaRead(kSynaF01Data, st, 2) != 0) {
		IOLog("OP2I2C: init: status re-read failed\n");
		return false;
	}
	uint32_t attn = rd(fTlmm, OP2_TLMM_INOUT(96)) & 1;
	IOLog("OP2I2C: init done: ctrl0 %02x->%02x status=%02x irq=%02x ATTN=%u (want status 00 ATTN 1)\n",
	    ctrl0, mode, st[0], st[1], attn);
	return st[0] == 0;
}

void
OP2I2C::pollThread(void *param, wait_result_t res)
{
	(void)res;
	((OP2I2C *)param)->pollLoop();
}

void
OP2I2C::pollLoop(void)
{
	bool prevDown = false;
	bool homeTouch = false;
	/* 1885: narrow virtual Home strip along the very bottom center edge (glass bezel) */
	uint32_t kHomeStripY = 1885;
	PE_parse_boot_argn("op2_homey", &kHomeStripY, sizeof(kHomeStripY));
	/* op2hs=0 (Home strip): no virtual Home key, every touch goes to iOS. For the iPhone X gesture navigation
	 * (MobileGestalt HomeButtonType 2): SpringBoard's own home gesture wants the swipe from the bottom edge. */
	uint32_t homeStrip = 1;
	PE_parse_boot_argn("op2hs", &homeStrip, sizeof(homeStrip));
	IOLog("OP2I2C: virtual Home strip %s (y >= %u)\n", homeStrip ? "on" : "off", kHomeStripY);
	uint32_t lastX = 0, lastY = 0;
	uint32_t polls = 0, posts = 0, moveLogs = 0;
	uint32_t errCount = 0;

	IOLog("OP2I2C: touch poll thread started (20ms)\n");
	for (;;) {
		IOSleep(20);
		polls++;

		/* Check Physical Chin Ceramic Home Button (GPIO 90, active HIGH) */
		if (fTlmm != NULL) {
			static bool prevFpcDown = false;
			uint32_t fpcVal = rd(fTlmm, OP2_TLMM_INOUT(90)) & 1;
			bool fpcDown = (fpcVal != 0);
			if (fpcDown != prevFpcDown) {
				op2_home_button_post(fpcDown ? 1 : 0);
				IOLog("OP2I2C: Hardware Chin Home Button %s (GPIO 90 = %u)\n",
				    fpcDown ? "DOWN" : "UP  ", fpcVal);
				prevFpcDown = fpcDown;
			}
		}

		uint8_t w[2];
		if (synaRead(kSynaF01Data, w, 2) != 0) {
			if (++errCount < 6) {
				IOLog("OP2I2C: poll: F01 word read failed\n");
			}
			continue;
		}
		uint8_t status = w[0], irq = w[1];
		if (status != 0) {
			/* Soft reset (F01 cmd0=0x01), 170ms, re-init */
			if (errCount++ < 6) {
				IOLog("OP2I2C: poll: status=%02x, soft reset\n", status);
			}
			synaWrite(kSynaF01Cmd, 0x01);
			IOSleep(170);
			synaInit();
			continue;
		}
		if ((polls % 1500) == 0) {
			uint32_t attn = rd(fTlmm, OP2_TLMM_INOUT(96)) & 1;
			IOLog("OP2I2C: poll heartbeat polls=%u posts=%u ATTN=%u status=%02x irq=%02x\n",
			    polls, posts, attn, status, irq);
		}
		/* Read fingers on F12 interrupt, or while down (catches UP). */
		if ((irq & kSynaF12Irq) == 0 && !prevDown) {
			continue;
		}
		uint8_t f[8];
		if (synaRead(kSynaF12Data, f, sizeof(f)) != 0) {
			if (++errCount < 6) {
				IOLog("OP2I2C: poll: F12 read failed\n");
			}
			continue;
		}
		uint32_t fs = f[0] & 0x03;
		bool down = (fs == 1 || fs == 2);
		uint32_t x = (uint32_t)(((f[2] & 0x0F) << 8) | f[1]);
		uint32_t y = (uint32_t)(((f[4] & 0x0F) << 8) | f[3]);
		if (x > 1079) {
			x = 1079;
		}
		if (y > 1919) {
			y = 1919;
		}

		uint32_t dx = (x > lastX) ? (x - lastX) : (lastX - x);
		uint32_t dy = (y > lastY) ? (y - lastY) : (lastY - y);
		bool moved = (dx + dy) > 8;
		if (down != prevDown || (down && moved)) {
			/* Device zeroes coords on lift; report UP at last point */
			uint32_t px = down ? x : lastX;
			uint32_t py = down ? y : lastY;
			uint32_t xfp = (px * 65536U) / 1080U;
			uint32_t yfp = (py * 65536U) / 1920U;
			/*
			 * Virtual Home key: a touch that STARTS on the bottom edge
			 * strip, centre third (where the glass meets the home key).
			 * The whole touch is consumed as Home and never reaches iOS
			 * as a tap, so it cannot hit the dock or start a Control
			 * Center swipe, and dock taps (above the strip) never press
			 * Home. Old code: any y>1820 was BOTH a tap and a Home press.
			 */
			if (down && !prevDown) {
				bool is_idle = op2_fb_is_power_off();
				if (is_idle) {
					homeTouch = true;
					IOLog("OP2I2C: tap-to-wake: screen is off, waking with Home key\n");
				} else {
					/* Virtual Home: bottom bezel edge AND center zone (x between 420 and 660) */
					homeTouch = homeStrip && (py >= kHomeStripY) && (px >= 420 && px <= 660);
				}
			}
			if (homeTouch) {
				if (down != prevDown) {
					op2_home_button_post(down ? 1 : 0);
					IOLog("OP2I2C: Home key %s (px=%u py=%u)\n",
					    down ? "DOWN" : "UP  ", px, py);
				}
			} else {
				op2_digitizer_post(down ? 1 : 0, xfp, yfp, f[5]);
			}
			if (!down) {
				homeTouch = false;
			}
			posts++;
			if (down != prevDown || (moveLogs++ % 50) == 0) {
				IOLog("OP2I2C: finger %s x=%u y=%u z=%u (polls=%u posts=%u)\n",
				    down ? "DOWN" : "UP  ", px, py, (unsigned)f[5],
				    polls, posts);
			}
			prevDown = down;
			if (down) {
				lastX = x;
				lastY = y;
			}
		}
	}
}

void
OP2I2C::synaProbe(void)
{
	/*
	 * S3320 register map (from synaptics_driver_s3320.c
	 * synaptics_read_register_map + live /dev/rmi1 reads in TWRP):
	 * the PDT is shifted by one from the RMI4 "standard": entries at
	 * 0xDD (F12), 0xE3 (F01), 0xE9 (F34). A 0xEE walk finds fn=00.
	 * F12: q=0x48 c=0x00 ctrl=0x14 data=0x06
	 * F01: q=0x2B c=0x26 ctrl=0x0E data=0x04
	 */
	uint8_t f01Query = 0x2B, f01Data = 0x04, f01Ctrl = 0x0E;
	uint8_t f12Query = 0x48, f12Data = 0x06, f12Ctrl = 0x14;

	/* Force page 0 (prior OS may leave the page register elsewhere) */
	uint8_t pagesel[2] = { 0xFF, 0x00 };
	int psrc = qupWrRd(OP2_SYNA_ADDR, pagesel, 2, NULL, 0);
	IOLog("OP2I2C: page-select rc=%d\n", psrc);

	/* Verify map: F12 descriptor at 0xDD must end with fn=0x12 */
	uint8_t desc[6];
	if (synaRead(0xDD, desc, sizeof(desc)) != 0) {
		IOLog("OP2I2C: F12 descriptor read failed\n");
		return;
	}
	IOLog("OP2I2C: F12 desc=%02x %02x %02x %02x %02x fn=%02x\n",
	    desc[0], desc[1], desc[2], desc[3], desc[4], desc[5]);
	if (desc[5] != 0x12 || desc[0] != f12Query) {
		IOLog("OP2I2C: F12 descriptor mismatch, aborting\n");
		return;
	}
	(void)f01Ctrl; (void)f12Query;

	/* F01 queries: [0]=mfr(0x01 Synaptics), [2..3]=fw, [11..20]=product id */
	uint8_t q[21];
	if (synaRead(f01Query, q, sizeof(q)) != 0) {
		IOLog("OP2I2C: F01 query read failed\n");
		return;
	}
	IOLog("OP2I2C: F01 mfr=%02x prod=%.10s fw=%02x%02x serial=%02x%02x%02x\n",
	    q[0], (const char *)&q[11], q[2], q[3], q[4], q[5], q[6]);

	/* F01 data0: device status */
	uint8_t st;
	if (synaRead(f01Data, &st, 1) == 0) {
		IOLog("OP2I2C: F01 status=0x%02x (0x00=awake, flashprog bit6=%d)\n",
		    st, (st >> 6) & 1);
	}

	/* F12 (S3320 2D): ctrl+0..3 = max_x/max_y (LE), data = 8B/finger */
	{
		uint8_t c8[14];
		if (synaRead(f12Ctrl, c8, sizeof(c8)) == 0) {
			uint32_t mx = (uint32_t)c8[0] | ((uint32_t)c8[1] << 8);
			uint32_t my = (uint32_t)c8[2] | ((uint32_t)c8[3] << 8);
			IOLog("OP2I2C: F12 max_x=%u max_y=%u\n", mx, my);
		}
		uint8_t d0[8];
		if (synaRead(f12Data, d0, sizeof(d0)) == 0) {
			IOLog("OP2I2C: F12 finger0=%02x x=%u y=%u z=%u\n",
			    d0[0],
			    (unsigned)(((d0[2] & 0x0F) << 8) | d0[1]),
			    (unsigned)(((d0[4] & 0x0F) << 8) | d0[3]),
			    (unsigned)d0[5]);
		}
	}
}

bool
OP2I2C::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}

	fQup = (volatile uint32_t *)ml_io_map(OP2_QUP2_PHYS, OP2_QUP2_SIZE);
	fGcc = (volatile uint32_t *)ml_io_map(OP2_GCC_PHYS, OP2_GCC_SIZE);
	fTlmm = (volatile uint32_t *)ml_io_map(OP2_TLMM_PHYS, OP2_TLMM_SIZE);
	if (fQup == NULL || fGcc == NULL || fTlmm == NULL) {
		IOLog("OP2I2C: mapping failed\n");
		return false;
	}

	/* ATTN gpio96 level before touching anything (1 = idle/powered?) */
	uint32_t attn = rd(fTlmm, OP2_TLMM_INOUT(96));
	IOLog("OP2I2C: TLMM gpio96 ATTN level=%u (INOUT=0x%x)\n",
	    attn & 1, attn);

	/* 1v8 enable gpio74 -> output HIGH (OP2 driver: tpd_hw_pwron).
	 * Powers the ATTN pull-up (and touch IO rail switch). */
	uint32_t c74 = rd(fTlmm, OP2_TLMM_CFG(74));
	uint32_t io74 = rd(fTlmm, OP2_TLMM_INOUT(74));
	wr(fTlmm, OP2_TLMM_CFG(74), c74 | (1U << 9)); /* DIR=output */
	wr(fTlmm, OP2_TLMM_INOUT(74), io74 | (1U << 1)); /* OUT=1 */
	IOSleep(10);
	uint32_t attn2 = rd(fTlmm, OP2_TLMM_INOUT(96)) & 1;
	IOLog("OP2I2C: gpio74 1v8 CFG %08x->%08x IO %08x->%08x; reset31 CFG=%08x IO=%08x; ATTN now=%u\n",
	    c74, rd(fTlmm, OP2_TLMM_CFG(74)), io74, rd(fTlmm, OP2_TLMM_INOUT(74)),
	    rd(fTlmm, OP2_TLMM_CFG(31)), rd(fTlmm, OP2_TLMM_INOUT(31)), attn2);

	/* Hardware Chin Home Button (FPC1150 fingerprint sensor):
	 * GPIO 41: 1.8V power rail enable -> output HIGH
	 * GPIO 89: sensor reset -> output HIGH
	 * GPIO 90: touch IRQ -> input */
	uint32_t c41 = rd(fTlmm, OP2_TLMM_CFG(41));
	wr(fTlmm, OP2_TLMM_CFG(41), c41 | (1U << 9)); /* DIR=output */
	wr(fTlmm, OP2_TLMM_INOUT(41), rd(fTlmm, OP2_TLMM_INOUT(41)) | (1U << 1)); /* OUT=1 */

	uint32_t c89 = rd(fTlmm, OP2_TLMM_CFG(89));
	wr(fTlmm, OP2_TLMM_CFG(89), c89 | (1U << 9)); /* DIR=output */
	wr(fTlmm, OP2_TLMM_INOUT(89), rd(fTlmm, OP2_TLMM_INOUT(89)) | (1U << 1)); /* OUT=1 */

	uint32_t c90 = rd(fTlmm, OP2_TLMM_CFG(90));
	wr(fTlmm, OP2_TLMM_CFG(90), c90 & ~(1U << 9)); /* DIR=input */
	IOLog("OP2I2C: Chin Home Button (GPIO 90) initialized: CFG=%08x IO=%08x\n",
	    rd(fTlmm, OP2_TLMM_CFG(90)), rd(fTlmm, OP2_TLMM_INOUT(90)));

	/* I2C pins 6/7: keep aboot's proven-good CFG (0x2cc: func3, 8mA).
	 * Do NOT rewrite drive strength: TWRP touch works with this value. */
	uint32_t c6 = rd(fTlmm, OP2_TLMM_CFG(6));
	uint32_t c7 = rd(fTlmm, OP2_TLMM_CFG(7));
	IOLog("OP2I2C: gpio6/7 CFG %08x/%08x (left as-is)\n", c6, c7);

	/* RCG state (expect 0 = XO/19.2MHz); clocks on */
	IOLog("OP2I2C: QUP2 RCG CFG=0x%x CMD=0x%x\n",
	    rd(fGcc, OP2_GCC_BLSP1_QUP2_I2C_CFG_RCGR),
	    rd(fGcc, OP2_GCC_BLSP1_QUP2_I2C_CMD_RCGR));
	if (!gccBranchOn(OP2_GCC_BLSP1_AHB_CBCR)) {
		return false;
	}
	if (!gccBranchOn(OP2_GCC_BLSP1_QUP2_I2C_CBCR)) {
		return false;
	}

	/* QUP sanity: IO_MODE fifo sizes, reset, state */
	uint32_t iom = rd(fQup, kQupIoMode);
	IOLog("OP2I2C: QUP IO_MODE=0x%x STATE=0x%x\n", iom, rd(fQup, kQupState));
	qupReset();
	IOLog("OP2I2C: QUP post-reset STATE=0x%x\n", rd(fQup, kQupState));

	synaProbe();
	synaInit();

	thread_t th = THREAD_NULL;
	kern_return_t kr = kernel_thread_start(OP2I2C::pollThread, this, &th);
	IOLog("OP2I2C: poll thread spawn kr=%d\n", kr);
	if (th != THREAD_NULL) {
		thread_deallocate(th);
	}

	registerService();
	IOLog("OP2I2C: started\n");
	return true;
}

#endif /* ARM64_BOARD_CONFIG_MSM8994 */

#if defined(ARM64_BOARD_CONFIG_MSM8916)
/*
 * MSM8916 touch-bus probe for the vivo Y21L (BLSP1 QUP5, I2C-5).
 *
 * The vivo device tree names the part:
 *
 *     rmi_i2c@20  compatible = "synaptics_3202"      (Synaptics S3202, RMI4)
 *     parent      i2c@78b9000                        (BLSP1 QUP5 / I2C-5, 400 kHz)
 *     reg         <0x20>                             (same address as OP2's S3320)
 *     irq-gpio    <&tlmm 0x0d>                       (GPIO 13 = ATTN)
 *     reset-gpio  <&tlmm 0x0c>                       (GPIO 12 = reset)
 *     ts-dimension 1120 x 1993, lcd-dimension 480 x 854
 *
 * This stage deliberately does NOT program GCC or TLMM. The QUP block is the
 * same IP as MSM8994's, so if LK already brought QUP5 up (vivo's LK drives the
 * panel and, on many builds, touch for the charging screen) a plain transfer
 * works and the whole risky clock/pinmux section can be skipped. Every poll is
 * bounded, so a dead bus returns an error instead of spinning.
 *
 * Deliberately a separate block rather than extending the MSM8994 guard: the
 * 8994 file is a known-good driver for a different board and nothing here is
 * allowed to change its behaviour.
 */

#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include "op2_rpm.h"

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define VIVO_QUP5_PHYS      0x78b9000ULL
#define VIVO_QUP_SIZE       0x1000
#define VIVO_TOUCH_ADDR     0x20

/*
 * GCC (global clock controller) on MSM8916 sits at 0x01800000 and lives in
 * the always-on domain, so its registers can be read at any time. That makes
 * it the only safe way to ask "is BLSP1 QUP5 clocked?".
 *
 * This matters more than it looks: a read of an UNCLOCKED QUP register stalls
 * the AHB/NoC and resets the SoC with no ramoops record stamped, which loses
 * the entire log. So the QUP is never touched until GCC says it is running.
 *
 * Offsets taken from upstream drivers/clk/qcom/gcc-msm8916.c, not guessed:
 *   gcc_blsp1_ahb_clk            halt_reg 0x01008, vote 0x45004 bit 10
 *   gcc_blsp1_qup5_i2c_apps_clk  cbcr     0x06020 bit 0
 *   blsp1_qup5_i2c_apps_clk_src  cmd_rcgr 0x06000
 *   gcc_blsp1_qup5_bcr           reset    0x06018 bit 0
 */
#define VIVO_GCC_PHYS              0x1800000ULL
#define VIVO_GCC_SIZE              0x50000
#define VIVO_GCC_BLSP1_AHB_VOTE    0x45004
#define VIVO_GCC_BLSP1_AHB_HALT    0x01008
#define VIVO_GCC_QUP5_APPS_CBCR    0x06020
#define VIVO_GCC_QUP5_APPS_RCGR    0x06000
#define VIVO_GCC_BLSP1_BCR         0x01000
#define VIVO_GCC_QUP5_BCR          0x06018
#define VIVO_GCC_CBCR_ENABLE       (1U << 0)
#define VIVO_GCC_CBCR_CLK_OFF      (1U << 31)

/*
 * TLMM. From the vivo DTB: pinctrl@1000000, compatible qcom,msm-tlmm-8916.
 * Upstream pinctrl-msm8916.c gives ctl_reg = 0x1000 * pin (NOT the 8974
 * 0x10 stride), io_reg = ctl + 4, mux_bit 2, pull_bit 0, drv_bit 6,
 * oe_bit 9, out_bit 1 -- the same bit layout the 8994 driver below uses.
 *
 * The bus pins come from the DTB's pmx_i2c_5 group: qcom,pins <0x3f 0x13
 * 0x3f 0x12> with pin-func 2, i.e. GPIO 18/19 muxed to BLSP5, no bias,
 * drive strength 2. Touch reset is GPIO 12 and ATTN is GPIO 13, both
 * pin-func 0 (plain GPIO).
 */
#define VIVO_TLMM_PHYS             0x1000000ULL
#define VIVO_TLMM_SIZE             0x14000
#define VIVO_TLMM_CFG(pin)         (0x1000U * (pin))
#define VIVO_TLMM_IO(pin)          (0x1000U * (pin) + 4U)
#define VIVO_TLMM_FUNC_SHFT        2
#define VIVO_TLMM_DRV_SHFT         6
#define VIVO_TLMM_OE_BIT           9
#define VIVO_TLMM_FIELD_MASK       0x3FFU  /* func|pull|drv|oe */
#define VIVO_TLMM_PULL_UP          3U      /* PULL_CTL bits 0-1: 3 = pull-up */
#define VIVO_I2C_SDA_PIN           18
#define VIVO_I2C_SCL_PIN           19
#define VIVO_TS_RESET_PIN          12
#define VIVO_TS_ATTN_PIN           13

/*
 * SCL timing.
 *
 * QUP_I2C_CLK_CTL was written as 0, and 0 is not "hardware default" -- it
 * means FS_DIV = 0, so SCL runs at roughly half the 19.2 MHz core clock.
 * Nothing on earth ACKs at ~9 MHz. The QUP reports the resulting garbage as
 * a *bus error* rather than a NACK, which is exactly the symptom that got
 * blamed on the missing RPM pull-up rail for several cycles. Formula and
 * encoding from i2c-qup.c:qup_i2c_config_freq():
 *
 *   clk_freq <= 100 kHz: fs_div = (src/clk)/2 - 3
 *                        clk_ctl = (hs_div << 8) | fs_div
 *   faster:              fs_div = ((src/clk) - 6) * 2 / 3
 *                        clk_ctl = ((fs_div/2) << 16) | (hs_div << 8) | fs_div
 *
 * src = 19.2 MHz, from the DTB's qcom,clk-freq-in = <0x124f800>.
 *
 * 100 kHz, not the DTB's 400 kHz: pmx_i2c_5 sets bias-disable, so the
 * pull-ups are external and live on 8916_l6 (vcc_i2c). We cannot yet read
 * that rail, so pick the bus speed that still works on weak pull-ups. A
 * touch probe does not care about 400 kHz.
 */
#define VIVO_QUP_SRC_HZ            19200000U
#define VIVO_QUP_BUS_HZ            100000U

/* QUP registers (drivers/i2c/busses/i2c-qup.c, identical on 8916) */
enum {
	vQupConfig      = 0x00,
	vQupState       = 0x04,
	vQupIoMode      = 0x08,
	vQupSwReset     = 0x0C,
	vQupOperational = 0x18,
	vQupErrorFlags  = 0x1C,
	vQupErrFlagsEn  = 0x20,
	vQupOutFifoCnt  = 0x10C,
	vQupOutFifoBase = 0x110,
	vQupMxReadCnt   = 0x208,
	vQupInFifoCnt   = 0x214,
	vQupInFifoBase  = 0x218,
	vQupI2cClkCtl   = 0x400,
	vQupI2cStatus   = 0x404,
	vQupHwVersion   = 0x030,
};

/*
 * QUP V2 byte tags (i2c-qup.c). These are single bytes, packed four to a
 * FIFO word -- not the 16-bit "tag | value" words of the older QUP revision.
 */
#define VIVO_TAG_START         0x81
#define VIVO_TAG_DATAWR        0x82
#define VIVO_TAG_DATAWR_STOP   0x83
#define VIVO_TAG_DATARD        0x85
#define VIVO_TAG_DATARD_STOP   0x87

enum {
	vQupResetState   = 0,
	vQupRunState     = 1,
	vQupPauseState   = 3,
	vQupStateMask    = 3,
	vQupStateValid   = 1U << 2,
	vQupOpReset      = 0xFF0,
	vQupI2cStatReset = 0xFFFFFC,
	vQupOutSvc       = 1U << 8,
	vQupInSvc        = 1U << 9,
	vQupMxInputDone  = 1U << 11,
	vQupPackEn        = 1U << 15,
	vQupUnpackEn      = 1U << 14,
	vQupMiniCoreI2c   = 2U << 8,
	vQupNVal          = 0xF,
	vQupOutStart      = 1U << 8,
	vQupOutData       = 2U << 8,
	vQupOutStop       = 3U << 8,
	vQupOutRec        = 4U << 8,
	vQupI2cNack       = 1U << 3,
	vQupInNotEmpty    = 1U << 5,
	vQupErrEn         = 0x7C,
	vI2cStatErrMask   = 0x38000FC,
};

/* 400 kHz from 19.2 MHz: fs_div = (19200000/400000/2)-3 = 21, hs_div = 3 */
#define VIVO_QUP_CLK_CTL_400K   ((3U << 8) | 21U)

static volatile uint32_t *gVivoQup;
static bool gVivoMapped;
static volatile uint32_t *gVivoGcc;
static bool gVivoGccMapped;
static volatile uint32_t *gVivoTlmm;
static bool gVivoTlmmMapped;

static inline uint32_t
vivo_rd(uint32_t off)
{
	return gVivoQup[off / 4];
}

static inline void
vivo_wr(uint32_t off, uint32_t v)
{
	gVivoQup[off / 4] = v;
}

static bool
vivo_qup_poll(uint32_t want)
{
	for (int i = 0; i < 2000; i++) {
		uint32_t s = vivo_rd(vQupState);
		if ((s & vQupStateValid) && ((s & vQupStateMask) == want)) {
			return true;
		}
		if ((i & 0xFF) == 0xFF) {
			IOSleep(1);
		}
	}
	return false;
}

static bool
vivo_qup_state(uint32_t state)
{
	vivo_wr(vQupState, state);
	return vivo_qup_poll(state);
}

static void
vivo_qup_reset(void)
{
	vivo_wr(vQupSwReset, 1);
	vivo_qup_poll(vQupResetState);
	vivo_wr(vQupConfig, 0);
	vivo_wr(vQupOperational, vQupOpReset);
	vivo_wr(vQupErrFlagsEn, vQupErrEn);
	vivo_wr(vQupConfig, vQupMiniCoreI2c | vQupNVal);
	/*
	 * Program SCL for real. See the VIVO_QUP_* block above: this used to
	 * be a literal 0, which is FS_DIV = 0, not "leave it alone".
	 */
	{
		uint32_t fs_div = ((VIVO_QUP_SRC_HZ / VIVO_QUP_BUS_HZ) / 2) - 3;
		uint32_t clk_ctl = (3U << 8) | (fs_div & 0xFF);
		vivo_wr(vQupI2cClkCtl, clk_ctl);
	}
	vivo_wr(vQupI2cStatus, vQupI2cStatReset);
}

/*
 * SCL timing -- values and rationale are in the VIVO_QUP_* block near the
 * register enum, because vivo_qup_reset() below needs them.
 */

/* 0 = ok, 1 = NACK (no device), -1 = hardware/timeout */
static int
vivo_i2c_wrrd(uint8_t addr, const uint8_t *wbuf, uint32_t wlen,
    uint8_t *rbuf, uint32_t rlen)
{
	uint8_t buf[32];
	uint32_t nb = 0;

	if (wlen > 8 || rlen > 8 || wlen + rlen + 8 > sizeof(buf)) {
		return -1;
	}
	/*
	 * QUP V2 byte tags, exactly as drivers/i2c/busses/i2c-qup.c builds
	 * them for qcom,i2c-qup-v2.x (the vivo DTB names i2c-qup-v2.2.1).
	 * The v1 word tags (1<<8 START / 2<<8 DATA) that the MSM8994 driver
	 * uses are NOT understood by this block: B195 showed the OUT FIFO
	 * still holding all 3 words with QUP_OUT_NOT_EMPTY set and no error
	 * flag, i.e. the QUP never decoded a single entry.
	 */
	buf[nb++] = VIVO_TAG_START;                    /* 0x81 */
	buf[nb++] = (uint8_t)(addr << 1);
	if (wlen > 0) {
		buf[nb++] = (rlen > 0) ? VIVO_TAG_DATAWR : VIVO_TAG_DATAWR_STOP;
		buf[nb++] = (uint8_t)wlen;
	}
	if (rlen > 0) {
		buf[nb++] = VIVO_TAG_START;            /* repeated START */
		buf[nb++] = (uint8_t)((addr << 1) | 1);
		buf[nb++] = VIVO_TAG_DATARD_STOP;      /* 0x87 */
		buf[nb++] = (uint8_t)rlen;
	}
	for (uint32_t i = 0; i < wlen; i++) {
		buf[nb++] = wbuf[i];
	}

	vivo_qup_reset();
	/*
	 * IO_MODES is only writable in RESET, and it is the single reason a
	 * transfer can never start: if the mode bits read back as BLOCK (1),
	 * the block waits for a BAM descriptor and ignores FIFO writes, which
	 * is exactly the out_cnt=3 / iomode=0xc0a5 seen on B217 and B219.
	 * Log the transition rather than assume the write landed.
	 */
	{
		uint32_t io_before = vivo_rd(vQupIoMode);
		vivo_wr(vQupIoMode, vQupPackEn | vQupUnpackEn);
		IOLog("VivoTouch: iomode 0x%08x -> 0x%08x (state 0x%08x, "
		    "mode0-3 = %u/%u; 0/0 = FIFO)\n",
		    io_before, vivo_rd(vQupIoMode), vivo_rd(vQupState),
		    vivo_rd(vQupIoMode) & 3U, (vivo_rd(vQupIoMode) >> 2) & 3U);
	}
	if (rlen > 0) {
		vivo_wr(vQupMxReadCnt, rlen);
	}
	/*
	 * Clear any stale service request before arming the FIFO. Writing 1
	 * to an OUT_SVC/IN_SVC bit clears it.
	 */
	vivo_wr(vQupOperational, vQupOutSvc | vQupInSvc);
	if (!vivo_qup_state(vQupRunState)) {
		IOLog("VivoTouch: RUN(1) failed, state 0x%x\n", vivo_rd(vQupState));
		return -1;
	}
	/*
	 * Do NOT rewrite I2C_CLK_CTL here. vivo_qup_reset() already set the
	 * divider while the block was in RESET, which is the only state in
	 * which that register may be written. B216 wrote it again in RUN and
	 * the QUP answered with I2C_STATUS 0x0c960000 -- error bit 23 with
	 * NACK clear and BUS_ACTIVE clear, i.e. it rejected the sequence, not
	 * the device. 100 kHz is also what we want: the external pull-ups on
	 * 8916_l6 are the only ones on the bus.
	 *
	 * Do NOT go through PAUSE either. B217 showed out_cnt=3 with
	 * eflags=0 after writing the tags in PAUSE and then switching to RUN:
	 * the QUP held all three words and never decoded one, so the transfer
	 * never started. The FIFO write itself is what arms the transfer, and
	 * it must happen in RUN -- which is the order mainline i2c-qup.c uses
	 * (set RUN, then qup_i2c_write_blk_data).
	 */
	/*
	 * Pack 4 tag/data bytes per FIFO word, little-endian. That is what
	 * QUP_PACK_EN expects: qup_i2c_write_blk_data() shifts each byte in
	 * at (j * 8) and writes a word once j wraps at 3.
	 */
	{
		uint32_t nwords = (nb + 3) / 4;
		for (uint32_t i = 0; i < nwords; i++) {
			uint32_t w = 0;
			for (uint32_t b = 0; b < 4; b++) {
				uint32_t idx = i * 4 + b;
				if (idx < nb) {
					w |= (uint32_t)buf[idx] << (b * 8);
				}
			}
			vivo_wr(vQupOutFifoBase, w);
		}
	}

	uint32_t want = (rlen > 0) ? (vQupMxInputDone | vQupInSvc) : vQupOutSvc;
	bool done = false;
	uint32_t istatus = 0, estatus = 0, op = 0;
	for (int i = 0; i < 500; i++) {
		istatus = vivo_rd(vQupI2cStatus);
		estatus = vivo_rd(vQupErrorFlags);
		op = vivo_rd(vQupOperational);
		if (istatus & vI2cStatErrMask) {
			break;
		}
		if (estatus & 0x7F) {
			break;
		}
		if (op & want) {
			done = true;
			break;
		}
		IOSleep(1);
	}
	vivo_wr(vQupOperational, vQupOutSvc | vQupInSvc);
	if (istatus & vI2cStatErrMask) {
		IOLog("VivoTouch: I2C_STATUS err 0x%08x (NACK=%d) "
		    "op=0x%x eflags=0x%08x iomode=0x%x out_cnt=%u in_cnt=%u "
		    "state=0x%x clk_ctl=0x%x\n",
		    istatus, (estatus & vQupI2cNack) != 0,
		    op, estatus, vivo_rd(vQupIoMode),
		    vivo_rd(vQupOutFifoCnt), vivo_rd(vQupInFifoCnt),
		    vivo_rd(vQupState), vivo_rd(vQupI2cClkCtl));
		return (estatus & vQupI2cNack) ? 1 : -1;
	}
	if (estatus & 0x7F) {
		IOLog("VivoTouch: QUP ERROR_FLAGS 0x%08x (NACK=%d)\n",
		    estatus, (estatus & vQupI2cNack) != 0);
		return (estatus & vQupI2cNack) ? 1 : -1;
	}
	if (!done) {
		IOLog("VivoTouch: timeout op=0x%x istatus=0x%x eflags=0x%x "
		    "iomode=0x%x out_cnt=%u in_cnt=%u state=0x%x\n",
		    op, istatus, estatus, vivo_rd(vQupIoMode),
		    vivo_rd(vQupOutFifoCnt), vivo_rd(vQupInFifoCnt),
		    vivo_rd(vQupState));
		return -1;
	}

	if (rlen > 0) {
		uint32_t pos = 0;
		uint32_t dval = 0;
		for (uint32_t i = 0; i < rlen; i++) {
			if ((i & 1) == 0) {
				if ((vivo_rd(vQupOperational) & vQupInNotEmpty) == 0) {
					IOLog("VivoTouch: IN FIFO underrun at %u/%u\n",
					    i, rlen);
					return -1;
				}
				dval = vivo_rd(vQupInFifoBase);
				rbuf[pos++] = (uint8_t)(dval & 0xFF);
			} else {
				rbuf[pos++] = (uint8_t)((dval >> 16) & 0xFF);
			}
		}
	}
	return 0;
}

/*
 * One-shot bus probe. Reads RMI4 register 0x0000 (device status) with the
 * standard two-byte RMI4 addressing. A NACK means "no device answering at
 * 0x20"; a timeout or a register read of all-ones means the QUP block is not
 * clocked and the GCC path becomes necessary.
 */
/*
 * I2C bus clear.
 *
 * B204 measured the idle bus and got sda=0 scl=1 with the SoC's internal
 * pull-up enabled on both pads. That is not a weak-pull-up result (SCL
 * proves the pull-up works) -- SDA is being held down by something on the
 * bus. The classic cause is a slave parked mid-byte: it has shifted out a
 * partial byte and is waiting for SCL edges, so it keeps SDA low forever.
 * Nothing on the master side can fix that except clocking it out.
 *
 * A wedged slave is very likely here and it is our own doing: B190-B196 ran
 * these transfers with QUP_I2C_CLK_CTL = 0 (FS_DIV = 0, SCL at ~9 MHz).
 * Every one of those aborted mid-byte, and the touch IC is not power-cycled
 * by a warm reboot -- its rail stays up -- so it can still be sitting in
 * that state.
 *
 * The fix is the standard one: take SCL as a plain GPIO, clock it nine times
 * so any partial byte drains, then issue a STOP (SDA rises while SCL is
 * high). Then hand both pins back to BLSP5 and report whether SDA came up.
 * If SDA is STILL low after this, the line is being clamped by an unpowered
 * device (its ESD diode to a dead VDD rail) and no amount of clocking helps
 * -- that is the case that genuinely needs the RPM rail.
 */
static void
vivo_bus_clear(uint32_t *sda_out, uint32_t *scl_out)
{
	const uint32_t drv = 2U << VIVO_TLMM_DRV_SHFT;
	const uint32_t oe  = 1U << VIVO_TLMM_OE_BIT;
	uint32_t cfg;

	/* SDA: plain input with pull-up (func 0, no output enable). */
	cfg = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | VIVO_TLMM_PULL_UP | drv;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = cfg;

	/* SCL: plain output, starting high (idle). */
	cfg = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | VIVO_TLMM_PULL_UP | drv | oe;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = cfg;
	gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] = (1U << 1);
	IOSleep(1);

	/*
	 * Count what actually reached the pin, don't assume it.
	 *
	 * Every "SCL is healthy" claim in this driver rests on readings of 1,
	 * and an external pull-up produces 1 whether or not the pad is
	 * driving. If the SCL pad cannot pull the line LOW then these nine
	 * clocks never happen, a slave parked mid-byte never drains, and the
	 * recovery is theatre. Count the edges the pad really produced.
	 */
	{
		int edges = 0;
		uint32_t prev = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
		uint32_t lo = 1, hi = 1;

		for (int i = 0; i < 9; i++) {
			gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] = 0;
			IOSleep(1);
			lo = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] = (1U << 1);
			IOSleep(1);
			hi = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
			if (lo != prev) {
				edges++;
			}
			if (hi != lo) {
				edges++;
			}
			prev = hi;
		}
		IOLog("VivoTouch: bus clear clocked %d edges, scl lo=%u hi=%u "
		    "(18 = all nine clocks reached the pin; lo=1 => SCL cannot "
		    "be pulled low)\n", edges, lo, hi);
	}

	/* STOP: SCL high, SDA low -> SDA high. Needs SDA drivable. */
	cfg = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | VIVO_TLMM_PULL_UP | drv | oe;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = cfg;
	gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = 0;
	IOSleep(1);
	gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = (1U << 1);
	IOSleep(1);

	/* Back to BLSP5 func 2 with pull-ups. */
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | (2U << VIVO_TLMM_FUNC_SHFT) |
	    VIVO_TLMM_PULL_UP | drv;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | (2U << VIVO_TLMM_FUNC_SHFT) |
	    VIVO_TLMM_PULL_UP | drv;
	IOSleep(2);

	if (sda_out) {
		*sda_out = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
	}
	if (scl_out) {
		*scl_out = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
	}
}

/*
 * Bit-banged I2C.
 *
 * Why this exists: B217/B219 left the QUP path stuck with out_cnt=3 and
 * iomode=0xc0a5 -- the block reads back as BLOCK mode in both directions,
 * so it ignores FIFO writes and no tag sequence will ever move. Rather than
 * keep guessing at QUP state-machine details, drive the two lines as plain
 * GPIOs. RMI4 needs a few hundred bytes per touch frame at most; even a
 * 1 ms half-period (roughly 500 Hz) reads a PDT entry in ~150 ms, which is
 * more than adequate for bring-up.
 *
 * Open-drain, which matters: SDA is only ever driven LOW, and released
 * (output enable cleared, internal pull-up on) for a high. That way the
 * slave can pull SDA down during an ACK without fighting our pad -- a
 * push-pull high would do exactly that.
 *
 * The pins are handed back to BLSP5 (func 2) before returning, so a later
 * QUP attempt still sees a correctly muxed bus.
 */
static void
vivo_bb_input(int pin)
{
	gVivoTlmm[VIVO_TLMM_CFG(pin) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(pin) / 4] & ~VIVO_TLMM_FIELD_MASK) |
	    VIVO_TLMM_PULL_UP | (2U << VIVO_TLMM_DRV_SHFT);
}

static void
vivo_bb_output(int pin, uint32_t level)
{
	gVivoTlmm[VIVO_TLMM_CFG(pin) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(pin) / 4] & ~VIVO_TLMM_FIELD_MASK) |
	    VIVO_TLMM_PULL_UP | (2U << VIVO_TLMM_DRV_SHFT) |
	    (1U << VIVO_TLMM_OE_BIT);
	gVivoTlmm[VIVO_TLMM_IO(pin) / 4] = level ? (1U << 1) : 0;
}

/*
 * Half-period delay: 10 us, i.e. ~50 kHz.
 *
 * B220-B224 used IOSleep(1) = 1 ms per half period, so one six-byte RMI4
 * read took about 270 ms. No real host clocks a bus that slowly, and a
 * Synaptics part that times out mid-transfer abandons the read and leaves
 * SDA where it stopped -- which reads back as a string of zeros and looks
 * exactly like a dead register file.
 *
 * 10 us rather than 5 us (100 kHz): the rise time is set by the external
 * pull-up, and this board's are not known to be strong. 50 kHz still turns
 * a six-byte read into ~1.5 ms, which is three orders of magnitude better
 * than what we had. Uses the 19.2 MHz counter this file already relies on
 * (us = ticks*10/192, so 10 us = 192 ticks).
 */
static inline void
vivo_bb_delay(void)
{
	uint64_t end = mach_absolute_time() + 192;

	while (mach_absolute_time() < end) {
		;
	}
}

static void
vivo_bb_restore_bus(void)
{
	const uint32_t bus = (2U << VIVO_TLMM_FUNC_SHFT) |
	    VIVO_TLMM_PULL_UP | (2U << VIVO_TLMM_DRV_SHFT);

	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | bus;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | bus;
	IOSleep(2);
}

/*
 * SCL as open-drain, with clock-stretch detection.
 *
 * This matters more than it looks. Our SCL was push-pull, so a slave that
 * holds SCL low to stretch the clock -- which a touch controller does while
 * it fetches a register -- simply loses, and we clock bits out of a device
 * that was not ready for them. The device then shifts out whatever is in
 * its output latch, which is typically all zeros.
 *
 * Releasing SCL and *waiting for it to actually read high* is what a real
 * I2C master does. The count of stretches is reported, because a nonzero
 * value is direct evidence that the slave was being overrun.
 */
static uint32_t gVivoBbStretch;

static void
vivo_bb_scl_low(void)
{
	vivo_bb_output(VIVO_I2C_SCL_PIN, 0);
}

/* 1 = line is high (or went high), 0 = slave is still holding it low */
static uint32_t
vivo_bb_scl_release(void)
{
	uint32_t i;

	vivo_bb_input(VIVO_I2C_SCL_PIN);
	for (i = 0; i < 1000; i++) {
		if (gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U) {
			if (i > 0) {
				gVivoBbStretch++;
			}
			return 1;
		}
		vivo_bb_delay();
	}
	gVivoBbStretch++;
	return 0;
}

static void
vivo_bb_start(void)
{
	vivo_bb_input(VIVO_I2C_SDA_PIN);
	vivo_bb_scl_release();
	vivo_bb_delay();
	vivo_bb_output(VIVO_I2C_SDA_PIN, 0);
	vivo_bb_delay();
	vivo_bb_scl_low();
	vivo_bb_delay();
}

static void
vivo_bb_stop(void)
{
	vivo_bb_scl_low();
	vivo_bb_output(VIVO_I2C_SDA_PIN, 0);
	vivo_bb_delay();
	vivo_bb_scl_release();
	vivo_bb_delay();
	vivo_bb_input(VIVO_I2C_SDA_PIN);
	vivo_bb_delay();
}

static void
vivo_bb_wbit(uint32_t b)
{
	if (b) {
		vivo_bb_input(VIVO_I2C_SDA_PIN);
	} else {
		vivo_bb_output(VIVO_I2C_SDA_PIN, 0);
	}
	vivo_bb_delay();
	vivo_bb_scl_release();
	vivo_bb_delay();
	vivo_bb_scl_low();
	vivo_bb_delay();
}

static uint32_t
vivo_bb_rbit(void)
{
	uint32_t v;

	vivo_bb_input(VIVO_I2C_SDA_PIN);
	vivo_bb_delay();
	vivo_bb_scl_release();
	vivo_bb_delay();
	v = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
	vivo_bb_scl_low();
	vivo_bb_delay();
	return v;
}

/* 0 = ACK (slave pulled SDA low), 1 = NACK */
static uint32_t
vivo_bb_wbyte(uint8_t b)
{
	for (int i = 7; i >= 0; i--) {
		vivo_bb_wbit((b >> i) & 1U);
	}
	return vivo_bb_rbit();
}

static uint8_t
vivo_bb_rbyte(uint32_t ack)
{
	uint8_t v = 0;

	for (int i = 7; i >= 0; i--) {
		v = (uint8_t)((v << 1) | vivo_bb_rbit());
	}
	if (ack) {
		vivo_bb_output(VIVO_I2C_SDA_PIN, 0);
	} else {
		vivo_bb_input(VIVO_I2C_SDA_PIN);
	}
	vivo_bb_delay();
	vivo_bb_scl_release();
	vivo_bb_delay();
	vivo_bb_scl_low();
	vivo_bb_delay();
	vivo_bb_input(VIVO_I2C_SDA_PIN);
	return v;
}

/* 0 = ok, 1 = NACK, -1 = line stuck / refused */
static int
vivo_bb_xfer_ex(uint8_t addr, const uint8_t *w, uint32_t wlen,
    uint8_t *r, uint32_t rlen, bool stop_between)
{
	int rc = 0;
	uint32_t i;

	/*
	 * Refuse to run on a line that is already low.
	 *
	 * A stuck-low SDA reads as 0 for every data bit AND as 0 for every
	 * ACK, so a transfer on a clamped bus "succeeds" and returns all
	 * zeros -- which is exactly what B220 produced. Check first, so a
	 * zero-filled result can never be mistaken for a silent device.
	 */
	vivo_bb_input(VIVO_I2C_SDA_PIN);
	vivo_bb_input(VIVO_I2C_SCL_PIN);
	vivo_bb_delay();
	vivo_bb_delay();
	if ((gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U) == 0) {
		IOLog("VivoTouch: BITBANG abort: SDA already low before START\n");
		vivo_bb_restore_bus();
		return -2;
	}

	vivo_bb_start();
	if (vivo_bb_wbyte((uint8_t)(addr << 1)) != 0) {
		rc = 1;
		goto out;
	}
	for (i = 0; i < wlen; i++) {
		if (vivo_bb_wbyte(w[i]) != 0) {
			rc = 1;
			goto out;
		}
	}
	if (rlen > 0) {
		/*
		 * Two forms, because they are not equivalent to every slave.
		 * Synaptics' own driver does i2c_master_send() followed by
		 * i2c_master_recv(), i.e. a STOP between the address write and
		 * the read -- not a repeated START. Both are legal I2C, but a
		 * part that only implements the former will ACK the read
		 * address and then clock out zeros, which is exactly what
		 * B221/B222 saw.
		 */
		if (stop_between) {
			vivo_bb_stop();
			IOSleep(1);
		}
		vivo_bb_start();
		if (vivo_bb_wbyte((uint8_t)((addr << 1) | 1U)) != 0) {
			rc = 1;
			goto out;
		}
		for (i = 0; i < rlen; i++) {
			r[i] = vivo_bb_rbyte(i + 1 < rlen);
		}
	}
out:
	vivo_bb_stop();
	vivo_bb_restore_bus();
	return rc;
}

static int
vivo_bb_xfer(uint8_t addr, const uint8_t *w, uint32_t wlen,
    uint8_t *r, uint32_t rlen)
{
	return vivo_bb_xfer_ex(addr, w, wlen, r, rlen, false);
}

static int vivo_bb_rd(uint8_t reg, uint8_t *out, uint32_t n);

static void
vivo_wait_ms_since(uint64_t t0, uint32_t ms)
{
	uint64_t end = t0 + (uint64_t)ms * 19200ULL;   /* 19.2 MHz */

	/*
	 * Spin, do not sleep. IOSleep(1) rounds up to a scheduling tick,
	 * so the 3 ms and 8 ms samples would both land at the same
	 * ~10 ms instant and the whole early part of the sweep would
	 * collapse into one point.
	 */
	while (mach_absolute_time() < end) {
		;
	}
}

/*
 * One-byte-address read, the other RMI4-over-I2C convention.
 *
 * There are two in the wild: a 16-bit address sent as [page, register], and
 * a plain 8-bit register with the page changed separately via 0xFF. The
 * driver has only ever used the first. Both are exercised here, because a
 * wrong convention produces exactly the same all-zero result as a dead
 * register file -- so testing one and not the other cannot distinguish them.
 */
static int
vivo_bb_rd1(uint8_t reg, uint8_t *out, uint32_t n)
{
	return vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, &reg, 1, out, n, true);
}

/* One-byte-register write: [reg, value] then STOP. */
static int
vivo_bb_wr1(uint8_t reg, uint8_t val)
{
	uint8_t w[2];

	w[0] = reg;
	w[1] = val;
	return vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w, 2, NULL, 0, true);
}

static void vivo_bb_dump_page(const char *tag, bool one_byte_addr);

/*
 * Is the 1-byte map a register file, or a stream?
 *
 * The dump shows a strict period-5 pattern (three non-zero bytes, two zero)
 * from 0x18 to 0x47, which is regular enough to be suspicious. A real
 * register file returns the SAME byte every time the same address is read;
 * a FIFO being drained, an auto-incrementing window, or a misaligned view of
 * a wider structure will not. Read a few addresses several times each, and
 * interleave a read of an unrelated address so a pointer that simply advances
 * per transaction is also caught.
 */
static void
vivo_bb_stability(void)
{
	static const uint8_t probe[] = { 0x18, 0x9B, 0x13, 0xE0 };
	char line[160];
	int n = 0;

	line[0] = '\0';
	for (uint32_t i = 0; i < sizeof(probe); i++) {
		for (uint32_t k = 0; k < 5; k++) {
			uint8_t v = 0;

			vivo_bb_rd1(probe[i], &v, 1);
			n += snprintf(line + n, sizeof(line) - (size_t)n,
			    "%02x=%02x ", probe[i], v);
			if (n >= (int)sizeof(line) - 8) {
				break;
			}
		}
	}
	IOLog("VivoTouch: STABLE (same addr x5 each) %s (identical "
	    "values => register file; drifting => stream/FIFO)\n", line);
}

/*
 * Sweep RMI4 pages.
 *
 * Page selection on RMI4-over-I2C is a write of the page number to register
 * 0xFF, not a byte in the address. Nothing has ever done that here, so every
 * read so far has landed on whatever page the part happened to be on. The
 * map found on that default page does not look like page 0 (0x00..0x0F are
 * zero, where F01's query block should be), which is consistent with the part
 * sitting on a ROM/config page instead.
 */
static void
vivo_bb_page_sweep(void)
{
	static const char *tags[] = { "pg0", "pg1", "pg2", "pg3" };

	for (uint32_t p = 0; p < 4; p++) {
		int rc = vivo_bb_wr1(0xFF, (uint8_t)p);

		IOLog("VivoTouch: PAGE select 0xFF=%u -> rc=%d\n", p, rc);
		vivo_bb_dump_page(tags[p], true);
	}
	/*
	 * Leave the part on page 0. The page register is sticky and nothing
	 * else resets it, so a sweep that ends on page 3 leaves every later
	 * read looking at the wrong page -- which is exactly what happened
	 * to the F11 sampler in B241.
	 */
	vivo_bb_wr1(0xFF, 0x00);
}

/*
 * Dump all 256 registers of page 0, one byte at a time.
 *
 * Byte-at-a-time on purpose: a block read returning zeros is ambiguous,
 * because a broken burst is indistinguishable from a device with nothing
 * to say. Only rows containing a non-zero byte are printed, so an all-zero
 * page costs one summary line instead of 32 rows of noise; `failed` is
 * counted separately so a bus failure cannot masquerade as a live map.
 *
 * Full 0x00..0xFF matters: F01's query/control/data sit at 0x00..0x11, but
 * the PDT descriptors sit at the TOP of the page (the Synaptics dsx driver
 * scans them downward from ~0xEE), so a 0x00..0x7F dump would miss the very
 * table that identifies the part.
 */
static void
vivo_bb_dump_page(const char *tag, bool one_byte_addr)
{
	uint8_t map[256];
	uint32_t nz = 0, nfail = 0;

	for (uint32_t r = 0; r < 256; r++) {
		int rc;

		map[r] = 0;
		rc = one_byte_addr ? vivo_bb_rd1((uint8_t)r, &map[r], 1)
		    : vivo_bb_rd((uint8_t)r, &map[r], 1);
		if (rc != 0) {
			map[r] = 0xAA;          /* mark the failed read */
			nfail++;
			continue;               /* a failure is not a value */
		}
		if (map[r] != 0x00) {
			nz++;
		}
	}

	for (uint32_t r = 0; r < 256; r += 8) {
		bool row_nz = false;

		for (uint32_t k = 0; k < 8; k++) {
			if (map[r + k] != 0x00) {
				row_nz = true;
				break;
			}
		}
		if (!row_nz) {
			continue;
		}
		IOLog("VivoTouch: MAP0[%s] %02x: %02x %02x %02x %02x %02x "
		    "%02x %02x %02x\n", tag, r, map[r], map[r + 1],
		    map[r + 2], map[r + 3], map[r + 4], map[r + 5],
		    map[r + 6], map[r + 7]);
	}
	IOLog("VivoTouch: MAP0[%s] nonzero=%u/256 failed=%u (0xAA = read "
	    "failed; 0/0 => no register file at all; >0 => map is live)\n",
	    tag, nz, nfail);
}

/*
 * Page-0 register map dump, plus a boot timeline.
 *
 * This is the probe that should have been run first. Everything the driver
 * had read before it came from registers 0x00..0x05 of page 0, and the only
 * writes ever attempted went to 0x0E and 0x0F. That range is a bad choice:
 *
 *   - 0x00..0x0D are F01 query bytes, several of which are legitimately
 *     0x00 on a healthy part, so an all-zero read proves nothing.
 *   - 0x0E/0x0F are F01 control/command. A command register reads back 0 by
 *     design and a query register is read-only, so "wrote 0x03, read 0x00"
 *     and "wrote 0x00 to 0x0E, ATTN unchanged" are both exactly what a
 *     working chip returns.
 *
 * So no earlier read and no earlier write could have distinguished "no
 * register file" from "healthy part asked the wrong questions". Dump the
 * whole page instead, under both addressing conventions.
 *
 * The timeline samples 0x0E rather than 0x00, so a register window that
 * only exists briefly during power-up is still caught.
 */
static void
vivo_bb_boot_timeline(void)
{
	static const uint32_t at_ms[] = { 3, 8, 15, 30, 60, 120, 250, 500 };
	uint64_t t0;

	/*
	 * Power-cycle the rails that actually feed this part (l16 = VDD_ANA,
	 * l6 = VIO -- see the rail-vote block; l17 belongs to the disabled
	 * rmi4 node and feeds the panel instead).
	 *
	 * Order follows the canonical Synaptics bring-up: reset asserted
	 * while VDD rises, VIO after VDD, then reset released.
	 *
	 * LDO6 IS NEVER TURNED OFF. It is not a touch-private rail, whatever
	 * its name in the touch node suggests. From this device's own DTB
	 * (vivo.dtb, phandle 0x61 = 8916_l6):
	 *
	 *   qcom,mdss-dsi-ctrl   vddio-supply = <0x61>
	 *   qcom,mdss_dsi_pll    vddio-supply = <0x61>
	 *   rmi_i2c@20           vcc_i2c-supply = <0x61>   (touch, 1.8 V)
	 *   TMD2771 / lis3dh / yas533  vddio / vio = <0x61>
	 *
	 * so LDO6 is the DSI controller's and DSI PLL's I/O rail. Dropping it
	 * for even 150 ms after the kernel has initialised the panel kills the
	 * DSI link, and nothing re-initialises it: this driver is the only
	 * code in the tree that ever votes LDOA 6 or 16, so the display driver
	 * inherits the bootloader's state and never restores what we drop.
	 * That is the "progress bar reaches the end and the screen goes dark"
	 * failure, four times per boot (seq A/B/C/D).
	 *
	 * LDO16 is genuinely touch-only (its sole consumer is this node's
	 * vdd_ana), so it is still cycled, and the reset is a GPIO anyway.
	 */
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 16, false);
	IOSleep(200);
	vivo_bb_output(VIVO_TS_RESET_PIN, 0);
	vivo_bb_output(VIVO_TS_ATTN_PIN, 1);
	IOSleep(10);
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 16, true);
	op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 16, 1800000);
	IOSleep(5);
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 6, true);
	op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 6, 1800000);
	/*
	 * Proof in the ring that the fixed policy is what ran. Without this,
	 * "the UI came back" is ambiguous between the rail fix and something
	 * else that changed; and if the panel is still dark, the absence of
	 * this line would mean the old kernel was flashed, not that the fix
	 * failed.
	 */
	IOLog("VivoTouch: RAILS l16=VDD_ANA(cycled) l6=DSI-IO(kept ON) "
	    "-- LDO6 is never disabled\n");
	IOSleep(5);
	t0 = mach_absolute_time();
	vivo_bb_input(VIVO_TS_RESET_PIN);
	vivo_bb_input(VIVO_TS_ATTN_PIN);

	for (uint32_t i = 0; i < sizeof(at_ms) / sizeof(at_ms[0]); i++) {
		uint8_t v = 0;
		uint32_t a, actual;
		int rc;

		vivo_wait_ms_since(t0, at_ms[i]);
		actual = (uint32_t)((mach_absolute_time() - t0) / 19200ULL);
		rc = vivo_bb_rd(0x0E, &v, 1);
		a = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
		/*
		 * Log the time actually observed, not the time requested:
		 * each read costs real microseconds and the samples drift
		 * later than the table says.
		 */
		IOLog("VivoTouch: TIMELINE want=%ums actual=%ums rc=%d "
		    "reg0e=%02x attn=%u\n", at_ms[i], actual, rc, v, a);
	}

	/*
	 * The 2-byte-address dump is deliberately not repeated here: B239
	 * established it returns 0/256 while the 1-byte form returns
	 * 136/256. Re-testing it every boot would only spend ring space
	 * that the early probe cannot afford to lose to eviction.
	 */
	vivo_bb_dump_page("1byte", true);
	vivo_bb_stability();
	vivo_bb_page_sweep();
}

/*
 * F11 finger-report sampler.
 *
 * The one-shot probe above runs at init, so it can only ever show the idle
 * state. Verifying that F11 actually reports fingers needs a human touching
 * the panel, and the ramoops ring is tail-only -- so the sample has to be
 * taken LATE in the boot, near the reset, for it to survive to the dump.
 *
 * Hence a thread rather than another one-shot probe: it samples F11's data
 * block (0x15, 16 bytes, per the PDT entry at 0xDD) every 250 ms for the
 * whole boot and logs only when the contents change. Touching the screen at
 * any point therefore leaves a trail, and the last entries before the reset
 * are the ones the ring keeps.
 *
 * Two deliberate choices:
 *   - a heartbeat every 60 samples (~15 s) with a sample counter, so "no F11
 *     lines" can be told apart from "the sampler never ran" or "the window
 *     was evicted";
 *   - change-logs throttled to at most one per 500 ms, so a finger held down
 *     cannot flood the 256 KiB ring and push its own history out.
 */
static volatile uint32_t gVivoF11Samples;
static volatile uint32_t gVivoF11Changes;
static volatile uint32_t gVivoF11BusErrors;

/*
 * Hand real coordinates to the digitizer.
 *
 * x_fp16/y_fp16 are 16.16 fixed point normalised to 0..1 -- the synthetic
 * taps in OP2Digitizer use 0x8000 for centre, so 0x10000 is full scale, not
 * the pixel count. Normalise by the sensor's own range, which the DT gives
 * as ts-dimension 0x460 x 0x7c9 (1120 x 1993) and which the corner test
 * confirmed (observed maxima X~1115, Y~1899).
 */
extern "C" void op2_digitizer_post(uint32_t touchDown, uint32_t x_fp16,
    uint32_t y_fp16, uint32_t z_raw);
/* Declared again here, next to its only caller: the file-scope prototype
 * above was not resolving inside this thread for reasons not worth chasing
 * when one line at the call site is unambiguous. */
extern "C" void op2_digitizer_queue_probe(void);
extern "C" uint32_t op2_digitizer_autoinput_mode(void);
/* Same quirk as op2_digitizer_queue_probe above: the file-scope prototype
 * does not resolve inside this thread, so it is declared again here. */
extern "C" void op2_home_button_post(uint32_t down);

#define VIVO_TS_MAX_X   1120
#define VIVO_TS_MAX_Y   1993

/*
 * Capacitive keys and the bottom-edge home swipe.
 *
 * The three keys under the panel are NOT GPIOs on this board. vivo.dtb
 * describes them as virtual keys on the touch sensor, in the same node as
 * the digitizer:
 *
 *   ts-virt-key = "0x01:139:64:893:90:64  0x01:251:154:893:90:64
 *                  0x01:172:244:893:90:64 0x01:251:332:893:87:64
 *                  0x01:158:416:893:80:64";
 *
 * That is enable:keycode:x:y:w:h in a 480x960 space -- the panel is 480x854
 * (lcd-dimension-x/y) and the key strip sits below it. 251 marks the gaps
 * between real keys; 139 is menu, 172 is home, 158 is back, and only 172
 * has an iOS meaning.
 *
 * This is why the home button "does nothing": a press on it arrives as a
 * normal touch at the bottom edge of the display, so SpringBoard sees a tap
 * on empty screen. Scaled to the sensor's 1120x1993 that strip is
 * Y 1854..1987, with menu at X 149..359, home at 569..779, back at
 * 971..1157.
 *
 * Boot args: op2_vkey=0 disables the block; op2_vkey_y=<raw Y> overrides
 * the strip start. The 960-space is inferred from the DT, so the first boot
 * is expected to print the raw X/Y of every press -- that is the
 * measurement that corrects vkey_y0 if it is wrong.
 */
#define VIVO_VKEY_Y0_DEFAULT  1854u
#define VIVO_VKEY_Y1          1987u
#define VIVO_EDGE_Y0          1754u   /* bottom 12%: home-swipe start */
#define VIVO_EDGE_TRAVEL       200u   /* ~10% of the panel height */
#define VIVO_KEY_HOME           172u

struct vivo_vkey_rect {
	uint32_t x0, x1, code;
};

static const struct vivo_vkey_rect vivo_vkey_rects[] = {
	{  149,  359, 139 },  /* menu */
	{  569,  779, VIVO_KEY_HOME },
	{  971, 1157, 158 },  /* back */
};

static uint32_t
vivo_vkey_lookup(uint32_t x)
{
	uint32_t i;

	for (i = 0; i < sizeof(vivo_vkey_rects) / sizeof(vivo_vkey_rects[0]);
	    i++) {
		if (x >= vivo_vkey_rects[i].x0 &&
		    x < vivo_vkey_rects[i].x1) {
			return vivo_vkey_rects[i].code;
		}
	}
	return 0;
}

/*
 * One Home click. 120 ms is the hold the wake pulse uses (case 0 -> case 18
 * in OP2Digitizer), i.e. the one duration known to read as a single click
 * rather than a double -- a double would open the app switcher instead.
 */
static void
vivo_home_click(void)
{
	op2_home_button_post(1);
	IOSleep(120);
	op2_home_button_post(0);
}

static void
vivo_f11_thread(__unused void *param, __unused wait_result_t wr)
{
	uint8_t prev[16];
	bool have_prev = false;
	uint32_t last_log = 0;
	uint32_t i;
	uint32_t prev_down = 0;
	uint32_t last_xf = 0, last_yf = 0;

	/*
	 * Virtual-key / home-swipe state. heldKey is the keycode currently
	 * down (0 = none) so a held key posts exactly one down and one up.
	 */
	uint32_t heldKey = 0;
	bool     edgeArmed = false;
	bool     touchPosted = false;
	uint32_t edgeStart = 0, edgeMin = 0;
	/*
	 * A stroke that began on the virtual-key strip, tracked from press to
	 * release independently of what the current sample says. stripGesture
	 * latches once the travel qualifies, so the decision cannot be lost on
	 * the way back down.
	 */
	bool     stripDown = false;
	bool     stripGesture = false;
	uint32_t stripStartY = 0, stripMinY = 0;
	uint32_t vkeyPresses = 0, swipeCount = 0;
	uint32_t vkeyOn = 1;
	uint32_t vkeyY0 = VIVO_VKEY_Y0_DEFAULT;
	{
		uint32_t v = 0;

		if (PE_parse_boot_argn("op2_vkey", &v, sizeof(v))) {
			vkeyOn = v;
		}
		v = 0;
		if (PE_parse_boot_argn("op2_vkey_y", &v, sizeof(v)) &&
		    v > VIVO_EDGE_Y0) {
			vkeyY0 = v;
		}
	}
	IOLog("OP2 VKEY: virtual keys %s, strip Y>=%u, home swipe from "
	    "Y>=%u travel>=%u\n", vkeyOn ? "enabled" : "disabled",
	    vkeyY0, VIVO_EDGE_Y0, VIVO_EDGE_TRAVEL);

	/*
	 * Wait out the one-shot probe: it power-cycles the rails and drives
	 * the bus directly, so sampling concurrently would fight it.
	 */
	IOSleep(10000);

	/*
	 * Select page 0 ONCE, not per sample.
	 *
	 * The page register is sticky, and the only thing that moves it is the
	 * probe's own page sweep, which has already finished by now. B241 read
	 * page 3 for its whole run because the sweep left it there; but B242
	 * then wrote 0xFF before every single sample and the device failed to
	 * return to fastboot, so the repeated write is the one behaviour that
	 * changed between a cycle that completed and one that did not. Write
	 * once, then keep the sampler strictly read-only.
	 */
	vivo_bb_wr1(0xFF, 0x00);

	for (;;) {
		uint8_t cur[16];
		uint8_t f01 = 0;
		uint32_t diff = 0;
		int rc = 0;

		/*
		 * F01 device status (data base 0x13). Reading it is what
		 * clears the interrupt, which is why ATTN sat low in B241:
		 * nothing ever acknowledged it.
		 */
		rc |= vivo_bb_rd1(0x13, &f01, 1);

		for (i = 0; i < 16; i++) {
			cur[i] = 0;
			rc |= vivo_bb_rd1((uint8_t)(0x15 + i), &cur[i], 1);
		}

		/*
		 * A failed read is not a sample. Back off instead of spinning
		 * on a bus that may be wedged: 17 failed transactions per
		 * iteration, each burning up to 10 ms per stuck clock bit, is
		 * how a sampler turns into a hang.
		 */
		if (rc != 0) {
			gVivoF11BusErrors++;
			if (gVivoF11BusErrors < 4 ||
			    (gVivoF11BusErrors % 40) == 0) {
				IOLog("VivoTouch: F11 bus error rc=%d "
				    "(total %u), backing off 2s\n", rc,
				    (unsigned)gVivoF11BusErrors);
			}
			IOSleep(2000);
			continue;
		}

		gVivoF11Samples++;

		/*
		 * Deliver to the HID layer.
		 *
		 * State byte 0 holds finger 0's 2-bit state (0 = absent,
		 * 1 = present). The absolute record starts at byte 3, not
		 * byte 1, because this part reports 10 fingers and the state
		 * bytes come first -- DIV_ROUND_UP(10,4) = 3 of them. Reading
		 * from byte 1 yields X_low = Y_low = 0 forever, which is what
		 * made the first decode attempt look like nonsense.
		 */
		{
			uint32_t down = cur[0] & 0x03U;
			uint32_t X = 0, Y = 0;

			if (down != 0) {
				X = ((uint32_t)cur[3] << 4) |
				    (cur[5] & 0x0FU);
				Y = ((uint32_t)cur[4] << 4) |
				    (cur[5] >> 4);
			}

			uint32_t key = 0;
			if (down != 0 && vkeyOn != 0 && Y >= vkeyY0) {
				key = vivo_vkey_lookup(X);
			}
			bool inStrip = (vkeyOn != 0 && Y >= vkeyY0);

			/*
			 * A stroke that began on the strip is tracked as ONE
			 * thing -- stripDown -- from the press until the
			 * release, whatever it does in between. It must not be
			 * re-derived from the current sample, because the
			 * strip is only 133 raw units tall (1854..1987) while a
			 * gesture needs 200 of travel: the finger leaves the
			 * strip long before the gesture is satisfied.
			 *
			 * B270 derived it from the sample instead, so `key`
			 * became 0 the moment Y dropped below vkeyY0 -- after
			 * 47 units of travel, with stripSwipe still false --
			 * and control fell through to the "not a strip touch"
			 * branch, which posted Home *up* and abandoned the
			 * stroke. A strip swipe could therefore never complete,
			 * which is exactly what the operator reported.
			 *
			 * `!touchPosted` is the other half: a finger that
			 * starts on the screen and slides down into the strip
			 * has already been delivered to SpringBoard, so it must
			 * keep being delivered there -- starting a strip stroke
			 * on it would drop the touch-up and leave a finger
			 * stuck down.
			 */
			if (down != 0 && (stripDown || (inStrip && !touchPosted))) {
				if (!stripDown) {
					stripDown = true;
					stripGesture = false;
					stripStartY = Y;
					stripMinY = Y;
					heldKey = key;   /* 0 when the finger
					                  * landed in a gap */
					if (heldKey != 0) {
						vkeyPresses++;
						IOLog("OP2 VKEY: code=%u down "
						    "X=%u Y=%u%s\n", heldKey,
						    X, Y,
						    heldKey == VIVO_KEY_HOME ?
						    " (home)" : "");
					}
				} else {
					if (Y < stripMinY) {
						stripMinY = Y;
					}
					if (!stripGesture &&
					    (stripStartY - stripMinY) >=
					    VIVO_EDGE_TRAVEL) {
						stripGesture = true;
						IOLog("OP2 SWIPE: strip "
						    "key=%u Y=%u -> %u "
						    "travel=%u, gesture\n",
						    heldKey, stripStartY,
						    stripMinY,
						    stripStartY - stripMinY);
					}
				}
				touchPosted = false;
				prev_down = 0;
			} else if (stripDown) {
				/*
				 * Release. Nothing was posted on the way down,
				 * so there is no half-pressed key to cancel and
				 * no chance of the cancel reading as a second
				 * click: one stroke produces exactly one event.
				 */
				uint32_t travel = stripStartY - stripMinY;
				IOLog("OP2 SWIPE: strip release Y=%u -> %u "
				    "travel=%u (need %u) key=%u gesture=%u\n",
				    stripStartY, stripMinY, travel,
				    VIVO_EDGE_TRAVEL, heldKey,
				    stripGesture ? 1 : 0);
				if (stripGesture || travel >= VIVO_EDGE_TRAVEL) {
					swipeCount++;
					vivo_home_click();
				} else if (heldKey == VIVO_KEY_HOME) {
					vivo_home_click();   /* a tap */
					IOLog("OP2 VKEY: home tap\n");
				} else if (heldKey != 0) {
					/* menu/back: logged, not delivered */
					IOLog("OP2 VKEY: code=%u tap\n",
					    heldKey);
				}
				stripDown = false;
				stripGesture = false;
				heldKey = 0;
				prev_down = 0;
			} else {
				if (heldKey != 0) {
					IOLog("OP2 VKEY: code=%u up\n",
					    heldKey);
					if (heldKey == VIVO_KEY_HOME) {
						op2_home_button_post(0);
					}
					heldKey = 0;
				}

				if (down != 0) {
					uint32_t xf, yf;

					/*
					 * The strip is never screen area. A
					 * touch that lands in a gap between
					 * keys must not become a phantom tap
					 * at the bottom edge, but it can
					 * still be a pull-up gesture.
					 */
					if (vkeyOn == 0 || Y < vkeyY0) {
						xf = (X << 16) /
						    VIVO_TS_MAX_X;
						yf = (Y << 16) /
						    VIVO_TS_MAX_Y;
						if (xf > 0xFFFFU) {
							xf = 0xFFFFU;
						}
						if (yf > 0xFFFFU) {
							yf = 0xFFFFU;
						}
						if (prev_down == 0 ||
						    xf != last_xf ||
						    yf != last_yf) {
							op2_digitizer_post(1,
							    xf, yf, cur[7]);
							last_xf = xf;
							last_yf = yf;
						}
						touchPosted = true;
					}

					/*
					 * Bottom-edge home swipe: armed by
					 * where the finger lands, judged on
					 * where it is released, so a swipe
					 * that comes back down is not a Home
					 * press.
					 */
					if (!edgeArmed &&
					    Y >= VIVO_EDGE_Y0) {
						edgeArmed = true;
						edgeStart = Y;
						edgeMin = Y;
					}
					if (edgeArmed && Y < edgeMin) {
						edgeMin = Y;
					}
				} else if (prev_down != 0) {
					/*
					 * Did this stroke ever reach SpringBoard?
					 *
					 * If it did, the bottom edge already
					 * belongs to the system -- on this iOS
					 * version a pull up from the bottom edge
					 * is Control Center's gesture -- and
					 * firing a Home click on top of it would
					 * make one stroke act twice. Only a
					 * stroke that was never delivered is
					 * turned into Home here.
					 */
					bool posted = touchPosted;
					if (touchPosted) {
						op2_digitizer_post(0,
						    last_xf, last_yf, 0);
						touchPosted = false;
					}
					/*
					 * Log the travel even when it is short:
					 * "the swipe did nothing" and "the
					 * swipe was not seen" are different
					 * problems, and only this number
					 * separates them.
					 */
					if (edgeArmed) {
						IOLog("OP2 SWIPE: screen release "
						    "Y=%u -> %u travel=%u "
						    "(need %u) posted=%u\n",
						    edgeStart, edgeMin,
						    edgeStart - edgeMin,
						    VIVO_EDGE_TRAVEL,
						    posted ? 1 : 0);
					}
					if (!posted && edgeArmed &&
					    (edgeStart - edgeMin) >=
					    VIVO_EDGE_TRAVEL) {
						swipeCount++;
						vivo_home_click();
					}
					edgeArmed = false;
				}
				prev_down = down;
			}
		}

		if (!have_prev) {
			diff = 1;
		} else {
			for (i = 0; i < 16; i++) {
				if (cur[i] != prev[i]) {
					diff = 1;
				}
			}
		}

		/*
		 * Log while a finger is DOWN even if the bytes happen to be
		 * static, so a hold leaves a trail instead of one line -- this
		 * is what makes corner calibration possible: the operator taps
		 * a known corner and holds briefly, and every sample of that
		 * hold lands in the log.
		 */
		if ((cur[0] & 0x03U) != 0) {
			diff = 1;
		}

		if (diff && (gVivoF11Samples - last_log) >= 2) {
			last_log = gVivoF11Samples;
			gVivoF11Changes++;
			IOLog("VivoTouch: F11 n=%u attn=%u f01=%02x nfing=%u | "
			    "%02x %02x %02x %02x %02x %02x %02x %02x | "
			    "%02x %02x %02x %02x %02x %02x %02x %02x\n",
			    (unsigned)gVivoF11Samples,
			    gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U,
			    f01, (unsigned)(cur[0] & 0x03U),
			    cur[0], cur[1], cur[2], cur[3], cur[4], cur[5],
			    cur[6], cur[7], cur[8], cur[9], cur[10], cur[11],
			    cur[12], cur[13], cur[14], cur[15]);
			for (i = 0; i < 16; i++) {
				prev[i] = cur[i];
			}
			have_prev = true;
		}

		if ((gVivoF11Samples % 60) == 0) {
			/*
			 * Counters as well as the state, because the ring is
			 * circular and keeps only its tail: a press whose
			 * single line scrolled out is still accounted for
			 * here, and "vkey=0" then means the key was never
			 * seen rather than never pressed.
			 */
			IOLog("VivoTouch: F11 alive n=%u changes=%u attn=%u "
			    "f01=%02x nfing=%u vkey=%u swipe=%u\n",
			    (unsigned)gVivoF11Samples,
			    (unsigned)gVivoF11Changes,
			    gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U,
			    f01, (unsigned)(cur[0] & 0x03U),
			    (unsigned)vkeyPresses, (unsigned)swipeCount);
		}

		/*
		 * Queue-consumption probe, every ~5 s.
		 *
		 * Everything up to here proves only that we *enqueue*: the sampler
		 * decodes fingers and postDigitizerEvent returns success. B247
		 * showed backboardd never asks for elements (14/15) or a queue,
		 * which leaves open the possibility that nobody drains the shared
		 * queue at all. Its head offset lives in the same pages we write,
		 * so it is readable from here.
		 */
		if ((gVivoF11Samples % 40) == 0) {
			op2_digitizer_queue_probe();
		}

		/*
		 * Synthetic centre tap every ~19 s while no finger is down.
		 *
		 * Without it a run with nobody touching the panel produces zero
		 * queue traffic, and the probe above cannot distinguish "consumer
		 * absent" from "nothing to consume". A real finger still wins:
		 * this only fires when the panel reports no contact, and it is
		 * logged so it can never be mistaken for operator input.
		 *
		 * Only in mode 5 (the read-only probe). The sampler now starts in
		 * every mode, and in mode 4 the unlock hunter is already posting
		 * its own Home pulses and swipes -- a second, uncoordinated source
		 * of taps would corrupt exactly the test it is there to support.
		 */
		if ((gVivoF11Samples % 160) == 0 && (cur[0] & 0x03U) == 0 &&
		    op2_digitizer_autoinput_mode() == 5) {
			IOLog("VivoTouch: SYNTHETIC centre tap (n=%u)\n",
			    (unsigned)gVivoF11Samples);
			op2_digitizer_post(1, 0x8000, 0x8000, 40);
			op2_digitizer_post(0, 0x8000, 0x8000, 0);
		}

		/*
		 * 120 ms is fine for a held finger and hopeless for a tap:
		 * a key press lasts ~100 ms, so at this rate the state byte
		 * can go 0 -> 1 -> 0 between two samples and the press is
		 * lost. While the panel reports contact, poll fast enough to
		 * see the release; the cost is one extra I2C burst and only
		 * while somebody is touching the screen.
		 */
		IOSleep((cur[0] & 0x03U) ? 20 : 120);
	}
}

/*
 * Full power-on sequence with reset and ATTN held at chosen levels.
 *
 * The canonical Synaptics sequence asserts reset WHILE the rails come up and
 * releases it afterwards. Nothing in this port has ever done that: the init
 * pulses reset after the rails are already stable, which is a different
 * thing, and a part can latch into a state from either. Sweep all four
 * combinations and read the PDT after each -- if any one of them yields a
 * register map, the sequence was the whole problem.
 */
static void
vivo_bb_power_seq(const char *tag, uint32_t rst, uint32_t attn)
{
	uint8_t b[6] = { 0, 0, 0, 0, 0, 0 };
	uint32_t attn_off, attn_on;

	/*
	 * Only LDO16 goes down here. LDO6 is the DSI I/O rail (see the long
	 * note in vivo_bb_bringup): dropping it four times per boot is what
	 * blacks the panel out. The chip still loses vdd_ana, so the
	 * ATTN-with-the-rail-down test below stays valid.
	 */
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 16, false);
	IOSleep(150);
	/*
	 * Read ATTN with the rail DOWN. This is the test that says whether
	 * ATTN is a witness at all: an unpowered chip cannot drive its pads,
	 * so a connected ATTN must read 1 through the pull-up. If it reads 0
	 * even here, pin 13 is tied low on the board or wired to something
	 * else, and every "attn=0 therefore the chip is asserting" reading
	 * this port has taken is worthless.
	 */
	vivo_bb_input(VIVO_TS_ATTN_PIN);
	IOSleep(3);
	attn_off = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
	vivo_bb_output(VIVO_TS_ATTN_PIN, attn);
	vivo_bb_output(VIVO_TS_RESET_PIN, rst);
	IOSleep(10);
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 16, true);
	op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 16, 1800000);
	IOSleep(5);
	op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 6, true);
	op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 6, 1800000);
	IOSleep(250);
	vivo_bb_input(VIVO_TS_RESET_PIN);
	vivo_bb_input(VIVO_TS_ATTN_PIN);
	IOSleep(120);
	attn_on = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
	for (uint32_t k = 0; k < 6; k++) {
		vivo_bb_rd((uint8_t)k, &b[k], 1);
	}
	IOLog("VivoTouch: SEQ %s (rst=%u attn=%u at power-up) -> %02x %02x "
	    "%02x %02x %02x %02x | attn_off=%u attn_on=%u (off=1,on=0 => the "
	    "chip really drives ATTN)\n",
	    tag, rst, attn, b[0], b[1], b[2], b[3], b[4], b[5], attn_off,
	    attn_on);
}

/*
 * Send a byte and count how many of our '1' bits failed to read back high.
 *
 * This tests the one assumption everything else rests on: that a released
 * SDA actually rises while we clock. If something clamps the line during a
 * transfer, every '1' we send is seen by the slave as '0', so the device is
 * answering an address we never intended -- and an ACK at 0x20 would mean
 * nothing. `bad == 0` makes the ACK genuine; `bad == 8` invalidates every
 * read the driver has taken.
 */
static uint32_t
vivo_bb_wbyte_check(uint8_t b, uint32_t *bad)
{
	uint32_t nbad = 0;

	for (int i = 7; i >= 0; i--) {
		uint32_t bit = (b >> i) & 1U;

		if (bit) {
			vivo_bb_input(VIVO_I2C_SDA_PIN);
		} else {
			vivo_bb_output(VIVO_I2C_SDA_PIN, 0);
		}
		vivo_bb_delay();
		vivo_bb_scl_release();
		vivo_bb_delay();
		if (bit && (gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U)
		    == 0) {
			nbad++;
		}
		vivo_bb_scl_low();
		vivo_bb_delay();
	}
	*bad = nbad;
	return vivo_bb_rbit();
}

/*
 * Single-register read on RMI4 page 0.
 */
static int
vivo_bb_rd(uint8_t reg, uint8_t *out, uint32_t n)
{
	uint8_t w[2];

	w[0] = 0x00;                            /* page 0 */
	w[1] = reg;
	return vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w, 2, out, n, true);
}

/*
 * Address-only probe: START, address byte, sample ACK, STOP.
 *
 * This is the test that separates "a device answered" from "SDA is stuck
 * low". A clamped line reads 0 for the ACK bit, so every address appears to
 * ACK; a working bus ACKs only the address that is really populated. Two
 * absent addresses make the answer unambiguous.
 */
static int
vivo_bb_ping(uint8_t addr)
{
	uint8_t dummy = 0;

	return vivo_bb_xfer(addr, &dummy, 0, NULL, 0);
}

/*
 * RMI4 PDT walk (page 0, 6-byte descriptors from 0x00).
 *
 *   [0] query base  [1] command base  [2] control base
 *   [3] data base   [4] function number  [5] interrupt source count
 *
 * The walk stops at the first entry whose function number is 0x00. Reading
 * the whole table in one transfer costs about a second at this bit rate and
 * tells us F01 (device control) and F11 (2D touch) bases in a single boot,
 * which is everything the driver needs next.
 */
static void
vivo_bb_pdt_scan(void)
{
	uint8_t w[2] = { 0x00, 0x00 };
	uint8_t pdt[48];
	uint32_t e;

	if (vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w, 2, pdt, sizeof(pdt), true) != 0) {
		IOLog("VivoTouch: BITBANG pdt scan failed (NACK)\n");
		return;
	}
	for (e = 0; e < sizeof(pdt) / 6; e++) {
		const uint8_t *p = &pdt[e * 6];

		if (p[4] == 0x00) {
			IOLog("VivoTouch: BITBANG pdt end at entry %u\n", e);
			break;
		}
		IOLog("VivoTouch: BITBANG pdt[%u] fn=0x%02x q=0x%02x cmd=0x%02x "
		    "ctl=0x%02x data=0x%02x ints=%u\n",
		    e, p[4], p[0], p[1], p[2], p[3], p[5]);
	}
}

/*
 * Bus forensics.
 *
 * B205 cleared the bus six times and SDA never came up (sda 0->0, 6/6), so
 * the "slave parked mid-byte" theory is dead. Something is holding SDA down
 * harder than the SoC's internal pull-up, and clocking cannot fix that.
 *
 * Three measurements separate the remaining candidates, and they are cheap
 * because they only touch pads we already own:
 *
 *   A  pull-up ON,  reset released   -- the normal state (we know: 0,1)
 *   B  pull-up OFF, reset released   -- whatever remains is EXTERNAL. If SCL
 *                                       still reads 1, the board's pull-up
 *                                       rail (8916_l6, 1.8 V) is live, which
 *                                       also proves the RPM keeps that rail
 *                                       up. If SCL falls to 0, 8916_l6 is off
 *                                       and the RPM work is required.
 *   C  pull-up ON,  IC held in reset -- a reset Synaptics releases its pads.
 *                                       If SDA rises here, the IC itself was
 *                                       clamping the line; if it stays low,
 *                                       the clamp is external to the IC (a
 *                                       short, or the wrong pad).
 *
 * Those three outcomes have completely different fixes, which is why it is
 * worth one boot to tell them apart instead of writing an RPM client blind.
 */
/*
 * Read SDA as a plain GPIO input, with the given bias.
 *
 * This exists because every earlier "SDA is held low" reading was taken with
 * the pin still muxed to BLSP5 (func 2), i.e. THROUGH the QUP. A QUP that
 * believes a transfer is in progress drives the data line itself, so those
 * readings could not distinguish "the board pulls SDA down" from "the QUP
 * pulls SDA down" -- and BUS_ACTIVE has been stuck set in I2C_STATUS since
 * B190, which is exactly what a QUP mid-transaction looks like.
 *
 * With func 0 and OE clear the pad is a pure input: whatever is left driving
 * the net is the only thing that can hold it.
 */
static uint32_t
vivo_sda_gpio_read(uint32_t bias)
{
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | bias;
	IOSleep(2);
	return gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
}

static void
vivo_bus_forensics(void)
{
	const uint32_t drv = 2U << VIVO_TLMM_DRV_SHFT;
	const uint32_t oe  = 1U << VIVO_TLMM_OE_BIT;
	uint32_t base_sda, base_scl, sda, scl;

	base_sda = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | (2U << VIVO_TLMM_FUNC_SHFT) | drv;
	base_scl = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | (2U << VIVO_TLMM_FUNC_SHFT) | drv;

	/* A: normal operating state. */
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = base_sda | VIVO_TLMM_PULL_UP;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = base_scl | VIVO_TLMM_PULL_UP;
	IOSleep(2);
	sda = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
	scl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
	IOLog("VivoTouch: FX-A pullup_on  rst_hi sda=%u scl=%u\n", sda, scl);

	/* B: no bias at all -- only the board's external pull-ups can pull up. */
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = base_sda;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = base_scl;
	IOSleep(2);
	sda = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
	scl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
	IOLog("VivoTouch: FX-B pullup_off rst_hi sda=%u scl=%u "
	    "(scl=1 => external 8916_l6 pull-up is LIVE)\n", sda, scl);

	/* C: pull-ups back on, touch IC held in reset. */
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = base_sda | VIVO_TLMM_PULL_UP;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = base_scl | VIVO_TLMM_PULL_UP;
	gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] =
	    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] &
	    ~VIVO_TLMM_FIELD_MASK) | drv | oe;
	gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = 0;   /* assert reset */
	IOSleep(20);
	sda = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
	scl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
	IOLog("VivoTouch: FX-C pullup_on  rst_lo sda=%u scl=%u "
	    "(sda=1 => the IC was clamping the line)\n", sda, scl);

	/* Release reset and let the part come up. */
	gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = (1U << 1);
	IOSleep(60);

	/*
	 * B206 result: A=0/1, B(pull-up off)=0/1, C(IC in reset)=0/1.
	 * SCL stays high with no bias, so the board's external pull-up rail
	 * (8916_l6) is live and pull-ups are not the fault. SDA stays low
	 * even with the touch IC held in reset, so the IC is not the thing
	 * clamping it either. What is left is the SDA net itself, and the
	 * pad test below separates the three remaining cases:
	 *
	 *   D  drive SDA high as a GPIO output and read the pad back.
	 *      1 => the pad and net can reach VDD; the sink is resistive
	 *           (weaker than a 2 mA driver) rather than a short.
	 *      0 => the driver loses, i.e. a hard short to ground, or the
	 *           pad is not connected to the net we think it is.
	 *   F  SDA as a pure input with no bias -- is anything left pulling?
	 *   G/H same two checks on SCL as a control, because SCL is known good.
	 */
	{
		uint32_t lvl;

		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
		    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) | drv | oe;
		gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = (1U << 1);
		IOSleep(2);
		lvl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-D sda_drive_hi reads=%u "
		    "(1 => resistive sink, 0 => hard short or wrong pad)\n", lvl);

		gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = 0;
		IOSleep(2);
		lvl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-E sda_drive_lo reads=%u (expect 0)\n", lvl);

		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = base_sda;
		IOSleep(2);
		lvl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-F sda_in_nopull reads=%u "
		    "(0 with no bias => something still pulls it down)\n", lvl);

		/* SCL control pair: known-good line. */
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] =
		    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) | drv | oe;
		gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] = (1U << 1);
		IOSleep(2);
		lvl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-G scl_drive_hi reads=%u (control)\n", lvl);

		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = base_scl;
		IOSleep(2);
		lvl = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-H scl_in_nopull reads=%u (control, expect 1)\n", lvl);

		/* Back to BLSP5 with pull-ups for the real transfer. */
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] = base_sda | VIVO_TLMM_PULL_UP;
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] = base_scl | VIVO_TLMM_PULL_UP;
		IOSleep(2);
	}

	/*
	 * Who owns SDA -- the board, or BLSP5?
	 *
	 * B208 killed the reset-polarity theory: FX-I (reset LOW) and FX-J
	 * (reset HIGH) were byte-identical, sda=0 scl=1 attn=0 in both, so
	 * driving the reset pin has no observable effect on the bus at all.
	 * That left two candidates, and the earlier probes could not tell
	 * them apart because FX-A/B/C/F all kept the pin muxed to func 2:
	 *
	 *   board  the SDA net has a ~1-2 k pull-down on it
	 *   QUP    BLSP5 is driving the data line, stuck mid-transaction
	 *
	 * B209 answered it: FX-K (true GPIO input, no bias) = 0, FX-L (true
	 * GPIO input, internal pull-up) = 0, and FX-M (BLSP5 held in reset
	 * via BCR, clock gated) = 0. The QUP is innocent -- the sink is on
	 * the board.
	 *
	 * What is left is that SDA and ATTN are the only two lines held low
	 * while SCL, on the same pad type and the same flex, is fine. Test
	 * whether they are actually one net.
	 */
	{
		uint32_t k, l, m, p;

		k = vivo_sda_gpio_read(0);                  /* no bias  */
		l = vivo_sda_gpio_read(VIVO_TLMM_PULL_UP);  /* pull-up  */
		IOLog("VivoTouch: FX-K sda_gpio_nopull=%u FX-L sda_gpio_pullup=%u "
		    "(1 here = the QUP, not the board, holds SDA low)\n", k, l);

		/*
		 * Hold QUP5 in reset. Do NOT touch QUP registers while BCR is
		 * asserted: the branch clock is gated and a read stalls the
		 * interconnect rather than returning.
		 */
		gVivoGcc[VIVO_GCC_QUP5_BCR / 4] =
		    gVivoGcc[VIVO_GCC_QUP5_BCR / 4] | 1U;
		IOSleep(10);
		m = vivo_sda_gpio_read(VIVO_TLMM_PULL_UP);
		IOLog("VivoTouch: FX-M qup_in_reset sda=%u "
		    "(1 => BLSP5 was driving the line)\n", m);

		gVivoGcc[VIVO_GCC_QUP5_BCR / 4] =
		    gVivoGcc[VIVO_GCC_QUP5_BCR / 4] & ~1U;
		IOSleep(10);

		/*
		 * SDA and ATTN are the only two lines held low, and SCL -- same
		 * pad type, same pull-up, same flex -- is fine. If they are
		 * the same net, the controller's open-drain ATTN output holds
		 * SDA down permanently. That would explain every observation
		 * at once: nine clocks never free it (the part re-asserts),
		 * holding the part in reset changes nothing (it re-asserts the
		 * moment it is released), and the QUP is innocent.
		 *
		 * Q drives SDA and watches ATTN; R drives ATTN and watches
		 * SDA. Either following the other means one net, not two.
		 */
		{
			uint32_t q_sda, q_attn, r_attn, r_sda;

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | drv | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = (1U << 1);
			IOSleep(2);
			q_sda  = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
			q_attn = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
			IOLog("VivoTouch: FX-Q sda_driven_hi sda=%u attn=%u "
			    "(attn=1 => SDA and ATTN are ONE net)\n",
			    q_sda, q_attn);

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
			    base_sda | VIVO_TLMM_PULL_UP;
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | drv | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] = (1U << 1);
			IOSleep(2);
			r_attn = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
			r_sda  = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
			IOLog("VivoTouch: FX-R attn_driven_hi attn=%u sda=%u "
			    "(sda=1 => confirmed, one net)\n", r_attn, r_sda);

			/* Restore ATTN to the DTB's input-with-pull-up. */
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | VIVO_TLMM_PULL_UP |
			    (2U << VIVO_TLMM_DRV_SHFT);
		}

		/* Back to the real bus mux and see whether it clamps again. */
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
		    base_sda | VIVO_TLMM_PULL_UP;
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] =
		    base_scl | VIVO_TLMM_PULL_UP;
		IOSleep(2);
		p = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
		IOLog("VivoTouch: FX-P bus_remuxed sda=%u (0 = clamped again)\n", p);

		/*
		 * B210: SDA and ATTN are NOT one net (FX-Q attn=0), but they
		 * are sunk very differently -- FX-D drives SDA to 1 at drv=2,
		 * while FX-R cannot drive ATTN to 1 with the same settings. So
		 * ATTN is held by something under ~300 ohm and SDA by a
		 * resistor. Two faults, not one.
		 *
		 * T: is the reset pin even connected? An unconnected pad
		 *    follows whatever bias we apply; a connected one is held by
		 *    the far side. This explains why 25 ms holds in both
		 *    polarities changed nothing.
		 * U/V: drive both lines at MAXIMUM strength. A pad that still
		 *    loses at drv=7 is looking at under ~100 ohm -- an active
		 *    driver or a short, not a pull-down.
		 */
		{
			const uint32_t drv_max = 7U << VIVO_TLMM_DRV_SHFT;
			uint32_t rcfg = gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK;
			uint32_t t0, t1, t2, u, v, w0, w1, w2, w3;

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] = rcfg;
			IOSleep(2);
			t0 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] & 1U;
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] =
			    rcfg | VIVO_TLMM_PULL_UP;
			IOSleep(2);
			t1 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] & 1U;
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] = rcfg | 1U;
			IOSleep(2);
			t2 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] & 1U;
			IOLog("VivoTouch: FX-T rst_pin nopull=%u pullup=%u pulldn=%u "
			    "(follows bias => reset pin is NOT connected)\n",
			    t0, t1, t2);

			/* Leave reset released, as the rest of the driver expects. */
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] =
			    rcfg | drv | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = (1U << 1);

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | drv_max | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] = (1U << 1);
			IOSleep(2);
			u = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | drv_max | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] = (1U << 1);
			IOSleep(2);
			v = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
			IOLog("VivoTouch: FX-U sda_maxdrive=%u FX-V attn_maxdrive=%u "
			    "(0 at max drive => sink under ~100 ohm)\n", u, v);

			gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
			    base_sda | VIVO_TLMM_PULL_UP;
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] =
			    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] &
			    ~VIVO_TLMM_FIELD_MASK) | VIVO_TLMM_PULL_UP |
			    (2U << VIVO_TLMM_DRV_SHFT);
			IOSleep(2);

			/*
			 * W: every reset we have tried so far was 12-25 ms. A
			 * Synaptics part wants the line held far longer than
			 * that before it re-enters application mode, so a short
			 * pulse that "does nothing" proves nothing. Hold it for
			 * 200 ms in each direction and watch both lines.
			 */
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] =
			    rcfg | drv | oe;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = 0;
			IOSleep(200);
			w0 = vivo_sda_gpio_read(VIVO_TLMM_PULL_UP);
			w1 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
			gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = (1U << 1);
			IOSleep(200);
			w2 = vivo_sda_gpio_read(VIVO_TLMM_PULL_UP);
			w3 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;
			IOLog("VivoTouch: FX-W long_reset lo: sda=%u attn=%u | "
			    "hi: sda=%u attn=%u\n", w0, w1, w2, w3);

			/* Leave SDA muxed to BLSP5 for the real transfer. */
			gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
			    base_sda | VIVO_TLMM_PULL_UP;
			IOSleep(2);
		}
	}

	IOLog("VivoTouch: FX done, reset released\n");
}

extern "C" int op2_touch_probe(void);

extern "C" int
op2_touch_probe(void)
{
	/*
	 * Re-probe on every call but map only once. The caller runs this from a
	 * timer, because the ramoops ring keeps only the tail of the boot -- a
	 * single probe at t=40 s is guaranteed to be evicted long before the
	 * log is dumped. Repeated read-only transactions are harmless.
	 *
	 * Step 1 is GCC, and it is not optional. B190 showed both boot images
	 * resetting after 90-165 s with op2_maxboot=700 and leaving no valid
	 * ramoops record -- the signature of a hard SoC reset, not a clean cap.
	 * The only new code in them was this probe, whose first act was a raw
	 * read of QUP_STATE. An unclocked QUP stalls the interconnect, so the
	 * read itself is the hazard; testing the returned value cannot help.
	 * GCC is always-on, so read that first and refuse to map the QUP at all
	 * unless both the BLSP1 AHB and the QUP5 apps branches are enabled.
	 */
	if (!gVivoGccMapped) {
		gVivoGccMapped = true;
		gVivoGcc = (volatile uint32_t *)ml_io_map(VIVO_GCC_PHYS, VIVO_GCC_SIZE);
		if (gVivoGcc == NULL) {
			IOLog("VivoTouch: ml_io_map(GCC) failed\n");
			return -1;
		}
	}

	/*
	 * Power the touch rails, once per boot, before measuring anything.
	 *
	 * WHICH rails, resolved from the device tree -- and the DT has two
	 * nodes claiming this address, so getting this right depends on
	 * reading the right one:
	 *
	 *   synaptics@20 {                      // status = "disabled"
	 *       vdd-supply      = <&l17>;       // 2.85 V
	 *       vcc_i2c-supply  = <&l6>;
	 *   };
	 *
	 *   rmi_i2c@20 {                        // ACTIVE: no status prop
	 *       compatible      = "synaptics_3202";
	 *       vdd_ana-supply  = <&l16>;       // init-voltage 1.8 V
	 *       vcc_i2c-supply  = <&l6>;        // 1.8 V
	 *   };
	 *
	 * The live part is rmi_i2c@20/synaptics_3202, so the rails are
	 * l16 (VDD_ANA) and l6 (VIO). l17 belongs to the disabled rmi4
	 * node and is a decoy -- it feeds the DSI panel, not this chip.
	 *
	 * l16 has no other consumer at all, so if the RPM's default state
	 * is off then the controller has been unpowered on every boot since
	 * B190. That matches the measurements: SDA, reset and ATTN all sit
	 * behind passive clamps a strong pad overcomes, SCL is the only line
	 * with a healthy external pull-up, and no reset of any length or
	 * polarity changes anything.
	 *
	 * Both rails need a voltage vote, not just an enable. `qcom,init-
	 * voltage` (0x1b7740 = 1.8 V for both) is applied by the *AP-side*
	 * driver at probe, which this port does not have, so a bare swen
	 * vote switches a rail on at an undefined voltage -- exactly "I2C
	 * slave ACKs, register file reads all zeros". l6's voltage was
	 * never voted on any previous boot; only l16's was.
	 *
	 * 1.8 V is the DT's own init voltage for both, and l6's min == max,
	 * so this cannot put either rail outside its specification.
	 */
	static bool vivo_rails_voted;
	if (!vivo_rails_voted) {
		vivo_rails_voted = true;
		bool ok16 = op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 16, true);
		bool ok6  = op2_rpm_set_enable(OP2_RPM_RSC_LDOA, 6, true);
		bool uv16 = op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 16, 1800000);
		bool uv6  = op2_rpm_set_voltage(OP2_RPM_RSC_LDOA, 6, 1800000);
		IOLog("VivoTouch: RPM touch rails l16=%d/%d(1.8V VDD_ANA) "
		    "l6=%d/%d(1.8V VIO) (enable/voltage, 1 = ACK)\n",
		    (int)ok16, (int)uv16, (int)ok6, (int)uv6);
		IOSleep(60);
	}

	uint32_t ahb_vote = gVivoGcc[VIVO_GCC_BLSP1_AHB_VOTE / 4];
	uint32_t ahb_halt = gVivoGcc[VIVO_GCC_BLSP1_AHB_HALT / 4];
	uint32_t q5_cbcr  = gVivoGcc[VIVO_GCC_QUP5_APPS_CBCR / 4];
	uint32_t q5_rcgr  = gVivoGcc[VIVO_GCC_QUP5_APPS_RCGR / 4];

	bool ahb_on = (ahb_vote & (1U << 10)) != 0;
	bool q5_on  = (q5_cbcr & VIVO_GCC_CBCR_CLK_OFF) == 0;

	IOLog("VivoTouch: GCC ahb_vote=0x%08x ahb_halt=0x%08x qup5_cbcr=0x%08x "
	    "qup5_rcgr=0x%08x -> ahb=%d apps=%d\n",
	    ahb_vote, ahb_halt, q5_cbcr, q5_rcgr, (int)ahb_on, (int)q5_on);

	if (!ahb_on || !q5_on) {
		/*
		 * "On" is bit 31 clear, not bit 0 set: the 8994 driver in this
		 * same file defines CBCR bit 31 as CLK_OFF, and that is the
		 * bit its gccBranchOn() waits on. Use the same test here or
		 * the two boards would disagree about what "running" means.
		 */
		if (ahb_on && !q5_on) {
			gVivoGcc[VIVO_GCC_QUP5_APPS_CBCR / 4] =
			    q5_cbcr | VIVO_GCC_CBCR_ENABLE;
			for (int i = 0; i < 2000; i++) {
				q5_cbcr = gVivoGcc[VIVO_GCC_QUP5_APPS_CBCR / 4];
				if ((q5_cbcr & VIVO_GCC_CBCR_CLK_OFF) == 0) {
					break;
				}
				if ((i & 0x3F) == 0x3F) {
					IOSleep(1);
				}
			}
			q5_on = (q5_cbcr & VIVO_GCC_CBCR_CLK_OFF) == 0;
			IOLog("VivoTouch: enabled QUP5 branch -> cbcr=0x%08x apps=%d\n",
			    q5_cbcr, (int)q5_on);
		}
		if (!q5_on) {
			IOLog("VivoTouch: QUP5 STILL GATED -- not touching it "
			    "(would reset the SoC)\n");
			return -2;
		}
	}

	/*
	 * Root cause of the B190/B191 hangs, and the reason this file says
	 * QUP5 everywhere now: 0x78b9000 is BLSP1 QUP5 (I2C-5), not QUP3.
	 * On MSM8916 the BLSP1 QUP bases run i2c1=0x78b5000 .. i2c5=0x78b9000
	 * .. i2c6=0x78ba000, and upstream msm8916.dtsi binds i2c@78b9000 to
	 * GCC_BLSP1_QUP5_I2C_APPS_CLK. B190 and B191 were therefore enabling
	 * QUP3's clock (0x04020) and then reading QUP5's registers -- a block
	 * that had no clock at all. That is what stalled the bus, and it is
	 * why the branch "enabled" cleanly yet the very next access hung.
	 *
	 * Reset is still worth checking: nothing in this port has ever taken
	 * this QUP out of reset, and a block held in reset does not answer
	 * its register file.
	 */
	{
		uint32_t blsp_bcr = gVivoGcc[VIVO_GCC_BLSP1_BCR / 4];
		uint32_t q5_bcr   = gVivoGcc[VIVO_GCC_QUP5_BCR / 4];

		IOLog("VivoTouch: BCR blsp1=0x%08x qup5=0x%08x\n",
		    blsp_bcr, q5_bcr);

		if (q5_bcr & 1U) {
			gVivoGcc[VIVO_GCC_QUP5_BCR / 4] = q5_bcr & ~1U;
			IOSleep(2);
			q5_bcr = gVivoGcc[VIVO_GCC_QUP5_BCR / 4];
			IOLog("VivoTouch: deasserted QUP5 reset -> bcr=0x%08x\n",
			    q5_bcr);
			if (q5_bcr & 1U) {
				IOLog("VivoTouch: reset will not clear -- "
				    "not touching QUP5\n");
				return -3;
			}
		}
	}

	if (!gVivoTlmmMapped) {
		gVivoTlmmMapped = true;
		gVivoTlmm = (volatile uint32_t *)ml_io_map(VIVO_TLMM_PHYS,
		    VIVO_TLMM_SIZE);
		if (gVivoTlmm == NULL) {
			IOLog("VivoTouch: ml_io_map(TLMM) failed\n");
			return -1;
		}
		IOLog("VivoTouch: TLMM cfg sda(18)=0x%08x scl(19)=0x%08x "
		    "rst(12)=0x%08x attn(13)=0x%08x\n",
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4]);

		/*
		 * Mux the bus pins to BLSP5 (func 2, drv 2) as the DTB's
		 * pmx_i2c_5 group specifies -- but enable the SoC's INTERNAL
		 * pull-up, which the DTB does not (it sets bias-disable
		 * because the board's external pull-ups sit on 8916_l6).
		 *
		 * We cannot read 8916_l6: it is a qcom,rpm-smd-regulator and
		 * there is no RPM client on this port. If that rail is down
		 * the bus has no pull-ups at all and every transfer fails as a
		 * bus error with NACK=0 -- indistinguishable, from the QUP's
		 * side, from a wiring fault. The internal pull-up is ~10-50 k,
		 * which is fine at 100 kHz and harmless when the external ones
		 * are also present (they just parallel up).
		 */
		uint32_t bus = (2U << VIVO_TLMM_FUNC_SHFT) |
		    (VIVO_TLMM_PULL_UP << 0) |
		    (2U << VIVO_TLMM_DRV_SHFT);
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] =
		    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) | bus;
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] =
		    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) | bus;
		IOSleep(2);

		/*
		 * Bus health, measured rather than assumed. With a pull-up on
		 * each line both must read 1 when the bus is idle. A 0 means
		 * something is holding the line down -- a dead short, an
		 * unpowered device clamping through its ESD diodes, or a
		 * pull-up that is weaker than the leakage. This one line
		 * separates "no pull-ups" from "device not answering", which
		 * the QUP status register alone cannot.
		 */
		IOLog("VivoTouch: bus idle sda=%u scl=%u (1,1 = healthy; "
		    "0,x = line held low)\n",
		    gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U,
		    gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U);

		/*
		 * ATTN as an input WITH a pull-up.
		 *
		 * The DTB's pmx_ts_int_active sets bias-pull-up on this pin
		 * (drive-strength 0x10, pin-func 0), and that matters: ATTN is
		 * an open-drain output from the touch IC, so with no bias the
		 * pad reads 0 whether the part is idle, asserting, or dead.
		 * Every "attn=0 therefore the part is unpowered" reading taken
		 * before this change was worthless.
		 */
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] =
		    (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) |
		    VIVO_TLMM_PULL_UP |
		    (2U << VIVO_TLMM_DRV_SHFT);

		/*
		 * Reset pulse on GPIO 12. Synaptics wants the line held low
		 * and then released; without this the part stays parked in
		 * reset and never ACKs, which looks identical to a dead bus.
		 */
		uint32_t rst = (gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] &
		    ~VIVO_TLMM_FIELD_MASK) | (2U << VIVO_TLMM_DRV_SHFT) |
		    (1U << VIVO_TLMM_OE_BIT);
		gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4] = rst;
		gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = 0;
		IOSleep(12);
		gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4] = (1U << 1);
		IOSleep(150);

		IOLog("VivoTouch: after mux sda=0x%08x scl=0x%08x rst=0x%08x "
		    "attn_cfg=0x%08x attn_level=%u\n",
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4],
		    gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U);

		/*
		 * Once per boot: work out WHY SDA is low. See the block comment
		 * on vivo_bus_forensics(); the three outcomes need three
		 * different fixes, so measure instead of guessing at the RPM.
		 */
		vivo_bus_forensics();
	}

	/*
	 * Log the pin state on EVERY call, not just the first. The muxing is a
	 * one-shot, but the ramoops ring keeps only the tail of the boot, so a
	 * line written once at the first probe is gone by the time the ring is
	 * dumped -- which is exactly how B194 came back with no TLMM evidence
	 * at all despite the mux having run.
	 */
	IOLog("VivoTouch: pins sda=0x%08x scl=0x%08x lvl_sda=%u lvl_scl=%u "
	    "rst_cfg=0x%08x rst_io=0x%08x attn_cfg=0x%08x attn=%u\n",
	    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SDA_PIN) / 4],
	    gVivoTlmm[VIVO_TLMM_CFG(VIVO_I2C_SCL_PIN) / 4],
	    gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U,
	    gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SCL_PIN) / 4] & 1U,
	    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_RESET_PIN) / 4],
	    gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_RESET_PIN) / 4],
	    gVivoTlmm[VIVO_TLMM_CFG(VIVO_TS_ATTN_PIN) / 4],
	    gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U);

	if (!gVivoMapped) {
		gVivoMapped = true;
		gVivoQup = (volatile uint32_t *)ml_io_map(VIVO_QUP5_PHYS, VIVO_QUP_SIZE);
		if (gVivoQup == NULL) {
			IOLog("VivoTouch: ml_io_map failed\n");
			return -1;
		}
		IOLog("VivoTouch: mapped QUP5 @ 0x%llx addr 0x%x (GCC says clocked)\n",
		    VIVO_QUP5_PHYS, VIVO_TOUCH_ADDR);
	}

	uint32_t st = vivo_rd(vQupState);
	if (st == 0xFFFFFFFF || st == 0) {
		IOLog("VivoTouch: QUP_STATE unusable (0x%08x) despite GCC enable\n",
		    st);
		return -1;
	}

	uint8_t cmd[2] = { 0x00, 0x00 };   /* RMI4 addr 0x0000 (device status) */
	uint8_t val = 0;

	/*
	 * Free A/B, because this function is called six times per boot.
	 *
	 * Probe #0 measures the bus exactly as LK left it. Before probe #1 we
	 * hard-reset BLSP5 (BCR asserted, then released) and leave everything
	 * else identical. If the QUP is the thing holding SDA low, probe #1 is
	 * the one that ACKs -- and then the reset belongs in init, not here.
	 * If both fail identically, the QUP is exonerated and the sink is on
	 * the board.
	 */
	static int vivo_probe_calls;
	if (vivo_probe_calls++ == 1) {
		gVivoGcc[VIVO_GCC_QUP5_BCR / 4] =
		    gVivoGcc[VIVO_GCC_QUP5_BCR / 4] | 1U;
		IOSleep(10);
		gVivoGcc[VIVO_GCC_QUP5_BCR / 4] =
		    gVivoGcc[VIVO_GCC_QUP5_BCR / 4] & ~1U;
		IOSleep(10);
		IOLog("VivoTouch: hard-reset QUP5 before probe #%d "
		    "(bcr=0x%08x state=0x%08x)\n", vivo_probe_calls,
		    gVivoGcc[VIVO_GCC_QUP5_BCR / 4], vivo_rd(vQupState));
	}

	/*
	 * Clear the bus first, every time. A failed transfer can leave the
	 * slave mid-byte, so recovering only once at boot would let the first
	 * failure wedge every later probe.
	 */
	{
		uint32_t r_sda = 0, r_scl = 0;
		uint32_t pre_sda = gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U;
		vivo_bus_clear(&r_sda, &r_scl);
		IOLog("VivoTouch: bus clear: sda %u->%u scl %u (1,1 = recovered)\n",
		    pre_sda, r_sda, r_scl);
	}

	/*
	 * Bit-bang FIRST, before the QUP ever touches the bus.
	 *
	 * B220 ran this after a failed QUP transfer and got rc=0 with six
	 * zero bytes -- the signature of SDA being held low: a clamped line
	 * reads 0 for every data bit and 0 for every ACK, so the transfer
	 * "succeeds" and returns zeros. The bus is verified 1/1 immediately
	 * before this point (bus clear above), so measuring here is the only
	 * way to get an honest answer about the device.
	 *
	 * RMI4 read protocol: write {page, register}, repeated START, read.
	 */
	int bbrc = -9;
	bool bb_ok = false;
	{
		uint8_t bbw[2] = { 0x00, 0x00 };        /* page 0, register 0 */
		uint8_t bbr[6] = { 0, 0, 0, 0, 0, 0 };
		uint8_t sb[6] = { 0, 0, 0, 0, 0, 0 };

		bbrc = vivo_bb_xfer(VIVO_TOUCH_ADDR, bbw, 2, bbr, 6);
		IOLog("VivoTouch: BITBANG rmi4 0x0000 rc=%d pdt=%02x %02x %02x "
		    "%02x %02x %02x (rc=0 + fn 0x01 at [4] => F01 answering)\n",
		    bbrc, bbr[0], bbr[1], bbr[2], bbr[3], bbr[4], bbr[5]);
		/*
		 * Same read, but with a STOP between the address write and
		 * the read -- the form Synaptics' own driver uses. A device
		 * that ACKs the read address and then returns zeros on a
		 * repeated START is the signature of one that only implements
		 * write-then-read.
		 */
		{
			uint8_t one = 0;
			int rcs = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, bbw, 2, sb, 6,
			    true);
			int rc1 = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, bbw, 2, &one, 1,
			    true);

			IOLog("VivoTouch: BITBANG stop-between rc=%d pdt=%02x %02x "
			    "%02x %02x %02x %02x | 1byte rc=%d val=%02x\n",
			    rcs, sb[0], sb[1], sb[2], sb[3], sb[4], sb[5],
			    rc1, one);
		}
		/*
		 * Sanity: 0x21 and 0x55 must NACK. If they "ACK" too, the ACK
		 * bit is reading a stuck-low line and the all-zero PDT above
		 * means nothing at all.
		 */
		{
			int p20 = vivo_bb_ping(0x20);
			int p21 = vivo_bb_ping(0x21);
			int p55 = vivo_bb_ping(0x55);

			IOLog("VivoTouch: BITBANG ping 0x20=%d 0x21=%d 0x55=%d "
			    "(0 = ACK; 0/0/0 => SDA stuck low) idle_sda=%u\n",
			    p20, p21, p55,
			    gVivoTlmm[VIVO_TLMM_IO(VIVO_I2C_SDA_PIN) / 4] & 1U);
		}
		/*
		 * Does a released SDA actually rise while we clock? Send
		 * 0xFF to an unused address and count the ones that did not
		 * read back high. bad=0 makes the ACK at 0x20 real; bad=8
		 * means every '1' we have ever sent arrived as a '0'.
		 */
		{
			uint32_t bad = 0;
			uint32_t ack;

			vivo_bb_start();
			ack = vivo_bb_wbyte_check(0xFF, &bad);
			vivo_bb_stop();
			vivo_bb_restore_bus();
			IOLog("VivoTouch: BITBANG ones-readback bad=%u/8 ack=%u "
			    "(bad=0 => our 1s reach the wire; 8 => SDA is "
			    "clamped while clocking)\n", bad, ack);
		}
		/*
		 * Bare read: START + read address, no register write. Some
		 * parts return data from the last pointer, and this removes
		 * the two address-write bytes from the path entirely.
		 */
		{
			uint8_t bare = 0;
			uint8_t nw[1] = { 0x00 };

			int rcb = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, nw, 0, &bare,
			    1, true);
			IOLog("VivoTouch: BITBANG bare-read rc=%d val=%02x\n",
			    rcb, bare);
		}
		/*
		 * Reset pulse with the chip POWERED.
		 *
		 * FX-T ("the pad follows our bias, so reset is not connected")
		 * cannot distinguish an unconnected pin from a connected CMOS
		 * input -- a high-impedance input follows the bias just as
		 * convincingly. And B208's pulse was taken while the chip was
		 * unpowered, so it proved nothing either. Now the rail is up
		 * and we know the bus works, so this is the first honest test
		 * of whether GPIO 12 can reset the controller.
		 */
		{
			static bool rst_done;

			if (!bb_ok && !rst_done) {
				uint8_t q[6] = { 0, 0, 0, 0, 0, 0 };

				rst_done = true;
				vivo_bb_output(VIVO_TS_RESET_PIN, 0);
				IOSleep(100);
				vivo_bb_output(VIVO_TS_RESET_PIN, 1);
				IOSleep(150);
				vivo_bb_input(VIVO_TS_RESET_PIN);
				IOSleep(30);
				for (uint32_t k = 0; k < 6; k++) {
					vivo_bb_rd((uint8_t)k, &q[k], 1);
				}
				IOLog("VivoTouch: BITBANG after powered reset 00..05 = "
				    "%02x %02x %02x %02x %02x %02x (live F01 = 00 00 "
				    "0e 10 01 01)\n",
				    q[0], q[1], q[2], q[3], q[4], q[5]);
			}
		}
		/*
		 * Scan the whole 7-bit address space once. If something other
		 * than 0x20 answers, the DT's address is wrong for this panel
		 * and every read so far has been aimed at the wrong chip.
		 */
		{
			static bool scan_done;

			if (!scan_done) {
				scan_done = true;
				for (uint32_t a = 0x08; a <= 0x77; a++) {
					if (vivo_bb_ping((uint8_t)a) == 0) {
						IOLog("VivoTouch: BITBANG scan ack "
						    "0x%02x\n", a);
					}
				}
				IOLog("VivoTouch: BITBANG scan done\n");
			}
		}
		/*
		 * Addressing variants. RMI4 parts differ in whether the register
		 * address is one byte or two on page 0, and the PDT is not
		 * always at 0x00 -- the reference port's digest records a scan
		 * "from 0xEE downward". Read the same six bytes through each
		 * route; any non-zero byte means we have been addressing the
		 * wrong place rather than talking to a dead register file.
		 */
		{
			uint8_t w1[1] = { 0x00 };
			uint8_t w2[2] = { 0x00, 0xEE };
			uint8_t w3[2] = { 0x01, 0x00 };
			uint8_t d1[6] = { 0, 0, 0, 0, 0, 0 };
			uint8_t d2[6] = { 0, 0, 0, 0, 0, 0 };
			uint8_t d3[6] = { 0, 0, 0, 0, 0, 0 };

			int q1 = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w1, 1, d1, 6, true);
			int q2 = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w2, 2, d2, 6, true);
			int q3 = vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, w3, 2, d3, 6, true);

			IOLog("VivoTouch: BITBANG 1-byte-addr rc=%d = %02x %02x %02x "
			    "%02x %02x %02x | p0@0xEE rc=%d = %02x %02x %02x %02x "
			    "%02x %02x | page1 rc=%d = %02x %02x %02x %02x %02x "
			    "%02x\n",
			    q1, d1[0], d1[1], d1[2], d1[3], d1[4], d1[5],
			    q2, d2[0], d2[1], d2[2], d2[3], d2[4], d2[5],
			    q3, d3[0], d3[1], d3[2], d3[3], d3[4], d3[5]);
		}
		/*
		 * Byte-at-a-time, because the 6-byte block read returning
		 * zeros is ambiguous: pdt[0] (F01 query base) and pdt[1]
		 * (command base) are legitimately 0x00. Reading each register
		 * on its own removes the multi-byte path from the question.
		 * A live F01 gives 00 00 0e 10 01 01.
		 */
		{
			uint8_t b[6] = { 0, 0, 0, 0, 0, 0 };

			for (uint32_t k = 0; k < 6; k++) {
				vivo_bb_rd((uint8_t)k, &b[k], 1);
			}
			IOLog("VivoTouch: BITBANG bytewise 00..05 = %02x %02x %02x "
			    "%02x %02x %02x (live F01 = 00 00 0e 10 01 01) "
			    "stretch=%u\n",
			    b[0], b[1], b[2], b[3], b[4], b[5], gVivoBbStretch);
		}
		/*
		 * Does the register file accept writes at all?
		 *
		 * F01 control is 0x0E (device control: bit7 sleep, bits2-0
		 * mode) and 0x0F (interrupt enable). Write 0x00 to 0x0E to
		 * make sure the part is awake, then read the PDT again -- if
		 * it was asleep, this is what wakes it. Then write 0x03 to
		 * 0x0F and read it back: a register file that answers with
		 * the value we wrote proves reads and writes both work, and
		 * that the zeros above are real device content.
		 */
		{
			uint8_t wake[3] = { 0x00, 0x0E, 0x00 };
			uint8_t ie[3]   = { 0x00, 0x0F, 0x03 };
			uint8_t off[3]  = { 0x00, 0x0F, 0x00 };
			uint8_t after[6] = { 0, 0, 0, 0, 0, 0 };
			uint8_t rb = 0;

			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, wake, 3, NULL, 0, true);
			IOSleep(2);
			for (uint32_t k = 0; k < 6; k++) {
				vivo_bb_rd((uint8_t)k, &after[k], 1);
			}
			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, ie, 3, NULL, 0, true);
			vivo_bb_rd(0x0F, &rb, 1);
			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, off, 3, NULL, 0, true);

			IOLog("VivoTouch: BITBANG after wake 00..05 = %02x %02x "
			    "%02x %02x %02x %02x | write 0x03 to 0x0F reads "
			    "back %02x (03 => register file alive)\n",
			    after[0], after[1], after[2], after[3], after[4],
			    after[5], rb);
		}
		/*
		 * Module identification.
		 *
		 * vivo straps the touch module variant on TLMM 0 and 3 and the
		 * vendor driver distinguishes a strapped pin from a floating
		 * one by applying pull-up and then pull-down: a pin that
		 * follows the bias is not strapped, a pin that holds its level
		 * is. `vivo,use-ic-list = "synaptics_3202"` says which module
		 * the DT expects; if the straps disagree, the fitted panel is
		 * not the part this driver was written for.
		 */
		{
			uint32_t up0, up3, dn0, dn3;

			for (int pass = 0; pass < 2; pass++) {
				uint32_t pull = pass == 0 ? VIVO_TLMM_PULL_UP : 2U;

				gVivoTlmm[VIVO_TLMM_CFG(0) / 4] =
				    (gVivoTlmm[VIVO_TLMM_CFG(0) / 4] &
				    ~VIVO_TLMM_FIELD_MASK) | pull |
				    (2U << VIVO_TLMM_DRV_SHFT);
				gVivoTlmm[VIVO_TLMM_CFG(3) / 4] =
				    (gVivoTlmm[VIVO_TLMM_CFG(3) / 4] &
				    ~VIVO_TLMM_FIELD_MASK) | pull |
				    (2U << VIVO_TLMM_DRV_SHFT);
				IOSleep(3);
				if (pass == 0) {
					up0 = gVivoTlmm[VIVO_TLMM_IO(0) / 4] & 1U;
					up3 = gVivoTlmm[VIVO_TLMM_IO(3) / 4] & 1U;
				} else {
					dn0 = gVivoTlmm[VIVO_TLMM_IO(0) / 4] & 1U;
					dn3 = gVivoTlmm[VIVO_TLMM_IO(3) / 4] & 1U;
				}
			}
			IOLog("VivoTouch: MODULE id1(gp0) pullup=%u pulldn=%u, "
			    "id2(gp3) pullup=%u pulldn=%u (follows bias => not "
			    "strapped)\n", up0, dn0, up3, dn3);
		}
		/*
		 * Does ATTN's level gate the register file?
		 *
		 * The chip is asserting ATTN and returns 0x00 for every read.
		 * If its I2C register window is held shut while an interrupt is
		 * pending, forcing ATTN to each level should change what comes
		 * back. Cheap, and it is the only remaining interaction between
		 * the two pins we control.
		 */
		{
			uint8_t g[6] = { 0, 0, 0, 0, 0, 0 };
			uint8_t h[6] = { 0, 0, 0, 0, 0, 0 };

			vivo_bb_output(VIVO_TS_ATTN_PIN, 1);
			IOSleep(20);
			for (uint32_t k = 0; k < 6; k++) {
				vivo_bb_rd((uint8_t)k, &g[k], 1);
			}
			vivo_bb_output(VIVO_TS_ATTN_PIN, 0);
			IOSleep(20);
			for (uint32_t k = 0; k < 6; k++) {
				vivo_bb_rd((uint8_t)k, &h[k], 1);
			}
			vivo_bb_input(VIVO_TS_ATTN_PIN);
			IOLog("VivoTouch: BITBANG attn-forced-high -> %02x %02x %02x "
			    "%02x %02x %02x | attn-forced-low -> %02x %02x %02x %02x "
			    "%02x %02x\n",
			    g[0], g[1], g[2], g[3], g[4], g[5],
			    h[0], h[1], h[2], h[3], h[4], h[5]);
		}
		/*
		 * Do writes actually reach the chip?
		 *
		 * Readback cannot answer that -- every read returns 0x00, so a
		 * write that worked and one that was ignored look identical.
		 * ATTN can: it is asserted right now, and F01's interrupt-enable
		 * register should gate it. Writing 0x00 there should deassert
		 * ATTN, writing 0xFF should assert it again.
		 *
		 * This is the first test in the whole investigation that can
		 * observe a write at all, so it decides whether the chip is
		 * simply asleep with a gated register file (writes work, reads
		 * are masked until F01 says wake) or genuinely not executing.
		 */
		{
			uint8_t dis[3] = { 0x00, 0x0F, 0x00 };
			uint8_t en[3]  = { 0x00, 0x0F, 0xFF };
			uint8_t slp[3] = { 0x00, 0x0E, 0x00 };
			uint32_t a0, a1, a2, a3;

			vivo_bb_input(VIVO_TS_ATTN_PIN);
			IOSleep(2);
			a0 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;

			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, dis, 3, NULL, 0, true);
			IOSleep(30);
			vivo_bb_input(VIVO_TS_ATTN_PIN);
			IOSleep(2);
			a1 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;

			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, en, 3, NULL, 0, true);
			IOSleep(30);
			vivo_bb_input(VIVO_TS_ATTN_PIN);
			IOSleep(2);
			a2 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;

			vivo_bb_xfer_ex(VIVO_TOUCH_ADDR, slp, 3, NULL, 0, true);
			IOSleep(30);
			vivo_bb_input(VIVO_TS_ATTN_PIN);
			IOSleep(2);
			a3 = gVivoTlmm[VIVO_TLMM_IO(VIVO_TS_ATTN_PIN) / 4] & 1U;

			IOLog("VivoTouch: BITBANG attn now=%u | write 0x00 to 0x0F -> "
			    "%u | write 0xFF -> %u | write 0x00 to 0x0E -> %u "
			    "(any change => writes reach the chip)\n",
			    a0, a1, a2, a3);
		}
		/*
		 * If the register file still answers nothing, give the part a
		 * real power-on reset. The reset GPIO is not connected to the
		 * controller (FX-T: the pad follows our bias, which is what an
		 * unconnected pin does), so the only way to reset this chip is
		 * to drop its analog rail and bring it back.
		 *
		 * Runs once per boot, after the first probe has measured the
		 * steady state.
		 */
		if (!bb_ok) {
			static bool bb_por_done;

			if (!bb_por_done) {
				bb_por_done = true;
				/*
				 * All four combinations of reset and ATTN at
				 * power-up. Runs once per boot, after the
				 * first probe has measured the steady state.
				 */
				vivo_bb_power_seq("A", 0, 1);
				vivo_bb_power_seq("B", 1, 1);
				vivo_bb_power_seq("C", 0, 0);
				vivo_bb_power_seq("D", 1, 0);
				/*
				 * Last, so these lines sit at the tail of the
				 * ring where the dump is guaranteed to keep
				 * them. Every earlier read was taken long
				 * after power-up; this is the only probe that
				 * looks at the first 500 ms.
				 */
				vivo_bb_boot_timeline();
			}
		}
		/*
		 * Start the F11 sampler once per boot, deliberately OUTSIDE the
		 * !bb_ok guard: it is the only probe that can witness a real
		 * finger, and it must run whether or not the one-shot checks
		 * passed. bb_ok is still driven by the stale 2-byte read path,
		 * so relying on it here would mean the sampler never starts.
		 */
		{
			static bool f11_started;

			if (!f11_started) {
				thread_t f11th;

				f11_started = true;
				if (kernel_thread_start(vivo_f11_thread, NULL,
				    &f11th) == KERN_SUCCESS) {
					thread_deallocate(f11th);
					IOLog("VivoTouch: F11 sampler started "
					    "(16 bytes @0x15, 250ms, logs on "
					    "change, heartbeat every 15s)\n");
				} else {
					IOLog("VivoTouch: F11 sampler FAILED to "
					    "start\n");
				}
			}
		}
		if (bbrc == 0) {
			static bool bb_scanned;

			/*
			 * An all-zero PDT is NOT success. Function number 0
			 * is the end-of-table marker, and a live RMI4 part
			 * always has F01 first, so require a real function
			 * number before claiming the device answered.
			 */
			bb_ok = bb_ok || (bbr[4] != 0x00) || (sb[4] != 0x00);
			if (bb_ok && !bb_scanned) {
				bb_scanned = true;
				vivo_bb_pdt_scan();
			}
		}
	}

	int r = vivo_i2c_wrrd(VIVO_TOUCH_ADDR, cmd, 2, &val, 1);

	{
		uint32_t fs_div = ((VIVO_QUP_SRC_HZ / VIVO_QUP_BUS_HZ) / 2) - 3;
		uint32_t clk_ctl = (3U << 8) | (fs_div & 0xFF);
		IOLog("VivoTouch: RMI4 reg 0x0000 -> rc=%d val=0x%02x "
		    "(state 0x%08x hwver=0x%x iomode=0x%x clk_ctl=0x%x @%ukHz)\n",
		    r, val, st, vivo_rd(vQupHwVersion), vivo_rd(vQupIoMode),
		    clk_ctl, VIVO_QUP_BUS_HZ / 1000);
	}
	if (bb_ok && r != 0) {
		r = 0;                          /* bit-bang reached the device */
	}

	if (r == 0) {
		IOLog("VivoTouch: DEVICE PRESENT (bb_ok=%d)\n", (int)bb_ok);
	} else if (r == 1) {
		IOLog("VivoTouch: NACK -- nothing at 0x%x\n", VIVO_TOUCH_ADDR);
	}
	return r;
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
