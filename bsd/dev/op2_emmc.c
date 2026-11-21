/*
 * MSM8994 (OnePlus 2) / MSM8916 (vivo Y21L) Internal eMMC 5.0 / SDHCI
 * Persistent Storage Controller
 * Darwin/XNU Block Device Driver
 *
 * Conditional Read/Write Capability:
 * - Boot argument 'emmcrw=1' or 'rootrw=1' enables write operations.
 * - Defaults to strict read-only safety mode if flags are absent to prevent
 *   accidental partition corruption during early bring-up.
 * - Features hardware CMD12 abort recovery, DAT0 busy line status polling,
 *   and automatic 3x retries on CRC or timeout faults.
 *
 * The controller is never reset, re-clocked from the GCC, or pin-muxed here:
 * the bootloader (LK) has just read boot.img through this exact controller, so
 * it is already powered, clocked and in 8-bit mode at handoff. sdhc_init_card()
 * verifies that by asking for the card state with CMD13 and only falls back to
 * a full init if the card is not in TRAN. Same lesson as the USB PHY -- taking
 * the block over beats rebuilding it.
 */
#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <libkern/libkern.h>

int op2_emmc_rootdev(dev_t *dev);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t ml_get_timebase(void);

#if defined(ARM64_BOARD_CONFIG_MSM8916)
/*
 * vivo Y21L, from vivo.dtb /soc/sdhci@07824000:
 *   reg = <0x7824900 0x11c>, <0x7824000 0x800>   ("hc_mem", "core_mem")
 *   interrupts = <0 123 0>, <0 138 0>            (hc_irq, pwr_irq)
 * SDCC1 is the non-removable eMMC; SDCC2 at 0x7864000 is the SD slot.
 */
#define SDHC_REG_BASE    0x07824900UL
#define SDHC_CORE_BASE   0x07824000UL
#else
#define SDHC_REG_BASE    0xf9824900UL
#define SDHC_CORE_BASE   0xf9824000UL
#endif

/* Core MSM SDCC Registers */
#define CORE_POWER            0x00
#define CORE_SW_RST           (1 << 7)
#define CORE_MCI_VERSION      0x50
#define CORE_HC_MODE          0x78
#define HC_MODE_EN            (1 << 0)
#define FF_CLK_SW_RST_DIS     (1 << 13)
#define CORE_PWRCTL_STATUS    0xDC
#define CORE_PWRCTL_CLEAR     0xE4
#define CORE_PWRCTL_CTL       0xE8
#define CORE_PWRCTL_BUS_ON    (1 << 1)
#define CORE_PWRCTL_BUS_OFF   (1 << 0)
#define CORE_PWRCTL_IO_LOW    (1 << 2)
#define CORE_PWRCTL_IO_HIGH   (1 << 3)
#define CORE_PWRCTL_BUS_SUCCESS (1 << 0)
#define CORE_PWRCTL_IO_SUCCESS  (1 << 2)

#define CORE_DLL_CONFIG       0x100
#define CORE_DLL_PDN          (1 << 29)
#define CORE_DLL_RST          (1 << 30)

#define CORE_VENDOR_SPEC      0x10C
#define CORE_CLK_PWRSAVE      (1 << 1)
#define CORE_HC_MCLK_SEL_DFLT (2 << 8)
#define CORE_HC_MCLK_SEL_MASK (3 << 8)
#define CORE_IO_PAD_PWR_SWITCH_EN (1 << 15)
#define CORE_HC_SELECT_IN_EN  (1 << 18)
#define CORE_HC_SELECT_IN_MASK (7 << 19)

/* Standard SDHCI Registers */
#define SDHCI_BLOCK_SIZE      0x04
#define SDHCI_BLOCK_COUNT     0x06
#define SDHCI_ARGUMENT        0x08
#define SDHCI_TRANSFER_MODE   0x0C
#define SDHCI_COMMAND         0x0E
#define SDHCI_RESPONSE        0x10
#define SDHCI_BUFFER          0x20
#define SDHCI_PRESENT_STATE   0x24
#define SDHCI_HOST_CONTROL    0x28
#define  SDHCI_CTRL_4BITBUS   (1 << 1)
/* Host Control 1 bit 4 is "Extended Data Transfer Width" (SDHCI 3.0
 * 3.2.1). Bit 5 is Card Detect Test Level -- writing that instead clears
 * the 8-bit width LK set up and silently drops the bus to 1-bit, which
 * shows up later as CRC errors on every data transfer, not as a command
 * failure. */
#define  SDHCI_CTRL_8BITBUS   (1 << 4)
#define SDHCI_POWER_CONTROL   0x29
#define SDHCI_CLOCK_CONTROL   0x2C
#define SDHCI_TIMEOUT_CONTROL 0x2E
#define SDHCI_SOFTWARE_RESET  0x2F
#define  SDHCI_RESET_CMD      0x02
#define  SDHCI_RESET_DATA     0x04
#define SDHCI_INT_STATUS      0x30
#define SDHCI_ERROR_STATUS    0x32
#define SDHCI_INT_ENABLE      0x34
#define SDHCI_CAPABILITIES    0x40
#define SDHCI_CAPABILITIES_1  0x44
#define SDHCI_SIGNAL_ENABLE   0x38
#define SDHCI_HOST_CONTROL2   0x3E
#define SDHCI_HOST_VERSION    0xFE

/* Present State bits */
#define SDHCI_CMD_INHIBIT     (1u << 0)
#define SDHCI_DATA_INHIBIT    (1u << 1)
#define SDHCI_BUFFER_WRITE_EN (1u << 10)
#define SDHCI_BUFFER_READ_EN  (1u << 11)
#define SDHCI_DAT0_LEVEL      (1u << 20) /* PRESENT_STATE DAT[0] line level */

/* Transfer Mode bits */
#define SDHCI_TRNS_BLK_CNT_EN (1u << 1)
#define SDHCI_TRNS_READ       (1u << 4)

/* Command flags */
#define SDHCI_CMD_RESP_NONE       0x00
#define SDHCI_CMD_RESP_LONG       0x01
#define SDHCI_CMD_RESP_SHORT      0x02
#define SDHCI_CMD_RESP_SHORT_BUSY 0x03
#define SDHCI_CMD_CRC_CHECK       (1u << 3)
#define SDHCI_CMD_INDEX_CHECK     (1u << 4)
#define SDHCI_CMD_DATA_PRESENT    (1u << 5)

/* Interrupt Status bits */
#define SDHCI_INT_RESPONSE    (1u << 0)
#define SDHCI_INT_DATA_END    (1u << 1)
#define SDHCI_INT_SPACE_AVAIL (1u << 4)
#define SDHCI_INT_DATA_AVAIL  (1u << 5)
#define SDHCI_INT_ERROR       (1u << 15)

#define EMMC_SECTOR_SIZE      512u

struct gpt_header {
	uint64_t signature;           /* "EFI PART" */
	uint32_t revision;
	uint32_t header_size;
	uint32_t header_crc32;
	uint32_t reserved;
	uint64_t my_lba;
	uint64_t alternate_lba;
	uint64_t first_usable_lba;
	uint64_t last_usable_lba;
	uint8_t  disk_guid[16];
	uint64_t partition_entry_lba;
	uint32_t num_partition_entries;
	uint32_t sizeof_partition_entry;
	uint32_t partition_entry_array_crc32;
} __attribute__((packed));

struct gpt_entry {
	uint8_t  type_guid[16];
	uint8_t  unique_guid[16];
	uint64_t starting_lba;
	uint64_t ending_lba;
	uint64_t attributes;
	uint16_t partition_name[36];
} __attribute__((packed));

struct op2_emmc_info {
	vm_offset_t regs;
	vm_offset_t core_regs;
	uint64_t first_block;
	uint64_t nblocks;
	uint32_t secsize;
	int bmajor;
	int cmajor;
	dev_t bdev;
	bool ready;
};

static struct op2_emmc_info op2_emmc;
static uint8_t op2_sector_buf[EMMC_SECTOR_SIZE] __attribute__((aligned(64)));

static lck_grp_t *op2_emmc_grp = NULL;
static lck_mtx_t *op2_emmc_lock = NULL;
static int op2_emmc_in_recovery = 0; /* card-side abort recursion guard */
static uint64_t op2_emmc_recoveries = 0;
static int op2_emmc_dat0_wait(void);
static void op2_emmc_card_abort(void);

static inline uint32_t sdhc_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(op2_emmc.regs + off);
}

static inline void sdhc_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(op2_emmc.regs + off) = val;
}

static inline uint16_t sdhc_rd16(uint32_t off)
{
	return *(volatile uint16_t *)(op2_emmc.regs + off);
}

static inline void sdhc_wr16(uint32_t off, uint16_t val)
{
	*(volatile uint16_t *)(op2_emmc.regs + off) = val;
}

static inline uint8_t sdhc_rd8(uint32_t off)
{
	return *(volatile uint8_t *)(op2_emmc.regs + off);
}

static inline void sdhc_wr8(uint32_t off, uint8_t val)
{
	*(volatile uint8_t *)(op2_emmc.regs + off) = val;
}

static inline uint32_t __unused sdhc_core_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(op2_emmc.core_regs + off);
}

static inline void __unused sdhc_core_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(op2_emmc.core_regs + off) = val;
}

/*
 * Bounded busy-wait on the arch counter.
 *
 * delay() must never be used in this driver. On arm64 it lands in
 * _clock_delay_until_deadline_with_leeway(), which only spins when
 * ml_delay_should_spin() is TRUE -- and that returns FALSE for as long as
 * cdp->cpu_idle_latency is 0, i.e. all through bsd_init. It then takes the
 * blocking branch:
 *
 *     assert_wait_deadline((event_t)clock_delay_until, THREAD_UNINT, deadline);
 *     thread_block(THREAD_CONTINUE_NULL);
 *
 * Waking from that needs the periodic timer tick. At this point in boot the
 * vtimer has fired exactly once ("timer tick: 1" is the last line in every
 * capture) and has not been re-armed, so the thread sleeps forever and the
 * probe hangs immediately after the first CMD13 timeout -- with no output,
 * because every print sits past the hang point.
 *
 * ml_get_timebase() is a bare CNTVCT_EL0 read: no locks, no scheduler, no
 * interrupt dependency. The rest of this file already uses that idiom, so
 * this keeps the driver uniform and unblockable.
 */
#define EMMC_TB_PER_US   (192ULL / 10ULL)        /* 19.2 MHz arch timer */

static void emmc_delay_us(uint32_t usec)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = (uint64_t)usec * EMMC_TB_PER_US;

	while ((ml_get_timebase() - start) < ticks)
		__asm__ volatile("isb" ::: "memory");
}

static void sdhc_set_clock(uint32_t freq_hz)
{
	uint16_t clk = sdhc_rd16(SDHCI_CLOCK_CONTROL);
	sdhc_wr16(SDHCI_CLOCK_CONTROL, clk & ~0x0004);

	uint32_t base_clk = 200000000;
	uint32_t div = base_clk / (2 * freq_hz);
	if (div > 0x3FF) div = 0x3FF;
	if (div == 0) div = 1;

	uint16_t clk_val = ((div & 0xFF) << 8) | (((div >> 8) & 0x3) << 6);
	sdhc_wr16(SDHCI_CLOCK_CONTROL, clk_val | 0x0001);

	uint64_t start = ml_get_timebase();
	while (!(sdhc_rd16(SDHCI_CLOCK_CONTROL) & 0x0002)) {
		if (ml_get_timebase() - start > 50000ULL * 192ULL / 10ULL)
			break;
		__asm__ volatile("isb");
	}

	sdhc_wr16(SDHCI_CLOCK_CONTROL, clk_val | 0x0001 | 0x0004);
	emmc_delay_us(10000);
}

static int sdhc_send_cmd(uint16_t opcode, uint32_t arg, uint16_t flags, uint32_t *resp0)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 500000ULL * 192ULL / 10ULL; /* 500ms: cover GC spikes */
	while (sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_CMD_INHIBIT) {
		if (ml_get_timebase() - start >= ticks) {
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD);
			emmc_delay_us(1000);
			return -1;
		}
		__asm__ volatile("isb");
	}

	if ((flags & SDHCI_CMD_DATA_PRESENT) || (flags & SDHCI_CMD_RESP_SHORT_BUSY)) {
		start = ml_get_timebase();
		while (sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_DATA_INHIBIT) {
			if (ml_get_timebase() - start >= ticks) {
				sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_DATA);
				emmc_delay_us(1000);
				/* OP2: card-side recovery (loop-10: -2 is a wedged
				 * card, not media; controller reset alone never
				 * clears it). */
				op2_emmc_card_abort();
				return -2;
			}
			__asm__ volatile("isb");
		}
	}

	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	sdhc_wr32(SDHCI_ARGUMENT, arg);

	uint16_t cmd_val = ((opcode & 0x3F) << 8) | (flags & 0xFF);
	sdhc_wr16(SDHCI_COMMAND, cmd_val);

	start = ml_get_timebase();
	ticks = 100000ULL * 192ULL / 10ULL;
	uint32_t is = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}

	if (is & SDHCI_INT_ERROR) {
		printf("OP2 eMMC:   cmd%u ERROR is=0x%08x es=0x%04x ps=0x%08x\n",
		    opcode, is, sdhc_rd16(SDHCI_ERROR_STATUS),
		    sdhc_rd32(SDHCI_PRESENT_STATE));
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD);
		uint64_t t = ml_get_timebase();
		while ((sdhc_rd8(SDHCI_SOFTWARE_RESET) & SDHCI_RESET_CMD) &&
		       (ml_get_timebase() - t < 10000ULL * 192ULL / 10ULL)) {
			__asm__ volatile("isb");
		}
		return -3;
	}
	if (!(is & SDHCI_INT_RESPONSE)) {
		/* is == 0 means INT_STATUS never moved at all, which is a
		 * different fault from a real response timeout: the command
		 * was never executed, or status latching is disabled. */
		printf("OP2 eMMC:   cmd%u TIMEOUT is=0x%08x es=0x%04x ps=0x%08x "
		    "ien=0x%08x clk=0x%04x hc=0x%02x\n",
		    opcode, is, sdhc_rd16(SDHCI_ERROR_STATUS),
		    sdhc_rd32(SDHCI_PRESENT_STATE), sdhc_rd32(SDHCI_INT_ENABLE),
		    sdhc_rd16(SDHCI_CLOCK_CONTROL), sdhc_rd8(SDHCI_HOST_CONTROL));
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD);
		uint64_t t = ml_get_timebase();
		while ((sdhc_rd8(SDHCI_SOFTWARE_RESET) & SDHCI_RESET_CMD) &&
		       (ml_get_timebase() - t < 10000ULL * 192ULL / 10ULL)) {
			__asm__ volatile("isb");
		}
		return -4;
	}

	if (resp0) {
		*resp0 = sdhc_rd32(SDHCI_RESPONSE);
	}

	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);
	return 0;
}

/*
 * Ask the card for its state (CMD13) and report whether it is in TRAN.
 *
 * CMD13 needs no data phase, so this is the cheapest possible liveness probe
 * for the whole command path: host -> card -> host.
 */
static int sdhc_card_in_tran(void)
{
	uint32_t status = 0;
	int ret = sdhc_send_cmd(13, 0x00010000,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT,
	    &status);

	printf("OP2 eMMC:   CMD13 ret=%d status=0x%08x state=%u\n",
	    ret, status, (status >> 9) & 0xF);
	return (ret == 0 && (((status >> 9) & 0xF) == 4)) ? 0 : -1;
}

static int sdhc_init_card(void)
{
	uint32_t status = 0;
	int ret;

	/*
	 * SDCC latches INT_STATUS only for bits enabled in INT_ENABLE. LK hands
	 * over with that register cleared, so the very first command we issue
	 * returns "no response" with INT_STATUS reading 0x00000000 -- not a
	 * response timeout, just nothing recorded. Enable everything for
	 * latching but leave SIGNAL_ENABLE at 0: this driver polls, and an
	 * unexpected IRQ here would reach the generic sleh_irq path with no
	 * handler installed.
	 */
	sdhc_wr32(SDHCI_INT_ENABLE, 0xFFFFFFFF);
	sdhc_wr32(SDHCI_SIGNAL_ENABLE, 0);
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);

	/*
	 * Verify if card is already in TRAN state (RCA = 1).
	 * NOTE (loop-14): XNU must NOT blindly re-init here: CMD0(0xF0F0F0F0)
	 * from the shim-established TRAN state wedges the card (CMD2 fails,
	 * no root, panic). Inherit shim state; mid-run wedges are handled by
	 * the CMD12 card-side recovery in sdhc_send_cmd instead.
	 */
	if (sdhc_card_in_tran() == 0) {
		return 0;
	}

	/*
	 * The "LK just read boot.img through this controller, so it is ready"
	 * assumption in the file header does not hold. Evidence (m2-b13.log):
	 *
	 *   PRESENT_STATE=0x01f80000 CLOCK_CONTROL=0x0007 ... VERSION=0x2e02
	 *   cmd13 TIMEOUT is=0x00000000 es=0x0000 ps=0x01f80001 ien=0xffffffff
	 *
	 * The clock reports stable, the divider is correct, and INT_ENABLE
	 * accepted an all-ones write -- yet writing COMMAND latches
	 * CMD_INHIBIT and yields no completion and no error, even for CMD0
	 * with RESP_NONE, which cannot time out waiting for a card response.
	 *
	 * A command that never shifts out looks exactly like that, and
	 * register readback survives clock gating, so the block can read as
	 * fully configured while no card clock is running at all. Take the
	 * host over one step at a time and re-probe after each, so a single
	 * boot shows which step actually mattered.
	 */

	/* Step 1: standard SDHCI mode. Outside HC mode the standard register
	 * block's command engine is not what drives the bus. */
	{
		uint32_t v = sdhc_core_rd32(CORE_HC_MODE);
		if (!(v & HC_MODE_EN)) {
			sdhc_core_wr32(CORE_HC_MODE, v | HC_MODE_EN | FF_CLK_SW_RST_DIS);
			printf("OP2 eMMC: [1] HC_MODE 0x%08x -> 0x%08x\n",
			    v, sdhc_core_rd32(CORE_HC_MODE));
			if (sdhc_card_in_tran() == 0) {
				return 0;
			}
		} else {
			printf("OP2 eMMC: [1] HC_MODE already 0x%08x\n", v);
		}
	}

	/* Step 2: vendor bus power. The core acknowledges BUS_ON/IO_HIGH in
	 * PWRCTL_STATUS, then the bits are cleared by writing them back. */
	{
		uint64_t t;
		uint32_t st;
		uint32_t v = sdhc_core_rd32(CORE_PWRCTL_CTL);

		sdhc_core_wr32(CORE_PWRCTL_CTL, v | CORE_PWRCTL_BUS_ON | CORE_PWRCTL_IO_HIGH);
		t = ml_get_timebase();
		while (!((st = sdhc_core_rd32(CORE_PWRCTL_STATUS)) & CORE_PWRCTL_BUS_SUCCESS) &&
		       (ml_get_timebase() - t) < 100000ULL * EMMC_TB_PER_US) {
			__asm__ volatile("isb" ::: "memory");
		}
		sdhc_core_wr32(CORE_PWRCTL_CLEAR, st);
		printf("OP2 eMMC: [2] PWRCTL ctl 0x%08x st 0x%08x\n", v, st);
		if (sdhc_card_in_tran() == 0) {
			return 0;
		}
	}

	/* Step 3: SDHCI bus power -- 3.3 V, bus power on. */
	{
		uint8_t pc = sdhc_rd8(SDHCI_POWER_CONTROL);
		sdhc_wr8(SDHCI_POWER_CONTROL, 0x0F);
		emmc_delay_us(2000);
		printf("OP2 eMMC: [3] POWER_CONTROL 0x%02x -> 0x%02x\n",
		    pc, sdhc_rd8(SDHCI_POWER_CONTROL));
		if (sdhc_card_in_tran() == 0) {
			return 0;
		}
	}

	printf("OP2 eMMC:   host takeover failed, falling back to full init\n");

	sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
	emmc_delay_us(1000);
	/* Data timeout: reset default 0x0 = 2^13 SDCLKs (328us @25MHz) is
	 * shorter than eMMC latency spikes (GC/refresh), causing spurious
	 * DATA TIMEOUT errors. Max 0xE = 2^27 clocks (~5.4s @25MHz). */
	sdhc_wr8(SDHCI_TIMEOUT_CONTROL, 0x0E);
	sdhc_wr16(SDHCI_HOST_CONTROL2, 0);
	sdhc_wr8(SDHCI_HOST_CONTROL, 0);
	printf("OP2 eMMC:   reset done, PRESENT_STATE=0x%08x\n", sdhc_rd32(SDHCI_PRESENT_STATE));
	sdhc_set_clock(400000);
	printf("OP2 eMMC:   clock 400k, CLOCK_CONTROL=0x%04x\n", sdhc_rd16(SDHCI_CLOCK_CONTROL));

	/* CMD0: Pre-Idle and Idle reset */
	ret = sdhc_send_cmd(0, 0xF0F0F0F0, SDHCI_CMD_RESP_NONE, 0);
	printf("OP2 eMMC:   CMD0(go idle) ret=%d\n", ret);
	emmc_delay_us(5000);
	ret = sdhc_send_cmd(0, 0x00000000, SDHCI_CMD_RESP_NONE, 0);
	printf("OP2 eMMC:   CMD0(0) ret=%d\n", ret);
	emmc_delay_us(10000);

	/* CMD1: SEND_OP_COND */
	uint32_t ocr = 0;
	ret = sdhc_send_cmd(1, 0x00000000, SDHCI_CMD_RESP_SHORT, &ocr);
	printf("OP2 eMMC:   CMD1(probe) ret=%d ocr=0x%08x\n", ret, ocr);
	if (ret != 0) return -1;

	int ocr_ready = 0;
	for (int i = 0; i < 100; i++) {
		ret = sdhc_send_cmd(1, 0x40FF8080, SDHCI_CMD_RESP_SHORT, &ocr);
		if (ret == 0 && (ocr & 0x80000000)) {
			ocr_ready = 1;
			printf("OP2 eMMC:   CMD1 ready after %d try(s), ocr=0x%08x\n", i + 1, ocr);
			break;
		}
		emmc_delay_us(10000);
	}
	if (!ocr_ready) {
		printf("OP2 eMMC:   CMD1 never reported ready, last ret=%d ocr=0x%08x\n", ret, ocr);
		return -2;
	}

	/* CMD2: ALL_SEND_CID */
	ret = sdhc_send_cmd(2, 0, SDHCI_CMD_RESP_LONG | SDHCI_CMD_CRC_CHECK, 0);
	printf("OP2 eMMC:   CMD2 ret=%d\n", ret);
	if (ret != 0) return -3;

	/* CMD3: SET_RELATIVE_ADDR */
	ret = sdhc_send_cmd(3, 0x00010000,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT,
	    &status);
	printf("OP2 eMMC:   CMD3 ret=%d status=0x%08x\n", ret, status);
	if (ret != 0) return -4;

	/* CMD7: SELECT_CARD */
	ret = sdhc_send_cmd(7, 0x00010000,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT_BUSY,
	    &status);
	printf("OP2 eMMC:   CMD7 ret=%d status=0x%08x\n", ret, status);
	if (ret != 0) return -5;

	/* CMD6: SWITCH to 8-bit bus */
	ret = sdhc_send_cmd(6, 0x03B70200,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT_BUSY,
	    &status);
	printf("OP2 eMMC:   CMD6(8-bit) ret=%d status=0x%08x\n", ret, status);
	/*
	 * Bus width. The card is now in 8-bit mode (EXT_CSD[183] = 2), so the
	 * controller must match it.
	 *
	 * HOST_CONTROL bit 4 is the spec's Extended Data Transfer Width
	 * (SDHCI 3.0), but this controller reports VERSION 0x2e02 -- SDHCI
	 * 2.00, where bit 4 is reserved and the vendor put 8-bit on bit 5.
	 * LK hands over 0x30 (both bits) after reading boot.img through this
	 * exact controller in 8-bit mode, so reproduce that value instead of
	 * betting on one bit. Writing bit 4 alone leaves the controller on a
	 * narrower bus than the card: the command phase stays perfect (CMD17
	 * R1 = 0x900, TRAN + READY) while every data phase dies with a Data
	 * CRC Error (is=0x00208000 es=0x0020).
	 */
	sdhc_wr8(SDHCI_HOST_CONTROL, SDHCI_CTRL_8BITBUS | 0x20);
	printf("OP2 eMMC:   HOST_CONTROL=0x%02x CLOCK_CONTROL=0x%04x\n",
	    sdhc_rd8(SDHCI_HOST_CONTROL), sdhc_rd16(SDHCI_CLOCK_CONTROL));
	emmc_delay_us(1000);

	/* Switch to 25 MHz */
	sdhc_set_clock(25000000);

	/* CMD16: SET_BLOCKLEN to 512 */
	ret = sdhc_send_cmd(16, 512,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT,
	    &status);
	printf("OP2 eMMC:   CMD16 ret=%d status=0x%08x\n", ret, status);

	return 0;
}

/* Wait for DAT0 high (card not busy after R1b); 5s. Returns 0 if ready. */
static int
op2_emmc_dat0_wait(void)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 5000000ULL * 192ULL / 10ULL;
	while (!(sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_DAT0_LEVEL)) {
		if (ml_get_timebase() - start >= ticks) {
			return -1;
		}
		__asm__ volatile("isb");
	}
	return 0;
}

/* Abort any card-side open transfer (CMD12) and re-check state (CMD13).
 * Guarded: recovery commands that wedge return without recursing. */
static void
op2_emmc_card_abort(void)
{
	uint32_t st = 0;
	if (op2_emmc_in_recovery) {
		return;
	}
	op2_emmc_in_recovery = 1;
	sdhc_send_cmd(12, 0,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK |
	    SDHCI_CMD_RESP_SHORT_BUSY, &st);
	emmc_delay_us(2000);
	sdhc_send_cmd(13, 0x00010000,
	    SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK |
	    SDHCI_CMD_RESP_SHORT, &st);
	op2_emmc_recoveries++;
	op2_emmc_in_recovery = 0;
}

static int sdhc_read_single_block(uint32_t lba, uint8_t *buf)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 500000ULL * 192ULL / 10ULL;

	if (op2_emmc_dat0_wait() != 0) {
		printf("OP2 eMMC:   read lba %u: DAT0 never released (ps=0x%08x)\n",
		    lba, sdhc_rd32(SDHCI_PRESENT_STATE));
		op2_emmc_card_abort();
		return -1;
	}
	while (sdhc_rd32(SDHCI_PRESENT_STATE) & (SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT)) {
		if (ml_get_timebase() - start >= ticks) {
			printf("OP2 eMMC:   read lba %u: inhibit stuck (ps=0x%08x)\n",
			    lba, sdhc_rd32(SDHCI_PRESENT_STATE));
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			op2_emmc_card_abort();
			return -1;
		}
		__asm__ volatile("isb");
	}

	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	sdhc_wr16(SDHCI_BLOCK_SIZE, 512);
	sdhc_wr16(SDHCI_BLOCK_COUNT, 1);
	sdhc_wr32(SDHCI_ARGUMENT, lba);
	sdhc_wr16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_READ | SDHCI_TRNS_BLK_CNT_EN);

	uint16_t cmd_flags = SDHCI_CMD_DATA_PRESENT | SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT;
	sdhc_wr16(SDHCI_COMMAND, (17 << 8) | cmd_flags);

	start = ml_get_timebase();
	ticks = 100000ULL * 192ULL / 10ULL;
	uint32_t is = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if ((is & SDHCI_INT_ERROR) || !(is & SDHCI_INT_RESPONSE)) {
		printf("OP2 eMMC:   read lba %u: CMD17 no response is=0x%08x es=0x%04x ps=0x%08x\n",
		    lba, is, sdhc_rd16(SDHCI_ERROR_STATUS), sdhc_rd32(SDHCI_PRESENT_STATE));
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -2;
	}
	printf("OP2 eMMC:   read lba %u: CMD17 ok r1=0x%08x is=0x%08x\n",
	    lba, sdhc_rd32(SDHCI_RESPONSE), is);
	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);

	start = ml_get_timebase();
	ticks = 200000ULL * 192ULL / 10ULL;
	int data_ready = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & SDHCI_INT_ERROR)
			break;
		if ((is & SDHCI_INT_DATA_AVAIL) || (sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_BUFFER_READ_EN)) {
			data_ready = 1;
			break;
		}
		__asm__ volatile("isb");
	}
	if (!data_ready || (is & SDHCI_INT_ERROR)) {
		printf("OP2 eMMC:   read lba %u: no data is=0x%08x es=0x%04x ps=0x%08x\n",
		    lba, is, sdhc_rd16(SDHCI_ERROR_STATUS), sdhc_rd32(SDHCI_PRESENT_STATE));
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -3;
	}
	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_DATA_AVAIL);

	uint32_t *p = (uint32_t *)(void *)buf;
	for (int i = 0; i < 128; i++) {
		p[i] = sdhc_rd32(SDHCI_BUFFER);
	}

	start = ml_get_timebase();
	ticks = 100000ULL * 192ULL / 10ULL;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if (is & SDHCI_INT_ERROR) {
		printf("OP2 eMMC:   read lba %u: data end error is=0x%08x es=0x%04x ps=0x%08x\n",
		    lba, is, sdhc_rd16(SDHCI_ERROR_STATUS), sdhc_rd32(SDHCI_PRESENT_STATE));
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -4;
	}
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	return 0;
}

/*
 * Multi-block PIO read (CMD18 + Auto-CMD12). One command per run of up to
 * 128 sectors instead of one CMD17 per 512 bytes: removes 7 of every 8
 * command round-trips on a 4 KB page-in. Same error codes as the single
 * path; the caller falls back to single-block reads on any failure.
 */
#define SDHCI_TRNS_AUTO_CMD12 (1u << 2)
#define SDHCI_TRNS_MULTI      (1u << 5)
static uint64_t op2_emmc_multi_cmds = 0, op2_emmc_multi_fails = 0;
static int op2_emmc_multi_ok = -1;   /* -1 = boot-arg not parsed yet */

static int sdhc_read_multi_block(uint32_t lba, uint8_t *buf, uint32_t nblk)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 500000ULL * 192ULL / 10ULL;

	/*
	 * Progress beacon for the shared-cache slide.
	 *
	 * After vm_shared_region_slide() returns KERN_SUCCESS, dyld maps the
	 * 1.28 GB cache and starts faulting pages out of it. Those faults come
	 * through here as multi-block reads, which unlike the single-block path
	 * print nothing -- so "dyld is slowly paging in 40 MB" and "dyld is
	 * wedged" look identical: total silence. Every 128 transfers is a line,
	 * which is frequent enough to see within a second and rare enough not
	 * to flood the ring.
	 */
	{
		static uint64_t mb_calls;
		if ((++mb_calls & 127) == 0) {
			printf("OP2 eMMC: mb#%llu lba %u n %u\n",
			    (unsigned long long)mb_calls, lba, nblk);
		}
	}

	if (op2_emmc_dat0_wait() != 0) {
		op2_emmc_card_abort();
		return -1;
	}
	while (sdhc_rd32(SDHCI_PRESENT_STATE) & (SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT)) {
		if (ml_get_timebase() - start >= ticks) {
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			op2_emmc_card_abort();
			return -1;
		}
		__asm__ volatile("isb");
	}

	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	sdhc_wr16(SDHCI_BLOCK_SIZE, 512);
	sdhc_wr16(SDHCI_BLOCK_COUNT, (uint16_t)nblk);
	sdhc_wr32(SDHCI_ARGUMENT, lba);
	sdhc_wr16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_READ | SDHCI_TRNS_BLK_CNT_EN |
	    SDHCI_TRNS_MULTI | SDHCI_TRNS_AUTO_CMD12);

	uint16_t cmd_flags = SDHCI_CMD_DATA_PRESENT | SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT;
	sdhc_wr16(SDHCI_COMMAND, (18 << 8) | cmd_flags);

	start = ml_get_timebase();
	ticks = 100000ULL * 192ULL / 10ULL;
	uint32_t is = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if ((is & SDHCI_INT_ERROR) || !(is & SDHCI_INT_RESPONSE)) {
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -2;
	}
	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);

	uint32_t *p = (uint32_t *)(void *)buf;
	for (uint32_t b = 0; b < nblk; b++) {
		start = ml_get_timebase();
		ticks = 200000ULL * 192ULL / 10ULL;
		int data_ready = 0;
		while (ml_get_timebase() - start < ticks) {
			is = sdhc_rd32(SDHCI_INT_STATUS);
			if (is & SDHCI_INT_ERROR)
				break;
			if ((is & SDHCI_INT_DATA_AVAIL) || (sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_BUFFER_READ_EN)) {
				data_ready = 1;
				break;
			}
			__asm__ volatile("isb");
		}
		if (!data_ready || (is & SDHCI_INT_ERROR)) {
			sdhc_wr32(SDHCI_INT_STATUS, is);
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			op2_emmc_card_abort();
			return -3;
		}
		sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_DATA_AVAIL);
		for (int i = 0; i < 128; i++) {
			*p++ = sdhc_rd32(SDHCI_BUFFER);
		}
	}

	start = ml_get_timebase();
	ticks = 200000ULL * 192ULL / 10ULL;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if ((is & SDHCI_INT_ERROR) || !(is & SDHCI_INT_DATA_END)) {
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -4;
	}
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	return 0;
}

/*
 * ADMA2 reads (2026-11-12, docs/FOUNDATION-BENCH.md): PIO pulls SDHCI_BUFFER one 32-bit device read at a time and
 * topped out at 16.7 MB/s sequential, ~640 us per 16 KB page, holding a CPU throughout -- the root of the lag on the
 * CPU and GPU builds alike. Here the controller writes into a physically contiguous bounce buffer through a 32-bit
 * ADMA2 descriptor table (two 64 KB descriptors: up to 256 sectors per CMD18), the CPU waits for DATA_END, invalidates
 * the buffer and copies it out (a cached memcpy, GB/s). Writes stay PIO. A boot self-test compares DMA with PIO reads
 * byte for byte (op2_emmc_dma_ok); boot-arg op2_emmc_dma=0 turns it off; any DMA failure falls back to PIO.
 */
#define SDHCI_DMA_ADDRESS       0x00
#define SDHCI_TRNS_DMA          (1u << 0)
#define SDHCI_CAPABILITIES      0x40
#define  SDHCI_CAN_DO_ADMA2     (1u << 19)
#define SDHCI_ADMA_ERROR        0x54
#define SDHCI_ADMA_ADDRESS      0x58
#define  SDHCI_CTRL_DMA_MASK    (3u << 3)
#define  SDHCI_CTRL_ADMA32      (2u << 3)
#define SDHCI_INT_ADMA_ERROR    (1u << 25)
#define OP2_DMA_MAX_SECTORS     256u
#define OP2_DMA_DATA_BYTES      (OP2_DMA_MAX_SECTORS * EMMC_SECTOR_SIZE)
#define OP2_DMA_DESC_BYTES      4096u

extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, void *physicalAddress);
extern uint64_t kvtophys(vm_offset_t va);   /* pmap_paddr_t, not visible to BSD */

static uint8_t *op2_dma_desc, *op2_dma_data;
static uint32_t op2_dma_desc_pa, op2_dma_data_pa;
static int op2_emmc_dma_ok = -1;            /* -1 untested, 0 off, 1 on */
static uint64_t op2_emmc_dma_cmds = 0, op2_emmc_dma_fails = 0;

static inline void
op2_dma_civac(const void *va, size_t size)
{
	uintptr_t a = (uintptr_t)va & ~(uintptr_t)63, end = ((uintptr_t)va + size + 63) & ~(uintptr_t)63;
	__asm__ volatile("dsb sy" ::: "memory");
	for (; a < end; a += 64)
		__asm__ volatile("dc civac, %0" : : "r"(a) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
}

/* the bounce buffer and descriptor table, once; false (DMA stays off) if not possible */
static bool
op2_dma_setup(void)
{
	if (op2_dma_data)
		return true;
	if (!(sdhc_rd32(SDHCI_CAPABILITIES) & SDHCI_CAN_DO_ADMA2)) {
		printf("OP2 eMMC: controller has no ADMA2 (caps 0x%08x)\n", sdhc_rd32(SDHCI_CAPABILITIES));
		return false;
	}
	uint8_t *mem = (uint8_t *)IOMallocContiguous(OP2_DMA_DESC_BYTES + OP2_DMA_DATA_BYTES, 4096, NULL);
	if (!mem) {
		printf("OP2 eMMC: no contiguous memory for DMA\n");
		return false;
	}
	uint64_t pa = kvtophys((vm_offset_t)mem);
	uint64_t pa_end = kvtophys((vm_offset_t)mem + OP2_DMA_DESC_BYTES + OP2_DMA_DATA_BYTES - 1);
	if (pa == 0 || pa_end >= (1ULL << 32) || pa_end - pa != OP2_DMA_DESC_BYTES + OP2_DMA_DATA_BYTES - 1) {
		printf("OP2 eMMC: DMA buffer at 0x%llx..0x%llx is not 32-bit contiguous\n",
		    (unsigned long long)pa, (unsigned long long)pa_end);
		return false;
	}
	op2_dma_desc = mem;
	op2_dma_data = mem + OP2_DMA_DESC_BYTES;
	op2_dma_desc_pa = (uint32_t)pa;
	op2_dma_data_pa = (uint32_t)(pa + OP2_DMA_DESC_BYTES);
	/* the ADMA error must reach INT_STATUS (the bootloader enabled what PIO needs) */
	sdhc_wr32(SDHCI_INT_ENABLE, sdhc_rd32(SDHCI_INT_ENABLE) | SDHCI_INT_ADMA_ERROR | SDHCI_INT_DATA_END);
	printf("OP2 eMMC: ADMA2 bounce buffer %u KB at PA 0x%08x, descriptors at 0x%08x\n",
	    OP2_DMA_DATA_BYTES >> 10, op2_dma_data_pa, op2_dma_desc_pa);
	/* the bus as the bootloader left it: 42 MB/s with DMA (round fable-43) says high speed 52 MHz, not HS200 */
	printf("OP2 eMMC: bus: clock ctl 0x%04x host ctl 0x%02x host ctl2 0x%04x caps 0x%08x/0x%08x\n",
	    sdhc_rd16(SDHCI_CLOCK_CONTROL), sdhc_rd8(SDHCI_HOST_CONTROL), sdhc_rd16(SDHCI_HOST_CONTROL2),
	    sdhc_rd32(SDHCI_CAPABILITIES), sdhc_rd32(SDHCI_CAPABILITIES + 4));
	return true;
}

static void
op2_dma_select(bool adma)
{
	uint8_t hc = sdhc_rd8(SDHCI_HOST_CONTROL);
	hc = (uint8_t)((hc & ~SDHCI_CTRL_DMA_MASK) | (adma ? SDHCI_CTRL_ADMA32 : 0));
	sdhc_wr8(SDHCI_HOST_CONTROL, hc);
}

/* CMD18 of nblk (2..256) sectors by ADMA2 into buf; the same error codes as sdhc_read_multi_block */
static int
sdhc_read_dma(uint32_t lba, uint8_t *buf, uint32_t nblk)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 500000ULL * 192ULL / 10ULL;

	if (op2_emmc_dat0_wait() != 0) {
		op2_emmc_card_abort();
		return -1;
	}
	while (sdhc_rd32(SDHCI_PRESENT_STATE) & (SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT)) {
		if (ml_get_timebase() - start >= ticks) {
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			op2_emmc_card_abort();
			return -1;
		}
		__asm__ volatile("isb");
	}

	/* descriptors: tran, valid; 64 KB each (length 0 = 65536), the last one END */
	uint32_t bytes = nblk * EMMC_SECTOR_SIZE, ndesc = 0;
	uint32_t *d = (uint32_t *)(void *)op2_dma_desc;
	for (uint32_t off = 0; off < bytes; off += 65536) {
		uint32_t len = MIN(65536u, bytes - off);
		uint32_t attr = 0x21 | (off + len >= bytes ? 0x2 : 0);
		d[ndesc * 2] = attr | ((len & 0xffff) << 16);
		d[ndesc * 2 + 1] = op2_dma_data_pa + off;
		ndesc++;
	}
	op2_dma_civac(op2_dma_desc, ndesc * 8);
	op2_dma_civac(op2_dma_data, bytes);   /* nothing dirty may land on top of the DMA */

	op2_dma_select(true);
	sdhc_wr32(SDHCI_ADMA_ADDRESS, op2_dma_desc_pa);
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	sdhc_wr16(SDHCI_BLOCK_SIZE, 512 | (7u << 12));
	sdhc_wr16(SDHCI_BLOCK_COUNT, (uint16_t)nblk);
	sdhc_wr32(SDHCI_ARGUMENT, lba);
	sdhc_wr16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_DMA | SDHCI_TRNS_READ | SDHCI_TRNS_BLK_CNT_EN |
	    SDHCI_TRNS_MULTI | SDHCI_TRNS_AUTO_CMD12);
	uint16_t cmd_flags = SDHCI_CMD_DATA_PRESENT | SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT;
	sdhc_wr16(SDHCI_COMMAND, (18 << 8) | cmd_flags);

	int rc = 0;
	uint32_t is = 0;
	start = ml_get_timebase();
	ticks = 500000ULL * 192ULL / 10ULL;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if ((is & SDHCI_INT_ERROR) || !(is & SDHCI_INT_DATA_END)) {
		if (op2_emmc_dma_fails < 4)
			printf("OP2 eMMC: DMA read lba %u n %u: int 0x%08x adma_err 0x%02x\n", lba, nblk, is,
			    sdhc_rd8(SDHCI_ADMA_ERROR));
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		rc = (is & SDHCI_INT_DATA_END) ? -3 : -4;
	}
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	op2_dma_select(false);   /* PIO paths (single block, writes) expect no DMA selected */
	if (rc == 0) {
		op2_dma_civac(op2_dma_data, bytes);   /* drop anything speculatively fetched during the transfer */
		memcpy(buf, op2_dma_data, bytes);
	}
	return rc;
}

/* once: DMA must read what PIO reads, over two sizes, or it stays off this boot */
static void
op2_emmc_dma_selftest(void)
{
	int en = 0;   /* opt-in: pass op2_emmc_dma=1 */
	PE_parse_boot_argn("op2_emmc_dma", &en, sizeof(en));
	op2_emmc_dma_ok = 0;
	if (!en) {
		/*
		 * DMA stays opt-in (pass op2_emmc_dma=1).
		 *
		 * op2_dma_setup() asks IOMallocContiguous() for 132 KB
		 * (4 KB descriptors + 256 x 512 B bounce buffer). That
		 * allocation cannot be served during vfs_mountroot -- no pager,
		 * no healthy free-page list -- and blocks forever if attempted
		 * there. So the caller only reaches this function once
		 * op2_bsd_root_mounted is set (see bsd_init.c), which is why
		 * this is now safe to try; it stays opt-in because PIO
		 * multi-block reads are already verified working and there is
		 * no reason to change the default without a measured win.
		 */
		printf("OP2 eMMC: DMA reads off (PIO; pass op2_emmc_dma=1 to try ADMA2)\n");
		return;
	}
	if (!op2_dma_setup())
		return;
	static uint8_t st_dma[OP2_DMA_DATA_BYTES] __attribute__((aligned(64)));
	static uint8_t st_pio[OP2_DMA_DATA_BYTES] __attribute__((aligned(64)));
	const uint32_t sizes[2] = { 32, OP2_DMA_MAX_SECTORS };
	const uint32_t at[2] = { 4096, 8192 };
	for (int t = 0; t < 2; t++) {
		uint32_t lba = (uint32_t)(op2_emmc.first_block + at[t]), n = sizes[t];
		memset(st_dma, 0xa5, n * EMMC_SECTOR_SIZE);
		int rc = sdhc_read_dma(lba, st_dma, n);
		int pio = 0;
		for (uint32_t k = 0; rc == 0 && pio == 0 && k < n; k += 128)
			pio = sdhc_read_multi_block(lba + k, st_pio + k * EMMC_SECTOR_SIZE, MIN(128u, n - k));
		bool same = rc == 0 && pio == 0 && memcmp(st_dma, st_pio, n * EMMC_SECTOR_SIZE) == 0;
		if (!same) {
			uint32_t at_byte = 0;
			while (rc == 0 && pio == 0 && at_byte < n * EMMC_SECTOR_SIZE && st_dma[at_byte] == st_pio[at_byte])
				at_byte++;
			printf("OP2 eMMC: DMA self-test FAILED (%u sectors: dma rc %d, pio rc %d, first difference at byte %u)\n",
			    n, rc, pio, at_byte);
			return;
		}
	}
	/* timing, for the record: 4 MB both ways */
	uint64_t t0 = ml_get_timebase();
	int bad = 0;
	for (uint32_t k = 0; k < 8192 && !bad; k += OP2_DMA_MAX_SECTORS)
		bad = sdhc_read_dma((uint32_t)(op2_emmc.first_block + 16384 + k), st_dma, OP2_DMA_MAX_SECTORS);
	uint64_t t1 = ml_get_timebase();
	for (uint32_t k = 0; k < 8192 && !bad; k += 128)
		bad = sdhc_read_multi_block((uint32_t)(op2_emmc.first_block + 16384 + k), st_pio, 128);
	uint64_t t2 = ml_get_timebase();
	op2_emmc_dma_ok = 1;
	printf("OP2 eMMC: DMA self-test PASSED; 4 MB: DMA %llu us, PIO %llu us\n",
	    (unsigned long long)((t1 - t0) * 10 / 192), (unsigned long long)((t2 - t1) * 10 / 192));
}

static int sdhc_write_single_block(uint32_t lba, const uint8_t *buf)
{
	uint64_t start = ml_get_timebase();
	uint64_t ticks = 500000ULL * 192ULL / 10ULL;

	if (op2_emmc_dat0_wait() != 0) {
		op2_emmc_card_abort();
		return -1;
	}
	while (sdhc_rd32(SDHCI_PRESENT_STATE) & (SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT)) {
		if (ml_get_timebase() - start >= ticks) {
			sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			op2_emmc_card_abort();
			return -1;
		}
		__asm__ volatile("isb");
	}

	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	sdhc_wr16(SDHCI_BLOCK_SIZE, 512);
	sdhc_wr16(SDHCI_BLOCK_COUNT, 1);
	sdhc_wr32(SDHCI_ARGUMENT, lba);
	sdhc_wr16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN);

	uint16_t cmd_flags = SDHCI_CMD_DATA_PRESENT | SDHCI_CMD_INDEX_CHECK | SDHCI_CMD_CRC_CHECK | SDHCI_CMD_RESP_SHORT;
	sdhc_wr16(SDHCI_COMMAND, (24 << 8) | cmd_flags); /* CMD24: WRITE_BLOCK */

	start = ml_get_timebase();
	ticks = 100000ULL * 192ULL / 10ULL;
	uint32_t is = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if ((is & SDHCI_INT_ERROR) || !(is & SDHCI_INT_RESPONSE)) {
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -2;
	}
	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);

	start = ml_get_timebase();
	ticks = 200000ULL * 192ULL / 10ULL;
	int data_ready = 0;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & SDHCI_INT_ERROR)
			break;
		if ((is & SDHCI_INT_SPACE_AVAIL) || (sdhc_rd32(SDHCI_PRESENT_STATE) & SDHCI_BUFFER_WRITE_EN)) {
			data_ready = 1;
			break;
		}
		__asm__ volatile("isb");
	}
	if (!data_ready || (is & SDHCI_INT_ERROR)) {
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -3;
	}
	sdhc_wr32(SDHCI_INT_STATUS, SDHCI_INT_SPACE_AVAIL);

	const uint32_t *p = (const uint32_t *)(const void *)buf;
	for (int i = 0; i < 128; i++) {
		sdhc_wr32(SDHCI_BUFFER, p[i]);
	}

	start = ml_get_timebase();
	ticks = 500000ULL * 192ULL / 10ULL;
	while (ml_get_timebase() - start < ticks) {
		is = sdhc_rd32(SDHCI_INT_STATUS);
		if (is & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR))
			break;
		__asm__ volatile("isb");
	}
	if (is & SDHCI_INT_ERROR) {
		sdhc_wr32(SDHCI_INT_STATUS, is);
		sdhc_wr8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		op2_emmc_card_abort();
		return -4;
	}
	sdhc_wr32(SDHCI_INT_STATUS, 0xFFFFFFFF);
	return 0;
}

static int op2_emmc_find_partition(const char *want)
{
	int ret = sdhc_read_single_block(1, op2_sector_buf);
	if (ret != 0) {
		printf("OP2 eMMC: failed to read primary GPT header (LBA 1)\n");
		return ENXIO;
	}

	struct gpt_header *hdr = (struct gpt_header *)(void *)op2_sector_buf;
	if (hdr->signature != 0x5452415020494645ULL) {
		printf("OP2 eMMC: invalid GPT signature 0x%llx\n", hdr->signature);
		return ENXIO;
	}

	uint64_t part_lba = hdr->partition_entry_lba;
	uint32_t num_parts = hdr->num_partition_entries;
	uint32_t part_sz = hdr->sizeof_partition_entry;
	if (part_sz != 128 || num_parts == 0) {
		printf("OP2 eMMC: unsupported partition entries count %u size %u\n", num_parts, part_sz);
		return ENXIO;
	}
	if (num_parts > 64) num_parts = 64;

	uint64_t cur_sec = 0xFFFFFFFFFFFFFFFFULL;
	/*
	 * Remember the names we walked past. "no partition named X" on its own
	 * says nothing about whether the GPT was even read correctly; printing
	 * the table turns the same failure into a complete answer, which matters
	 * on a device we cannot inspect any other way.
	 */
	char seen[64][37];
	uint32_t nseen = 0;

	for (uint32_t i = 0; i < num_parts; i++) {
		uint64_t lba = part_lba + (i * part_sz / 512);
		uint32_t off = (i * part_sz) % 512;
		if (lba != cur_sec) {
			if (sdhc_read_single_block((uint32_t)lba, op2_sector_buf) != 0) {
				return ENXIO;
			}
			cur_sec = lba;
		}

		struct gpt_entry *entry = (struct gpt_entry *)(void *)(op2_sector_buf + off);
		int non_zero = 0;
		for (int g = 0; g < 16; g++) {
			if (entry->type_guid[g]) { non_zero = 1; break; }
		}
		if (!non_zero) continue;

		char name[37];
		unsigned c;
		for (c = 0; c < 36; c++) {
			uint16_t ch = entry->partition_name[c];
			if (ch == 0 || ch > 0x7f) break;
			name[c] = (char)ch;
		}
		name[c] = '\0';

		if (nseen < sizeof(seen) / sizeof(seen[0])) {
			strlcpy(seen[nseen++], name, sizeof(seen[0]));
		}

		if (strcmp(name, want) == 0) {
			uint64_t first = entry->starting_lba;
			uint64_t last = entry->ending_lba;
			if (last < first) return ENXIO;
			op2_emmc.first_block = first;
			op2_emmc.nblocks = last - first + 1;
			printf("OP2 eMMC: partition \"%s\" found: start LBA %llu, count %llu blocks (%llu MB)\n",
			       want, op2_emmc.first_block, op2_emmc.nblocks, (op2_emmc.nblocks * 512) / (1024 * 1024));
			return 0;
		}
	}

	printf("OP2 eMMC: no GPT partition named \"%s\"; %u partition(s) present:\n", want, nseen);
	for (uint32_t i = 0; i < nseen; i++) {
		printf("OP2 eMMC:   [%u] \"%s\"\n", i, seen[i]);
	}
	return ENOENT;
}

static int op2_emmc_writable = 0;

/*
 * Set by bsd_init once the root mount has completed. Until then the VM cannot
 * serve the contiguous allocation the ADMA2 setup needs, so the DMA self-test
 * must wait (see bsd_init.c and op2_emmc_dma_selftest below).
 */
int op2_bsd_root_mounted = 0;

static int op2_emmc_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p)
{
	if (!op2_emmc.ready) {
		return ENXIO;
	}
	if ((flags & FWRITE) && !op2_emmc_writable) {
		return EROFS;
	}
	return 0;
}

static int op2_emmc_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

/* Failure accounting: counters + ring of recent failures, dumped from the
 * deadline panic (inline prints wrap out of ramoops). Single CPU: no locking. */
static uint64_t op2_emmc_read_blocks = 0;
static uint64_t op2_emmc_fail_map = 0, op2_emmc_fail_oob = 0;
static uint64_t op2_emmc_fail_rd = 0, op2_emmc_fail_wr = 0;
static uint64_t op2_emmc_read_retries_ok = 0;
static uint64_t op2_emmc_write_retries_ok = 0;
#define OP2_EMMC_FAIL_RING_N 32
struct op2_emmc_fail_ent {
	uint64_t lba;
	uint64_t blkno;
	uint32_t count;
	int rc;
	char op;
};
static struct op2_emmc_fail_ent op2_emmc_fail_ring[OP2_EMMC_FAIL_RING_N];
static unsigned op2_emmc_fail_count = 0;

/*
 * Flush every mounted filesystem (same as the sync(2) syscall). Called
 * shortly before the op2_deadline reset so the non-clean reboot does not
 * leave half-written HFS metadata behind (allocation bitmap / catalog
 * damage accumulated over dozens of hard resets before this existed).
 */
struct sync_args;
extern int sync(proc_t p, struct sync_args *uap, int32_t *retval);
void op2_fs_sync(void);
void
op2_fs_sync(void)
{
	int32_t rv = 0;
	sync(kernproc, NULL, &rv);
	printf("OP2: filesystems synced (pre-reset)\n");
}

uint64_t op2_emmc_blocks_read(void);
uint64_t
op2_emmc_blocks_read(void)
{
	return op2_emmc_read_blocks;
}

uint64_t op2_emmc_multi_count(void);
uint64_t
op2_emmc_multi_count(void)
{
	return op2_emmc_multi_cmds;
}

void op2_emmc_dump_stats(void);
void
op2_emmc_dump_stats(void)
{
	unsigned nrec = op2_emmc_fail_count;
	unsigned first = nrec > OP2_EMMC_FAIL_RING_N ? nrec - OP2_EMMC_FAIL_RING_N : 0;
	printf("OP2 eMMC MULTI: cmds=%llu fails=%llu enabled=%d\n",
	    (unsigned long long)op2_emmc_multi_cmds, (unsigned long long)op2_emmc_multi_fails,
	    op2_emmc_multi_ok);
	printf("OP2 eMMC DMA: cmds=%llu fails=%llu enabled=%d\n", (unsigned long long)op2_emmc_dma_cmds,
	    (unsigned long long)op2_emmc_dma_fails, op2_emmc_dma_ok);
	if (op2_emmc.regs) {
		printf("OP2 eMMC bus: clock ctl 0x%04x host ctl 0x%02x host ctl2 0x%04x caps 0x%08x/0x%08x\n",
		    sdhc_rd16(SDHCI_CLOCK_CONTROL), sdhc_rd8(SDHCI_HOST_CONTROL), sdhc_rd16(SDHCI_HOST_CONTROL2),
		    sdhc_rd32(SDHCI_CAPABILITIES), sdhc_rd32(SDHCI_CAPABILITIES + 4));
	}
	printf("OP2 eMMC STATS: reads=%llu rd_fail=%llu wr_fail=%llu map_fail=%llu oob=%llu retry_ok=%llu wr_retry_ok=%llu recoveries=%llu fails_recorded=%u%s\n",
	    (unsigned long long)op2_emmc_read_blocks,
	    (unsigned long long)op2_emmc_fail_rd,
	    (unsigned long long)op2_emmc_fail_wr,
	    (unsigned long long)op2_emmc_fail_map,
	    (unsigned long long)op2_emmc_fail_oob,
	    (unsigned long long)op2_emmc_read_retries_ok,
	    (unsigned long long)op2_emmc_write_retries_ok,
	    (unsigned long long)op2_emmc_recoveries,
	    nrec, nrec > OP2_EMMC_FAIL_RING_N ? " (showing last 32)" : "");
	for (unsigned i = first; i < nrec; i++) {
		struct op2_emmc_fail_ent *e = &op2_emmc_fail_ring[i % OP2_EMMC_FAIL_RING_N];
		printf("OP2 eMMC FAILRING #%u: op=%c lba=%llu rc=%d blkno=%lld count=%u\n",
		    i, e->op, (unsigned long long)e->lba, e->rc,
		    (long long)e->blkno, e->count);
	}
}

static void
op2_emmc_fail_record(char op, uint64_t lba, int rc, uint64_t blkno, uint32_t count)
{
	/* SMP: unique slot per writer (strategy already serialized by
	 * op2_emmc_lock, but the dump can race; belt and braces). */
	unsigned slot = __atomic_fetch_add(&op2_emmc_fail_count, 1, __ATOMIC_RELAXED);
	struct op2_emmc_fail_ent *e = &op2_emmc_fail_ring[slot % OP2_EMMC_FAIL_RING_N];
	e->op = op;
	e->lba = lba;
	e->rc = rc;
	e->blkno = blkno;
	e->count = count;
}

/* Single-block read with two extra attempts for DATA-phase errors (-3/-4:
 * data/integrity timeouts are plausibly transient eMMC stalls). RESPONSE
 * errors (-1/-2: no response, sticky controller state) never recover by
 * retry (run131: 1 recovery in 2117 fails) and each attempt burns ~100ms,
 * so fail them immediately. Only repeated data failures fail the buf. */
static int
op2_emmc_read_retry(uint32_t lba, uint8_t *buf)
{
	int rc = sdhc_read_single_block(lba, buf);
	int tries = 1;
	/* -2 (response timeout) also retries: the abort+reset inside the
	 * failed attempt unwedges the card, so re-issuing usually lands.
	 * (loop-24: all 6 fails were -2, each instant-EIO without this.)
	 * -1 (DAT0 wedged 5s) still fails fast: retrying it would burn
	 * 15s/sector and wedge-amplify multi-sector bufs. */
	while ((rc == -2 || rc == -3 || rc == -4) && tries < 3) {
		rc = sdhc_read_single_block(lba, buf);
		tries++;
	}
	op2_emmc_read_blocks += (uint64_t)tries;
	if (tries > 1 && rc == 0) {
		op2_emmc_read_retries_ok++;
	}
	return rc;
}

static int
op2_emmc_write_retry(uint32_t lba, const uint8_t *buf)
{
	int rc = sdhc_write_single_block(lba, buf);
	int tries = 1;
	while ((rc == -2 || rc == -3 || rc == -4) && tries < 3) {
		rc = sdhc_write_single_block(lba, buf);
		tries++;
	}
	if (tries > 1 && rc == 0) {
		op2_emmc_write_retries_ok++;
	}
	return rc;
}

static void op2_emmc_strategy(buf_t bp)
{
	int error = 0;
	caddr_t vaddr = NULL;
	uint64_t off = (uint64_t)buf_blkno(bp) * op2_emmc.secsize;
	uint32_t count = buf_count(bp);
	uint64_t part_bytes = op2_emmc.nblocks * op2_emmc.secsize;

	buf_setresid(bp, count);
	if (!(buf_flags(bp) & B_READ)) {
		if (!op2_emmc_writable) {
			error = EROFS;
			goto done;
		}
	}
	if (off > part_bytes || count > part_bytes - off) {
		op2_emmc_fail_oob++;
		op2_emmc_fail_record('O', 0, EINVAL, (uint64_t)buf_blkno(bp), count);
		printf("OP2 eMMC FAIL oob: blkno=%lld count=%u off=%llu part=%llu\n",
		    (long long)buf_blkno(bp), count,
		    (unsigned long long)off, (unsigned long long)part_bytes);
		error = EINVAL;
		goto done;
	}
	if (count == 0) {
		goto done;
	}
	if (buf_map(bp, &vaddr)) {
		op2_emmc_fail_map++;
		op2_emmc_fail_record('M', 0, ENOMEM, (uint64_t)buf_blkno(bp), count);
		printf("OP2 eMMC FAIL buf_map: blkno=%lld count=%u flags=0x%x reads=%llu rd_fail=%llu map_fail=%llu\n",
		    (long long)buf_blkno(bp), count, buf_flags(bp),
		    (unsigned long long)op2_emmc_read_blocks,
		    (unsigned long long)op2_emmc_fail_rd,
		    (unsigned long long)op2_emmc_fail_map);
		error = EIO;
		goto done;
	}

	if (op2_emmc_lock) lck_mtx_lock(op2_emmc_lock);
	for (uint32_t done_bytes = 0; done_bytes < count; done_bytes += EMMC_SECTOR_SIZE) {
		uint64_t lba = op2_emmc.first_block + ((off + done_bytes) / EMMC_SECTOR_SIZE);
		uint32_t chunk = MIN(EMMC_SECTOR_SIZE, count - done_bytes);
		if (op2_emmc_multi_ok < 0) {
			int en = 1;
			PE_parse_boot_argn("op2_emmc_multi", &en, sizeof(en));
			op2_emmc_multi_ok = en ? 1 : 0;
			if (op2_emmc_multi_ok) {
				/* Self-test: 32 sectors via CMD18 must match 32 CMD17 reads
				 * byte for byte, or multi-block stays off this boot. */
				static uint8_t st_multi[32 * EMMC_SECTOR_SIZE] __attribute__((aligned(64)));
				static uint8_t st_single[32 * EMMC_SECTOR_SIZE] __attribute__((aligned(64)));
				uint32_t st_lba = (uint32_t)(op2_emmc.first_block + 2048);
				int st_rc = sdhc_read_multi_block(st_lba, st_multi, 32);
				int st_ok = (st_rc == 0);
				for (uint32_t k = 0; st_ok && k < 32; k++) {
					if (op2_emmc_read_retry(st_lba + k, st_single + k * EMMC_SECTOR_SIZE) != 0) {
						st_ok = 0;
					}
				}
				if (st_ok && memcmp(st_multi, st_single, sizeof(st_multi)) != 0) {
					st_ok = 0;
				}
				op2_emmc_multi_ok = st_ok;
				printf("OP2 eMMC: multi-block self-test %s (rc=%d)\n", st_ok ? "PASSED" : "FAILED", st_rc);
			}
			printf("OP2 eMMC: multi-block reads %s\n", op2_emmc_multi_ok ? "enabled" : "disabled");
		}
		if ((buf_flags(bp) & B_READ) && op2_emmc_dma_ok < 0 && op2_emmc_multi_ok > 0 &&
		    op2_bsd_root_mounted) {
			op2_emmc_dma_selftest();
		}
		if ((buf_flags(bp) & B_READ) && op2_emmc_dma_ok > 0 && chunk == EMMC_SECTOR_SIZE &&
		    (count - done_bytes) >= 2 * EMMC_SECTOR_SIZE) {
			uint32_t nblk = MIN((count - done_bytes) / EMMC_SECTOR_SIZE, OP2_DMA_MAX_SECTORS);
			int drc = sdhc_read_dma((uint32_t)lba, (uint8_t *)vaddr + done_bytes, nblk);
			if (drc == 0) {
				op2_emmc_read_blocks += nblk;
				op2_emmc_dma_cmds++;
				done_bytes += (nblk - 1) * EMMC_SECTOR_SIZE; /* loop adds the last one */
				buf_setresid(bp, count - (done_bytes + EMMC_SECTOR_SIZE));
				continue;
			}
			op2_emmc_dma_fails++;
			if (op2_emmc_dma_fails >= 8 && op2_emmc_dma_fails * 100 > op2_emmc_dma_cmds) {
				op2_emmc_dma_ok = 0;
				printf("OP2 eMMC: DMA reads DISABLED (%llu failures in %llu)\n",
				    (unsigned long long)op2_emmc_dma_fails, (unsigned long long)op2_emmc_dma_cmds);
			}
			/* fall through: the PIO paths below */
		}
		if ((buf_flags(bp) & B_READ) && op2_emmc_multi_ok > 0 &&
		    chunk == EMMC_SECTOR_SIZE &&
		    ((((uintptr_t)vaddr + done_bytes) & 3) == 0) &&
		    (count - done_bytes) >= 2 * EMMC_SECTOR_SIZE) {
			uint32_t nblk = (count - done_bytes) / EMMC_SECTOR_SIZE;
			if (nblk > 128) {
				nblk = 128;
			}
			int mrc = sdhc_read_multi_block((uint32_t)lba, (uint8_t *)vaddr + done_bytes, nblk);
			if (mrc == 0) {
				op2_emmc_read_blocks += nblk;
				op2_emmc_multi_cmds++;
				done_bytes += (nblk - 1) * EMMC_SECTOR_SIZE; /* loop adds the last one */
				buf_setresid(bp, count - (done_bytes + EMMC_SECTOR_SIZE));
				continue;
			}
			op2_emmc_multi_fails++;
			if (op2_emmc_multi_fails <= 4) {
				printf("OP2 eMMC: multi-block read failed rc=%d lba=%llu n=%u (fails=%llu), single-block fallback\n",
				    mrc, (unsigned long long)lba, nblk, (unsigned long long)op2_emmc_multi_fails);
			}
			if (op2_emmc_multi_fails >= 8 && op2_emmc_multi_fails * 100 > op2_emmc_multi_cmds) {
				op2_emmc_multi_ok = 0;
				printf("OP2 eMMC: multi-block reads DISABLED (too many failures)\n");
			}
			/* fall through: this sector via the proven single-block path */
		}
		if (buf_flags(bp) & B_READ) {
			uint8_t *dst = (chunk == EMMC_SECTOR_SIZE && (((uintptr_t)vaddr + done_bytes) & 3) == 0) ?
			    (uint8_t *)vaddr + done_bytes : op2_sector_buf;
			int rc = op2_emmc_read_retry((uint32_t)lba, dst);
			if (rc) {
				op2_emmc_fail_rd++;
				op2_emmc_fail_record('R', lba, rc, (uint64_t)buf_blkno(bp), count);
				if (op2_emmc_fail_rd <= 8) {
					printf("OP2 eMMC FAIL read: lba=%llu rc=%d blkno=%lld count=%u reads=%llu rd_fail=%llu\n",
					    (unsigned long long)lba, rc, (long long)buf_blkno(bp), count,
					    (unsigned long long)op2_emmc_read_blocks,
					    (unsigned long long)op2_emmc_fail_rd);
				}
				error = EIO;
				break;
			}
			if ((op2_emmc_read_blocks % 200000) == 0) {
				printf("OP2 eMMC: blocks read=%llu rd_fail=%llu wr_fail=%llu map_fail=%llu oob=%llu\n",
				    (unsigned long long)op2_emmc_read_blocks,
				    (unsigned long long)op2_emmc_fail_rd,
				    (unsigned long long)op2_emmc_fail_wr,
				    (unsigned long long)op2_emmc_fail_map,
				    (unsigned long long)op2_emmc_fail_oob);
			}
			if (dst == op2_sector_buf) {
				memcpy(vaddr + done_bytes, op2_sector_buf, chunk);
			}
		} else {
			if (chunk < EMMC_SECTOR_SIZE) {
				int rc = op2_emmc_read_retry((uint32_t)lba, op2_sector_buf);
				if (rc) {
					op2_emmc_fail_rd++;
					op2_emmc_fail_record('m', lba, rc, (uint64_t)buf_blkno(bp), count);
					if (op2_emmc_fail_rd <= 8) {
						printf("OP2 eMMC FAIL rmw-read: lba=%llu rc=%d rd_fail=%llu\n",
						    (unsigned long long)lba, rc,
						    (unsigned long long)op2_emmc_fail_rd);
					}
					error = EIO;
					break;
				}
				memcpy(op2_sector_buf, vaddr + done_bytes, chunk);
				error = op2_emmc_write_retry((uint32_t)lba, op2_sector_buf);
			} else {
				error = op2_emmc_write_retry((uint32_t)lba, (const uint8_t *)(vaddr + done_bytes));
			}
			if (error) {
				op2_emmc_fail_wr++;
				op2_emmc_fail_record('W', lba, error, (uint64_t)buf_blkno(bp), count);
				if (op2_emmc_fail_wr <= 8) {
					printf("OP2 eMMC FAIL write: lba=%llu rc=%d wr_fail=%llu\n",
					    (unsigned long long)lba, error,
					    (unsigned long long)op2_emmc_fail_wr);
				}
				error = EIO;
				break;
			}
			static uint64_t op2_emmc_write_blocks = 0;
			op2_emmc_write_blocks++;
			if (op2_emmc_write_blocks == 1 || (op2_emmc_write_blocks % 50000) == 0) {
				printf("OP2 eMMC: blocks written=%llu (last LBA=%llu)\n",
				    (unsigned long long)op2_emmc_write_blocks, (unsigned long long)lba);
			}
		}
		buf_setresid(bp, count - (done_bytes + chunk));
	}
	if (op2_emmc_lock) lck_mtx_unlock(op2_emmc_lock);
	buf_unmap(bp);

done:
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int op2_emmc_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int flag,
    __unused struct proc *p, int is_char)
{
	uint32_t *f = (uint32_t *)(void *)data;
	uint64_t *o = (uint64_t *)(void *)data;

	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*f = op2_emmc.secsize;
		return 0;
	case DKIOCSETBLOCKSIZE:
		if (is_char) return ENODEV;
		if (*f != EMMC_SECTOR_SIZE) return EINVAL;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*f = EMMC_SECTOR_SIZE;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*o = op2_emmc.nblocks;
		return 0;
	case DKIOCISWRITABLE:
		*f = op2_emmc_writable ? 1 : 0;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*o = 2048; /* 1 MB */
		return 0;
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*o = op2_emmc_writable ? 2048 : 0;
		return 0;
	case DKIOCGETMAXSEGMENTCOUNTREAD:
	case DKIOCGETMAXSEGMENTCOUNTWRITE:
		*o = 1;
		return 0;
	default:
		return ENOTTY;
	}
}

static int op2_emmc_bioctl(dev_t dev, u_long cmd, caddr_t data, int flag, struct proc *p)
{
	return op2_emmc_ioctl(dev, cmd, data, flag, p, 0);
}

static int op2_emmc_cioctl(dev_t dev, u_long cmd, caddr_t data, int flag, struct proc *p)
{
	return op2_emmc_ioctl(dev, cmd, data, flag, p, 1);
}

static int op2_emmc_psize(__unused dev_t dev)
{
	return op2_emmc.ready ? (int)MIN(op2_emmc.nblocks, INT_MAX) : -1;
}

static int op2_emmc_read(dev_t dev, struct uio *uio, __unused int ioflag)
{
	return physio(op2_emmc_strategy, NULL, dev, B_READ, minphys, uio, (int)op2_emmc.secsize);
}

static int op2_emmc_write(dev_t dev, struct uio *uio, __unused int ioflag)
{
	if (!op2_emmc_writable) {
		return EROFS;
	}
	return physio(op2_emmc_strategy, NULL, dev, B_WRITE, minphys, uio, (int)op2_emmc.secsize);
}

static struct bdevsw op2_emmc_bdevsw = {
	.d_open     = op2_emmc_open,
	.d_close    = op2_emmc_close,
	.d_strategy = op2_emmc_strategy,
	.d_ioctl    = op2_emmc_bioctl,
	.d_dump     = eno_dump,
	.d_psize    = op2_emmc_psize,
	.d_type     = D_DISK,
};

static struct cdevsw op2_emmc_cdevsw = {
	.d_open       = op2_emmc_open,
	.d_close      = op2_emmc_close,
	.d_read       = op2_emmc_read,
	.d_write      = op2_emmc_write,
	.d_ioctl      = op2_emmc_cioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

static int op2_emmc_init(void)
{
	char want[64] = "userdata";
	PE_parse_boot_argn("emmcroot", want, sizeof(want));

	int rw = 0;
	PE_parse_boot_argn("emmcrw", &rw, sizeof(rw));
	if (rw != 0) {
		op2_emmc_writable = 1;
		printf("OP2 eMMC: write support ENABLED for partition \"%s\"\n", want);
	} else {
		/*
		 * Read-only unless asked otherwise. The comment at the top of the
		 * file always promised this, but `int rw = 1` defaulted it on:
		 * every bring-up boot could have written to whatever partition
		 * `emmcroot` named. Boot with emmcrw=1 when writes are intended.
		 */
		printf("OP2 eMMC: read-only mode (pass emmcrw=1 to allow writes)\n");
	}

	printf("OP2 eMMC: mapping SDHCI regs at 0x%lx\n", (unsigned long)SDHC_REG_BASE);
	op2_emmc.regs = ml_io_map(SDHC_REG_BASE, 0x200);
	printf("OP2 eMMC:   -> 0x%lx\n", (unsigned long)op2_emmc.regs);
	printf("OP2 eMMC: mapping core regs at 0x%lx\n", (unsigned long)SDHC_CORE_BASE);
	op2_emmc.core_regs = ml_io_map(SDHC_CORE_BASE, 0x800);
	printf("OP2 eMMC:   -> 0x%lx\n", (unsigned long)op2_emmc.core_regs);
	op2_emmc.secsize = EMMC_SECTOR_SIZE;

	if (!op2_emmc.regs || !op2_emmc.core_regs) {
		printf("OP2 eMMC: failed to map MMIO registers\n");
		return ENXIO;
	}

	printf("OP2 eMMC: PRESENT_STATE=0x%08x CLOCK_CONTROL=0x%04x HOST_CONTROL=0x%02x VERSION=0x%04x\n",
	       sdhc_rd32(SDHCI_PRESENT_STATE), sdhc_rd16(SDHCI_CLOCK_CONTROL),
	       sdhc_rd8(SDHCI_HOST_CONTROL), sdhc_rd16(SDHCI_HOST_VERSION));
	printf("OP2 eMMC: POWER_CONTROL=0x%02x TIMEOUT_CONTROL=0x%02x\n",
	       sdhc_rd8(SDHCI_POWER_CONTROL), sdhc_rd8(SDHCI_TIMEOUT_CONTROL));
	printf("OP2 eMMC: core HC_MODE=0x%08x VENDOR_SPEC=0x%08x VER=0x%08x PWRCTL ctl=0x%08x st=0x%08x\n",
	       sdhc_core_rd32(CORE_HC_MODE), sdhc_core_rd32(CORE_VENDOR_SPEC),
	       sdhc_core_rd32(CORE_MCI_VERSION),
	       sdhc_core_rd32(CORE_PWRCTL_CTL), sdhc_core_rd32(CORE_PWRCTL_STATUS));
	/*
	 * Capabilities decides what the data path is allowed to do: bit 18 is
	 * 8-bit width support, bits 22-21 the max block length, bits 15-8 the
	 * base clock, bits 5-0 the timeout clock. VERSION above reads 0x2e02,
	 * i.e. SDHCI 2.00, where Host Control 1 bit 4 (8-bit) is reserved --
	 * so whether 8-bit works here has to be read, not assumed.
	 */
	printf("OP2 eMMC: CAPABILITIES=0x%08x CAP1=0x%08x (8bit=%u maxblk=%u base=%uMHz)\n",
	       sdhc_rd32(SDHCI_CAPABILITIES), sdhc_rd32(SDHCI_CAPABILITIES_1),
	       (sdhc_rd32(SDHCI_CAPABILITIES) >> 18) & 1,
	       (sdhc_rd32(SDHCI_CAPABILITIES) >> 16) & 3,
	       (sdhc_rd32(SDHCI_CAPABILITIES) >> 8) & 0xFF);

	if (!op2_emmc_grp) {
		op2_emmc_grp = lck_grp_alloc_init("op2_emmc", LCK_GRP_ATTR_NULL);
		if (op2_emmc_grp) {
			op2_emmc_lock = lck_mtx_alloc_init(op2_emmc_grp, LCK_ATTR_NULL);
		}
	}

	if (op2_emmc_lock) lck_mtx_lock(op2_emmc_lock);
	printf("OP2 eMMC: probing card state (CMD13)\n");
	int error = sdhc_init_card();
	printf("OP2 eMMC: sdhc_init_card -> %d\n", error);
	if (error == 0) {
		printf("OP2 eMMC: scanning GPT for \"%s\"\n", want);
		error = op2_emmc_find_partition(want);
		printf("OP2 eMMC: find_partition -> %d\n", error);
	}
	if (op2_emmc_lock) lck_mtx_unlock(op2_emmc_lock);
	if (error) {
		return error;
	}

	op2_emmc.bmajor = bdevsw_add(-1, &op2_emmc_bdevsw);
	if (op2_emmc.bmajor < 0) {
		printf("OP2 eMMC: bdevsw_add failed\n");
		return ENXIO;
	}
	op2_emmc.cmajor = cdevsw_add_with_bdev(-1, &op2_emmc_cdevsw, op2_emmc.bmajor);
	if (op2_emmc.cmajor < 0) {
		printf("OP2 eMMC: cdevsw_add failed\n");
		bdevsw_remove(op2_emmc.bmajor, &op2_emmc_bdevsw);
		return ENXIO;
	}

	op2_emmc.bdev = makedev(op2_emmc.bmajor, 0);
	devfs_make_node(op2_emmc.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "emmcroot0");
	devfs_make_node(makedev(op2_emmc.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "remmcroot0");

	/* Standard Darwin/iOS disk aliases for fsck and launchd root checks */
	devfs_make_node(op2_emmc.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "disk0");
	devfs_make_node(makedev(op2_emmc.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rdisk0");
	devfs_make_node(op2_emmc.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "disk0s1");
	devfs_make_node(makedev(op2_emmc.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rdisk0s1");
	devfs_make_node(op2_emmc.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "disk0s2");
	devfs_make_node(makedev(op2_emmc.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rdisk0s2");
	devfs_make_node(op2_emmc.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "disk0s1s1");
	devfs_make_node(makedev(op2_emmc.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rdisk0s1s1");

	op2_emmc.ready = true;
	printf("OP2 eMMC: registered /dev/emmcroot0 (bmajor=%d, cmajor=%d) for \"%s\" (%llu blocks)\n",
	       op2_emmc.bmajor, op2_emmc.cmajor, want, op2_emmc.nblocks);
	return 0;
}

int op2_emmc_rootdev(dev_t *dev)
{
	int error = 0;
	if (!op2_emmc.ready) {
		error = op2_emmc_init();
	}
	if (!error) {
		*dev = op2_emmc.bdev;
	}
	return error;
}

#endif /* ARM64_BOARD_CONFIG_MSM8994 || ARM64_BOARD_CONFIG_MSM8916 */
