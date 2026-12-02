/*
 * Minimal device-tree platform expert for vivo Y21L (MSM8916).
 * Uses XNU's normal platform, power-domain and nub initialization.
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8916)
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <pexpert/pexpert.h>
#include <libkern/crypto/sha1.h>
#include <uuid/uuid.h>
#include "VivoInterruptController.h"
#include "OP2AGX.h"
#include "OP2GPU8916.h"
extern "C" {
#include <prng/random.h>
void ml_init_max_cpus(unsigned int max_cpus);
unsigned int ml_get_cpu_count(void);
void msm8994_panic_reset(void);
}

static int
op2_pe_halt_restart(unsigned int type)
{
	(void)type;
	msm8994_panic_reset();
	return 0;
}

class VivoPlatformExpert : public IODTPlatformExpert {
	OSDeclareDefaultStructors(VivoPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void processTopLevel(IORegistryEntry *root) APPLE_KEXT_OVERRIDE;
	const char *deleteList(void) APPLE_KEXT_OVERRIDE;
	const char *excludeList(void) APPLE_KEXT_OVERRIDE;
	bool getModelName(char *name, int maxLength) APPLE_KEXT_OVERRIDE;
	bool getMachineName(char *name, int maxLength) APPLE_KEXT_OVERRIDE;
	long getGMTTimeOfDay(void) APPLE_KEXT_OVERRIDE;
	void setGMTTimeOfDay(long secs) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(VivoPlatformExpert, IODTPlatformExpert);

static uint64_t sGMTBaseSec = 1794571200ULL; /* Nov 13, 2026 baseline epoch */
static uint64_t sBootMachTime = 0;

long
VivoPlatformExpert::getGMTTimeOfDay(void)
{
	if (sBootMachTime == 0) {
		sBootMachTime = mach_absolute_time();
	}
	uint64_t elapsed_ticks = mach_absolute_time() - sBootMachTime;
	uint64_t elapsed_sec = elapsed_ticks / 19200000ULL; /* MSM8916 19.2 MHz generic timer */
	return (long)(sGMTBaseSec + elapsed_sec);
}

void
VivoPlatformExpert::setGMTTimeOfDay(long secs)
{
	if (secs > 1500000000L) {
		if (sBootMachTime == 0) {
			sBootMachTime = mach_absolute_time();
		}
		uint64_t elapsed_ticks = mach_absolute_time() - sBootMachTime;
		uint64_t elapsed_sec = elapsed_ticks / 19200000ULL;
		sGMTBaseSec = (uint64_t)secs - elapsed_sec;
		IOLog("VIVO: setGMTTimeOfDay updated baseline epoch to %llu (target %ld)\n",
		    sGMTBaseSec, secs);
	}
}

/*
 * IOPlatformUUID. Stock XNU publishes it from registerNVRAMController; we have no NVRAM
 * controller, so it never appeared and gethostuuid() (no timeout) blocked forever. configd's
 * IPConfiguration plugin calls it while loading, which stalled every network plugin after it
 * (no IPMonitor, no KernelEventMonitor, no DNS, no routes). Name-based (v5) UUID from the ADT
 * serial-number, so it is stable across boots.
 */
static void
op2_publish_platform_uuid(IOService *provider)
{
	const char *serial = "VIVOY21LIOS12";
	OSData *sn = OSDynamicCast(OSData, provider->getProperty("serial-number"));
	if (sn != NULL && sn->getLength() > 1) {
		serial = (const char *)sn->getBytesNoCopy();
	}
	static const uint8_t space[16] = { 0x56, 0x49, 0x56, 0x4f, 0x2d, 0x69, 0x4f, 0x53,
	                                   0x2d, 0x75, 0x75, 0x69, 0x64, 0x2d, 0x76, 0x30 };
	SHA1_CTX ctx;
	uint8_t digest[SHA_DIGEST_LENGTH];
	SHA1Init(&ctx);
	SHA1Update(&ctx, space, sizeof(space));
	SHA1Update(&ctx, serial, strnlen(serial, 64));
	SHA1Final(digest, &ctx);
	digest[6] = (digest[6] & 0x0F) | 0x50;
	digest[8] = (digest[8] & 0x3F) | 0x80;
	uuid_string_t str;
	uuid_unparse_upper(digest, str);
	OSString *s = OSString::withCString(str);
	if (s != NULL) {
		IOService::getPlatform()->getProvider()->setProperty(kIOPlatformUUIDKey, s);
		IOService::getPlatform()->publishResource(kIOPlatformUUIDKey, s);
		s->release();
	}
	IOLog("VIVO: IOPlatformUUID %s (serial %s)\n", str, serial);
}

/*
 * The APPS watchdog.
 *
 * pe_identify_machine.c maps 0x00b017000 into op2_wdt_reg and then nothing in
 * this kernel ever touches it again -- it is neither fed nor disarmed. Two
 * boots in a row have now ended at t=351 s and t=335 s with no panic text on
 * the console, which is the signature of a watchdog bite rather than anything
 * this kernel decided to do: the hard cap was 600 s and the silence detector
 * 580 s, so neither had fired.
 *
 * The two known layouts for this block differ by a whole page of offsets, and
 * getting that wrong would mean writing 0 into a register that is not the
 * enable. So this reads both candidates first and only ever writes to a
 * register that already reads as ENABLED -- if nothing is armed, nothing is
 * written at all. Disarming is the default because nothing in this kernel
 * feeds the watchdog, so an armed one can only ever hurt: it ends a healthy
 * boot at a fixed offset from power-on. `op2_wdt=<nonzero>` skips it.
 *
 *   kpss (drivers/watchdog/qcom-wdt.c reg_offset_data_kpss)
 *     RST 0x04  EN 0x08  STS 0x0c  BARK 0x10  BITE 0x14
 *   apcs_tmr (reg_offset_data_apcs_tmr)
 *     RST 0x38  EN 0x40  STS 0x44  BARK 0x4c  BITE 0x5c
 */
extern "C" volatile uint32_t *op2_wdt_reg;

#define OP2_WDT_W(n) (op2_wdt_reg[(n) / 4])

static void
op2_wdt_probe(void)
{
	if (op2_wdt_reg == NULL) {
		IOLog("OP2 WDT: not mapped\n");
		return;
	}

	uint32_t kEn   = OP2_WDT_W(0x08);
	uint32_t kSts  = OP2_WDT_W(0x0c);
	uint32_t kBark = OP2_WDT_W(0x10);
	uint32_t kBite = OP2_WDT_W(0x14);
	uint32_t aEn   = OP2_WDT_W(0x40);
	uint32_t aBite = OP2_WDT_W(0x5c);

	IOLog("OP2 WDT: kpss en=0x%08x sts=0x%08x bark=%u bite=%u | "
	    "apcs en=0x%08x bite=%u\n", kEn, kSts, kBark, kBite, aEn, aBite);

	uint32_t skip = 0;
	PE_parse_boot_argn("op2_wdt", &skip, sizeof(skip));
	if (skip != 0) {
		IOLog("OP2 WDT: op2_wdt=%u, leaving the watchdog as found\n", skip);
		return;
	}

	if (kEn & 1U) {
		OP2_WDT_W(0x08) = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		IOLog("OP2 WDT: disarmed kpss WDT_EN (0x08), readback 0x%08x\n",
		    OP2_WDT_W(0x08));
	} else if (aEn & 1U) {
		OP2_WDT_W(0x40) = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		IOLog("OP2 WDT: disarmed apcs WDT_EN (0x40), readback 0x%08x\n",
		    OP2_WDT_W(0x40));
	} else {
		IOLog("OP2 WDT: neither enable reads armed; nothing written\n");
	}
}

bool
VivoPlatformExpert::start(IOService *provider)
{
	IOLog("VIVO: starting device-tree platform expert\n");
	op2_prng_bootstrap();
	op2_wdt_probe();
	unsigned int ncpus = ml_get_cpu_count();
	if (ncpus == 0) ncpus = 1;
	IOLog("VIVO: initializing max cpus to %u\n", ncpus);
	ml_init_max_cpus(ncpus);

	if (!IODTPlatformExpert::start(provider)) {
		IOLog("VIVO: IODTPlatformExpert::start failed\n");
		return false;
	}

	VivoInterruptController *intc = new VivoInterruptController;
	if (intc) {
		if (intc->init()) {
			intc->attach(this);
			intc->start(this);
		} else {
			intc->release();
		}
	}

	/*
	 * The AGX accelerator is NOT published from here any more.
	 *
	 * b483 published it from this file and recorded the publish line and
	 * zero selector calls: the driver never opened it. Two reasons, both
	 * now fixed where they belong --
	 *
	 *   1. IOKit matches by CLASS, not by property. IOServiceMatching(name)
	 *      builds IOProviderClass=name and matchInternal tests it with
	 *      metaCast(), so a class called OP2AGXAccelerator can never match
	 *      "AGXAccelerator" no matter what IOClass property it carries.
	 *   2. The AGXAccelerator that does match already exists in
	 *      OP2Framebuffer.cpp, attached to the framebuffer, and its
	 *      newUserClient returned kIOReturnNotReady on MSM8916.
	 *
	 * So the accelerator is published by OP2Framebuffer under metal=1, and
	 * its user client is OP2AGXUserClient. There is one accelerator class
	 * in this kernel, which also avoids registering a metaclass name twice.
	 */

	/*
	 * Adreno 306 stage A (docs/08-gpu-plan.md): power the GPU domain, turn its
	 * GCC clocks on, read the identification registers back. Off unless
	 * op2_gpu=1 -- it writes GCC, and GCC is where the display's clocks live,
	 * so it has no business running in a test that is about input.
	 */
	uint32_t gpuOn = 0;
	PE_parse_boot_argn("op2_gpu", &gpuOn, sizeof(gpuOn));
	if (gpuOn != 0) {
		OP2GPU8916 *gpu = new OP2GPU8916;
		if (gpu) {
			if (gpu->init()) {
				gpu->attach(this);
				gpu->start(this);
			} else {
				gpu->release();
			}
		}
	}

	PE_halt_restart = op2_pe_halt_restart;
	publishResource("IORTC", kOSBooleanTrue);
	op2_publish_platform_uuid(provider);
	registerService();
	IOLog("VIVO: platform expert registered successfully\n");
	return true;
}

const char *
VivoPlatformExpert::deleteList(void)
{
	return "()";
}

const char *
VivoPlatformExpert::excludeList(void)
{
	return "('chosen', 'defaults', 'cpus', 'options')";
}

void
VivoPlatformExpert::processTopLevel(IORegistryEntry *root)
{
	/*
	 * Stock IODTPlatformExpert requires an Apple NVRAM /options node.
	 * OP2 has no Apple NVRAM controller; publish real CPU and device nodes
	 * directly without failing. createNubs adds the topology's logical CPU/cluster IDs.
	 */
	IORegistryEntry *cpus = root->childFromPath("cpus", gIODTPlane);
	if (cpus != NULL) {
		createNubs(this, IODTFindMatchingEntries(cpus, kIODTExclusive, NULL));
		cpus->release();
	}
	createNubs(this, IODTFindMatchingEntries(root, kIODTExclusive, excludeList()));

	/*
	 * No AppleARMIO driver publishes the /arm-io children: do it here so
	 * built-in drivers (the display, AppleCLCD) can match them. The GIC is
	 * driven by the platform code and gets no nub. The nubs hang off this
	 * platform expert: IOPlatformDevice::compareName asks its provider.
	 */
	IORegistryEntry *armio = root->childFromPath("arm-io", gIODTPlane);
	if (armio != NULL) {
		createNubs(this, IODTFindMatchingEntries(armio, kIODTExclusive, "('gic')"));
		armio->release();
	}
}

bool
VivoPlatformExpert::getModelName(char *name, int maxLength)
{
	if (name == NULL || maxLength <= 0) {
		return false;
	}
	strlcpy(name, "iPhone7,1", (size_t)maxLength);
	return true;
}

bool
VivoPlatformExpert::getMachineName(char *name, int maxLength)
{
	if (name == NULL || maxLength <= 0) {
		return false;
	}
	strlcpy(name, "iPhone 6 Plus", (size_t)maxLength);
	return true;
}
#endif /* ARM64_BOARD_CONFIG_MSM8916 */
