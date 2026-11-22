/*
 * Copyright (c) 2026. Port for vivo Y21L (Qualcomm Snapdragon 410 / MSM8916).
 */

#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8916)
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include "VivoInterruptController.h"

#define super IOInterruptController

OSDefineMetaClassAndStructors(VivoInterruptController, IOInterruptController);

bool
VivoInterruptController::init(void)
{
	if (!super::init()) {
		return false;
	}

	numVectors = 1024;
	vm_size_t sz = numVectors * sizeof(IOInterruptVector);
	vectors = (IOInterruptVector *)IOMalloc(sz);
	if (!vectors) {
		return false;
	}
	bzero(vectors, sz);

	for (int i = 0; i < numVectors; i++) {
		vectors[i].interruptLock = IOLockAlloc();
		if (!vectors[i].interruptLock) {
			return false;
		}
	}

	return true;
}

bool
VivoInterruptController::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}

	IOLog("VivoInterruptController: registering interrupt controller services\n");

	IOPlatformExpert *plat = getPlatform();
	if (plat) {
		if (gPlatformInterruptControllerName) {
			plat->registerInterruptController(gPlatformInterruptControllerName, this);
		}
		if (gIODTDefaultInterruptController) {
			plat->registerInterruptController(const_cast<OSSymbol *>(gIODTDefaultInterruptController), this);
		}
		const OSSymbol *gicSym = OSSymbol::withCString("gic");
		if (gicSym) {
			plat->registerInterruptController(const_cast<OSSymbol *>(gicSym), this);
			gicSym->release();
		}
		const OSSymbol *op2Sym = OSSymbol::withCString("VivoInterruptController");
		if (op2Sym) {
			plat->registerInterruptController(const_cast<OSSymbol *>(op2Sym), this);
			op2Sym->release();
		}
		const OSSymbol *vivoSym = OSSymbol::withCString("vivo-gic");
		if (vivoSym) {
			plat->registerInterruptController(const_cast<OSSymbol *>(vivoSym), this);
			vivoSym->release();
		}
	} else {
		IOLog("VivoInterruptController: ERROR getPlatform() is NULL!\n");
		return false;
	}

	/*
	 * SGIs (interrupt IDs 0-15) are the only way one core can wake another
	 * here, and GICv2 resets ISENABLER0 to zero -- every SGI disabled.
	 * OP2CPU::signalCPU() pokes GICD_SGIR with SGI 1 for the scheduler's
	 * cross-CPU wakeups, so if nothing ever enables SGI 1 that write lands
	 * on a disabled line and is dropped without an error. The visible
	 * symptom is a thread that has been handed a Mach message but never
	 * becomes runnable, i.e. exactly the launchd/xpcproxy stall: the
	 * message is delivered straight to the waiting thread (so the port
	 * queue reads empty) but the wakeup IPI goes nowhere.
	 *
	 * Print the reset state and then enable all 16 SGIs. The LK bootloader
	 * may have left some enabled, so the "before" value says whether this
	 * was already handled elsewhere.
	 */
	if (msm8916_gic_dist_base != 0) {
		volatile uint32_t *isen =
		    (volatile uint32_t *)(msm8916_gic_dist_base + 0x0100);
		uint32_t before = isen[0];

		isen[0] = 0x0000FFFFU;
		__asm__ volatile("dmb sy" ::: "memory");
		IOLog("VivoInterruptController: ISENABLER0 before=0x%08x after=0x%08x\n",
		    before, isen[0]);
	}

	registerService();
	return true;
}

IOReturn
VivoInterruptController::getInterruptType(IOService *nub, int source, int *interruptType)
{
	if (!interruptType) {
		return kIOReturnBadArgument;
	}
	*interruptType = kIOInterruptTypeLevel;
	return kIOReturnSuccess;
}

void
VivoInterruptController::initVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector)
{
	disableVectorHard(vectorNumber, vector);
}

void
VivoInterruptController::enableVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector)
{
	if (msm8916_gic_dist_base != 0 && vectorNumber < 1020) {
		volatile uint32_t *isenabler = (volatile uint32_t *)(msm8916_gic_dist_base + 0x0100);
		isenabler[vectorNumber / 32] = (1U << (vectorNumber % 32));
	}
}

void
VivoInterruptController::disableVectorHard(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector)
{
	if (msm8916_gic_dist_base != 0 && vectorNumber < 1020) {
		volatile uint32_t *icenabler = (volatile uint32_t *)(msm8916_gic_dist_base + 0x0180);
		icenabler[vectorNumber / 32] = (1U << (vectorNumber % 32));
	}
}

IOReturn
VivoInterruptController::handleInterrupt(void *refCon, IOService *nub, int source)
{
	if (source < 0 || source >= numVectors) {
		return kIOReturnBadArgument;
	}

	IOInterruptVector *vector = &vectors[source];
	if (!vector->interruptRegistered) {
		return kIOReturnInvalid;
	}

	vector->interruptActive = 1;
	if (!vector->interruptDisabledSoft) {
		vector->handler(vector->target, vector->refCon, vector->nub, vector->source);
	} else {
		vector->interruptDisabledHard = 1;
		disableVectorHard(source, vector);
	}
	vector->interruptActive = 0;

	return kIOReturnSuccess;
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
