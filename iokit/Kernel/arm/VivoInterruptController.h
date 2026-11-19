/*
 * Copyright (c) 2026. Port for vivo Y21L (Qualcomm Snapdragon 410 / MSM8916).
 */

#ifndef _IOKIT_VIVO_INTERRUPT_CONTROLLER_H
#define _IOKIT_VIVO_INTERRUPT_CONTROLLER_H

#include <IOKit/IOInterruptController.h>

class VivoInterruptController : public IOInterruptController {
	OSDeclareDefaultStructors(VivoInterruptController);

protected:
	int numVectors;

public:
	virtual bool init(void) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	virtual IOReturn getInterruptType(IOService *nub, int source, int *interruptType) APPLE_KEXT_OVERRIDE;

	virtual void initVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void enableVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void disableVectorHard(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;

	virtual IOReturn handleInterrupt(void *refCon, IOService *nub, int source) APPLE_KEXT_OVERRIDE;
};

#endif /* ! _IOKIT_VIVO_INTERRUPT_CONTROLLER_H */
