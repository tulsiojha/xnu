/*
 * OP2AGX.h - the user client behind the AGX accelerator stub (MSM8916).
 *
 * There is exactly one accelerator class in this kernel and it lives in
 * OP2Framebuffer.cpp (IOAcceleratorES -> AGXAccelerator). This file used to
 * define a second one, which would have registered the same metaclass name
 * twice; it no longer does. What it provides is the user client that
 * AGXAccelerator::newUserClient returns instead of kIOReturnNotReady.
 *
 * Why a user client at all: Metal's plugin (AGXMetalA8, in the dyld shared
 * cache) does not touch hardware directly. It opens a user client on the
 * accelerator and calls IOConnectCallStructMethod; the first thing it asks
 * for is selector 11, a 456-byte getDriverInfo reply, and it gives up with
 * "*** Could not query driver information from the KMD" if that fails.
 * Answering it is how the KMD contract gets measured.
 */
#ifndef _OP2AGX_H_
#define _OP2AGX_H_

#include <IOKit/IOUserClient.h>

class OP2AGXUserClient : public IOUserClient {
	OSDeclareDefaultStructors(OP2AGXUserClient);

public:
	bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
	    OSDictionary *properties) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
};

/*
 * Creates, initialises, attaches and starts a client on provider.
 * Returns NULL on any failure, so the caller can keep returning
 * kIOReturnNotReady and the old behaviour is preserved on failure.
 */
OP2AGXUserClient *op2_agx_user_client(IOService *provider, task_t owningTask,
    void *securityToken, UInt32 type, OSDictionary *properties);

#endif /* _OP2AGX_H_ */
