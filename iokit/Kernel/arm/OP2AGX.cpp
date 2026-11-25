/*
 * OP2AGX.cpp - stub AGXAccelerator service for MSM8916 (vivo Y21L).
 *
 * Why this exists
 * ---------------
 * The Metal driver for the A8 identity is AGXMetalA8, and its binary is inside
 * the dyld shared cache rather than on disk. Its C strings name the entire
 * kernel contract:
 *
 *     acceleratorPort
 *     IOConnectCallStructMethod method:%u for:%s
 *     getDriverInfo
 *     *** Could not query driver information from the KMD
 *
 * so it opens a user client on a service, calls struct method `getDriverInfo`,
 * and gives up with that message if the call fails. Nothing in our kernel
 * publishes anything that matches, which is one of the reasons CoreAnimation
 * falls back to software rendering and the render server refuses to composite.
 *
 * This service publishes the name and answers every struct method with success
 * and zeroed data. It is deliberately NOT a GPU driver: its job is to make the
 * driver keep talking, because the driver names the method and selector that
 * failed, so each round trip is a measurement of what the next stub must do.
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

OSDefineMetaClassAndStructors(OP2AGXAccelerator, IOService);

bool
OP2AGXAccelerator::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}

	/*
	 * IOServiceMatching("AGXAccelerator") compares against the service's
	 * own properties, and registerService() publishes the C++ class name as
	 * IOClass -- which is OP2AGXAccelerator, not what the driver asks for.
	 * Overriding IOClass is what makes the lookup succeed.
	 */
	setProperty("IOClass", "AGXAccelerator");
	setProperty("IOMatchCategory", "AGXAccelerator");
	setProperty(kIOUserClientClassKey, "OP2AGXUserClient");
	registerService();
	IOLog("OP2 AGX: AGXAccelerator published (stub, no hardware)\n");
	return true;
}

class OP2AGXUserClient : public IOUserClient {
	OSDeclareDefaultStructors(OP2AGXUserClient);

public:
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(OP2AGXUserClient, IOUserClient);

IOReturn
OP2AGXUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

/* One line per selector the first time it is used, plus a count thereafter. */
static uint64_t op2_agx_seen;
static uint32_t op2_agx_calls;

IOReturn
OP2AGXUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	op2_agx_calls++;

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

	return kIOReturnSuccess;
}

#endif /* ARM64_BOARD_CONFIG_MSM8916 */
