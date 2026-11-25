/*
 * OP2KeyStore.cpp - Built-in AppleKeyStore for OnePlus 2
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSString.h>
#include <sys/proc.h>

/* libaks selectors (AppleKeyStore.framework). */
enum {
	kAKSOpen              = 0,
	kAKSCreateBag         = 2,
	kAKSSaveBag           = 3,
	kAKSUnloadBag         = 4,
	kAKSSetSystem         = 5,
	kAKSLoadBag           = 6,
	kAKSGetLockState      = 7,
	kAKSUnlockDevice      = 9,
	kAKSWrapKey           = 10,
	kAKSUnwrapKey         = 11,
	kAKSUnlockBag         = 12,
	kAKSLockBag           = 13,
	kAKSGetSystem         = 14,
	kAKSGetDeviceState    = 17,
	kAKSAssertHold        = 26,
	kAKSAssertDrop        = 27,
	kAKSUnloadSessionBags = 55,
	kAKSNotifyStateSet    = 102,
};

#define OP2_AKS_SYSTEM_HANDLE 0
/*
 * keybag_state bitmask (libaks):
 *   keybag_state_unlocked       = 0,
 *   keybag_state_locked         = 1 << 0 (0x1),
 *   keybag_state_no_pin         = 1 << 1 (0x2),
 *   keybag_state_been_unlocked  = 1 << 2 (0x4)
 * Setting 0x6 indicates no PIN/passcode configured and unlocked since boot.
 */
#define OP2_AKS_LOCK_STATE    0x6

class AppleKeyStore : public IOService {
	OSDeclareDefaultStructors(AppleKeyStore);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleKeyStore, IOService);

bool
AppleKeyStore::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setProperty(kIOUserClientClassKey, "AppleKeyStoreUserClient");
	registerService();
	IOLog("OP2 AKS: AppleKeyStore registered (no passcode, unlocked)\n");
	return true;
}

class AppleKeyStoreUserClient : public IOUserClient {
	OSDeclareDefaultStructors(AppleKeyStoreUserClient);

public:
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleKeyStoreUserClient, IOUserClient);

IOReturn
AppleKeyStoreUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

static IOReturn
op2_aks_struct_out(IOExternalMethodArguments *args, const void *buf, uint32_t len)
{
	if (args->structureOutputDescriptor != NULL) {
		if (len > args->structureOutputDescriptor->getLength()) {
			return kIOReturnNoSpace;
		}
		args->structureOutputDescriptor->writeBytes(0, buf, len);
		args->structureOutputDescriptorSize = len;
		return kIOReturnSuccess;
	}
	if (args->structureOutput == NULL || len > args->structureOutputSize) {
		return kIOReturnNoSpace;
	}
	memcpy(args->structureOutput, buf, len);
	args->structureOutputSize = len;
	return kIOReturnSuccess;
}

static uint32_t
op2_aks_der_pair(uint8_t *p, const char *key, uint8_t value)
{
	uint32_t klen = (uint32_t)strlen(key);
	uint32_t n = 0;
	p[n++] = 0x30;
	p[n++] = (uint8_t)(2 + klen + 3);
	p[n++] = 0x0c;
	p[n++] = (uint8_t)klen;
	memcpy(p + n, key, klen);
	n += klen;
	p[n++] = 0x02;
	p[n++] = 0x01;
	p[n++] = value;
	return n;
}

static IOReturn
op2_aks_device_state(IOExternalMethodArguments *args)
{
	static const struct {
		const char *key;
		uint8_t value;
	} fields[] = {
		{ "ss", OP2_AKS_LOCK_STATE }, { "sls", 0 }, { "sb", 0 }, { "sfa", 0 },
		{ "sgs", 0 }, { "sas", 0 }, { "sgpe", 0 }, { "srcd", 0 },
	};
	uint8_t buf[128];
	uint32_t n = 2;
	for (unsigned int i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		n += op2_aks_der_pair(buf + n, fields[i].key, fields[i].value);
	}
	/*
	 * DER dictionary, outer tag 0x31 (SET), entries SEQUENCE { UTF8String,
	 * INTEGER }. The tag is unverified against a real reference blob.
	 *
	 * B182 suspected this tag was why SpringBoard re-asked for the device
	 * state thousands of times, and B185 tested 0x30 against the original
	 * 0x31. The rate did not move at all -- it is exactly 50/s (one call
	 * every 20 ms) with either tag. That cadence is a polling timer, not a
	 * retry after a rejected parse, so the tag was never the cause and the
	 * original value is restored rather than left changed on a hunch.
	 * Whoever next has a real reference blob should still check it.
	 */
	buf[0] = 0x31;
	buf[1] = (uint8_t)(n - 2);
	return op2_aks_struct_out(args, buf, n);
}

static uint32_t
op2_aks_struct_out_size(IOExternalMethodArguments *args)
{
	return args->structureOutputDescriptor != NULL ?
	       (uint32_t)args->structureOutputDescriptor->getLength() : args->structureOutputSize;
}

IOReturn
AppleKeyStoreUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	IOReturn ret = kIOReturnSuccess;
	uint32_t in_scalars = args->scalarInputCount;
	uint32_t in_struct = args->structureInputDescriptor != NULL ?
	    (uint32_t)args->structureInputDescriptor->getLength() : args->structureInputSize;
	uint32_t out_scalars = args->scalarOutputCount;
	uint32_t out_struct = op2_aks_struct_out_size(args);
	uint64_t arg0 = in_scalars > 0 ? args->scalarInput[0] : 0;

	switch (selector) {
	case kAKSOpen:
	case kAKSUnloadBag:
	case kAKSSetSystem:
	case kAKSUnlockDevice:
	case kAKSUnlockBag:
	case kAKSLockBag:
	case kAKSAssertHold:
	case kAKSAssertDrop:
	case kAKSUnloadSessionBags:
	case kAKSNotifyStateSet:
		args->scalarOutputCount = 0;
		break;
	case kAKSGetSystem:
		if (out_scalars < 1) {
			ret = kIOReturnBadArgument;
			break;
		}
		args->scalarOutput[0] = OP2_AKS_SYSTEM_HANDLE;
		args->scalarOutputCount = 1;
		break;
	case kAKSGetLockState:
		if (out_scalars < 1) {
			ret = kIOReturnBadArgument;
			break;
		}
		args->scalarOutput[0] = OP2_AKS_LOCK_STATE;
		args->scalarOutputCount = 1;
		break;
	case kAKSGetDeviceState:
	case 35: /* kAKSGetExtendedDeviceState */
		args->scalarOutputCount = 0;
		ret = op2_aks_device_state(args);
		break;
	case 34:
		if (out_scalars >= 1) {
			args->scalarOutput[0] = 0;
			args->scalarOutputCount = 1;
		} else {
			args->scalarOutputCount = 0;
		}
		break;
	case 97:
		args->scalarOutputCount = 0;
		break;
	default:
		args->scalarOutputCount = 0;
		ret = kIOReturnSuccess;
		break;
	}

	/*
	 * Log throttling, PER SELECTOR.
	 *
	 * Throttling only kAKSGetDeviceState was not enough: once that went
	 * quiet, selectors 8, 26 and 27 took over and emitted ~1100 lines each
	 * in a 60 s window. That is what shrank the replayed ramoops window
	 * from ~260 s (B185) down to 60 s (B187) and hid every other
	 * diagnostic. Throttle by selector number so whichever one is hot
	 * stays bounded. First 3 and every 500th keeps the rate readable.
	 */
	{
		static uint32_t sSelCount[256];
		char name[32] = {0};
		uint32_t idx = (selector < 256) ? selector : 255;

		proc_selfname(name, sizeof(name));
		sSelCount[idx]++;
		if (sSelCount[idx] <= 3 || (sSelCount[idx] % 500) == 0) {
			IOLog("OP2 AKS: %s sel %u #%u arg0 %llu in %u/%u out %u/%u -> 0x%x\n",
			    name, selector, sSelCount[idx], arg0, in_scalars, in_struct,
			    out_scalars, out_struct, ret);
		}
	}
	return ret;
}
#endif /* MSM8994 || MSM8916 */
