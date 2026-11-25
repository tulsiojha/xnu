/*
 * Built-in IOHIDEventService Digitizer for OnePlus 2 (MSM8994).
 *
 * backboardd's BKDigitizerArbiterAccess matches BKIOHIDService devices
 * claiming DeviceUsagePage = 13 (kHIDPage_Digitizer) and
 * DeviceUsage = 4 (kHIDUsage_Dig_TouchScreen), requiring Built-In == YES.
 *
 * This service publishes IOCFPlugInTypes pointing to
 * IOHIDFamily.kext/PlugIns/IOHIDLib.plugin (class IOHIDEventServiceClass).
 * IOHIDEventServiceClass maps an IOSharedDataQueue from this driver
 * via clientMemoryForType(0).
 *
 * Digitizer touch events are packaged as serialized IOHIDEvent packets
 * and enqueued into the IOSharedDataQueue, waking backboardd's event loop.
 */

#include <pexpert/arm64/board_config.h>

/*
 * MSM8916 is included because this driver needs no hardware at all: it
 * publishes a built-in HID digitizer service and injects events through an
 * IOSharedDataQueue, so it is a synthetic input source rather than a reader
 * for the Synaptics panel. That is exactly what this port needs -- SpringBoard
 * sits in its Mach run loop waiting for input before it will draw anything,
 * and the real touch controller is on a different I2C bus here (BLSP I2C5,
 * see the ADT). The OnePlus 2 port's M7 milestone ("OP2Buttons ... delivers
 * Home button events directly into SpringBoard's Mach runloop, waking the
 * Lock Screen") is reached the same way.
 */
#if defined(ARM64_BOARD_CONFIG_MSM8994) || defined(ARM64_BOARD_CONFIG_MSM8916)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOSharedDataQueue.h>
#include <IOKit/IODataQueueShared.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <mach/mach_time.h>

#pragma pack(push, 1)
/* IOHIDSystemQueueElement (IOHIDEventData.h, IOHIDFamily-1090/iOS 12) */
struct IOHIDPacketHeader {
	uint64_t timestamp;       /* mach_absolute_time() */
	uint64_t senderID;        /* sender ID */
	uint32_t options;         /* 0 */
	uint32_t attributeLength; /* 0 */
	uint32_t eventCount;      /* 1 (MUST be >= 1 for _IOHIDEventCreateWithBytes) */
};

/* IOHIDDigitizerEventData (IOHIDEventStructDefs.h) + IOHIDEvent::digitizerEvent
 * (IOHIDEvent.cpp): finger => transducerType 2, identity 2, orientation
 * quality w/ major/minor radius 5.0. transducerIndex is the stable path ID. */
struct IOHIDDigitizerRecord {
	uint32_t size;            /* 0x00: 0x68 (104 bytes) */
	uint32_t type;            /* 0x04: 0x0b (11, kIOHIDEventTypeDigitizer) */
	uint32_t options;         /* 0x08: absolute|range|touch */
	uint32_t depth;           /* 0x0c: 0 */
	int32_t  x;               /* 0x10: Fixed 16.16 (fraction of display) */
	int32_t  y;               /* 0x14: Fixed 16.16 */
	int32_t  z;               /* 0x18: 0 */
	uint32_t transducerIndex; /* 0x1c: stable path ID (1) */
	uint32_t transducerType;  /* 0x20: 2 = finger */
	uint32_t identity;        /* 0x24: 2 = finger */
	uint32_t eventMask;       /* 0x28: 0 */
	uint32_t childEventMask;  /* 0x2c: 0 */
	uint32_t buttonMask;      /* 0x30: 1 down / 0 up */
	int32_t  pressure;        /* 0x34: Fixed 16.16 tip pressure */
	int32_t  auxPressure;     /* 0x38: 0 */
	int32_t  twist;           /* 0x3c: 0 */
	uint32_t orientationType; /* 0x40: 2 = quality */
	int32_t  orientation[6];  /* 0x44: [3]=[4]=[5] = major/minor radius 5.0 */
	uint32_t generationCount; /* 0x5c: 0 */
	uint32_t willUpdateMask;  /* 0x60: 0 */
	uint32_t didUpdateMask;   /* 0x64: 0 */
};

/* Multitouch frame: collection parent + 1 transducer child (backboardd's
 * arbiter requires >= 1 child; lone transducer events are dropped).
 * Serialized as header(eventCount=2) + parent + child (IOHIDEvent.cpp). */
struct IOHIDDigitizerPacket {
	IOHIDPacketHeader    hdr;
	IOHIDDigitizerRecord parent;
	IOHIDDigitizerRecord child;
};

struct IOHIDKeyboardRecord {
	uint32_t size;            /* 0x00: 0x18 (24 bytes) */
	uint32_t type;            /* 0x04: 0x03 (kIOHIDEventTypeKeyboard) */
	uint32_t options;         /* 0x08: 0 */
	uint32_t depth;           /* 0x0c: 0 */
	uint16_t usagePage;       /* 0x10: 0x000c (Consumer) */
	uint16_t usage;           /* 0x12: 0x0040 (Menu / Home Button) */
	uint32_t down;            /* 0x14: 1 if pressed, 0 if released */
};

struct IOHIDKeyboardPacket {
	IOHIDPacketHeader   hdr;
	IOHIDKeyboardRecord rec;
};
#pragma pack(pop)
static_assert(sizeof(struct IOHIDPacketHeader) == 28, "IOHIDPacketHeader size mismatch");
static_assert(sizeof(struct IOHIDDigitizerRecord) == 104, "IOHIDDigitizerRecord size mismatch");
static_assert(sizeof(struct IOHIDDigitizerPacket) == 236, "IOHIDDigitizerPacket size mismatch");
static_assert(sizeof(struct IOHIDKeyboardRecord) == 24, "IOHIDKeyboardRecord size mismatch");
static_assert(sizeof(struct IOHIDKeyboardPacket) == 52, "IOHIDKeyboardPacket size mismatch");

#pragma pack(push, 1)
struct IOHIDElementStruct {
	uint32_t cookieMin;          /* 0x00 */
	uint32_t cookieMax;          /* 0x04 */
	uint32_t parentCookie;       /* 0x08 */
	uint32_t type;               /* 0x0c */
	uint32_t collectionType;     /* 0x10 */
	uint32_t flags;              /* 0x14 */
	uint32_t usagePage;          /* 0x18 */
	uint32_t usageMin;           /* 0x1c */
	uint32_t usageMax;           /* 0x20 */
	int32_t  min;                /* 0x24 */
	int32_t  max;                /* 0x28 */
	int32_t  scaledMin;          /* 0x2c */
	int32_t  scaledMax;          /* 0x30 */
	uint32_t size;               /* 0x34 */
	uint32_t reportSize;         /* 0x38 */
	uint32_t reportCount;        /* 0x3c */
	uint32_t reportID;           /* 0x40 */
	uint32_t unit;               /* 0x44 */
	uint32_t unitExponent;       /* 0x48 */
	uint32_t duplicateValueSize; /* 0x4c */
	uint32_t reserved[4];        /* 0x50..0x5f: pad to 96 bytes (0x60) */
};
#pragma pack(pop)
static_assert(sizeof(struct IOHIDElementStruct) == 96, "IOHIDElementStruct size mismatch");

extern "C" void proc_selfname(char * buf, int size);

class IOHIDDevice : public IOService {
	OSDeclareDefaultStructors(IOHIDDevice);
};

OSDefineMetaClassAndStructors(IOHIDDevice, IOService);

class IOHIDEventService : public IOHIDDevice {
	OSDeclareDefaultStructors(IOHIDEventService);
};

OSDefineMetaClassAndStructors(IOHIDEventService, IOHIDDevice);

class OP2Digitizer : public IOHIDEventService {
	OSDeclareDefaultStructors(OP2Digitizer);

private:
	IOSharedDataQueue  *fQueue;
	IOLock             *fLock;
	IOWorkLoop         *fWorkLoop;
	IOTimerEventSource *fTapTimer;
	uint32_t            fTapStep;
	uint64_t            fSenderID;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;

	IOSharedDataQueue *getQueue(void) const { return fQueue; }
	void postDigitizerEvent(uint32_t touchDown, uint32_t x_fp16, uint32_t y_fp16, uint32_t z_raw = 0, bool quiet = false);
	void postHomeButtonEvent(uint32_t down);
	void startTapSequence(uint32_t delayMs);
	static void tapTimerFired(OSObject *owner, IOTimerEventSource *sender);
};

OSDefineMetaClassAndStructors(OP2Digitizer, IOHIDEventService);

static OP2Digitizer *gOP2Digitizer = NULL;

class OP2DigitizerUserClient : public IOUserClient {
	OSDeclareDefaultStructors(OP2DigitizerUserClient);

private:
	OP2Digitizer *fOwner;
	task_t        fTask;

public:
	virtual bool initWithTask(task_t owningTask, void *securityToken, UInt32 type) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
	    IOExternalMethodDispatch *dispatch = 0, OSObject *target = 0,
	    void *reference = 0) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(OP2DigitizerUserClient, IOUserClient);

/* Separate Consumer/ConsumerControl button service (Home). backboardd
 * routes keyboard-typed records only from keyboard-typed services;
 * Menu packets posted on the digitizer queue never had UI effect
 * (46+ AUTOHOMEs and AT-Home all dead). Mirrors the proven ios-sweet
 * SweetHIDButtons split. */
class OP2Buttons : public IOHIDEventService {
	OSDeclareDefaultStructors(OP2Buttons);

private:
	IOSharedDataQueue  *fQueue;
	IOLock             *fLock;
	uint64_t            fSenderID;
	bool                fHasNotificationPort;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;

	IOSharedDataQueue *getQueue(void) const { return fQueue; }
	bool hasNotificationPort(void) const { return fHasNotificationPort; }
	void setHasNotificationPort(bool v) { fHasNotificationPort = v; }
	void key(uint32_t usage, uint32_t down);
};

OSDefineMetaClassAndStructors(OP2Buttons, IOHIDEventService);

static OP2Buttons *gOP2Buttons = NULL;

/*
 * Delivery telemetry.
 *
 * The whole input path hinges on one question we could not answer from a log:
 * did anything in userland actually MAP the shared queue, and is it draining?
 * "posted key" only proves we enqueued. If nobody maps the queue the events go
 * nowhere and SpringBoard keeps waiting -- and the 4 KB queue silently fills
 * after ~68 events, so "no queue full yet" is not evidence either way.
 *
 * These counters are printed from the digitizer's poll timer, i.e. late in the
 * boot, so they survive the ramoops ring wrapping past the early driver-start
 * lines.
 */
static uint32_t gOP2BtnMapCount = 0;   /* clientMemoryForType(0) calls */
static uint32_t gOP2DigMapCount = 0;
static uint64_t gOP2DigPostCount = 0;  /* records enqueued into the HID queue */
static uint64_t gOP2DigDropCount = 0;  /* enqueue failures (queue full) */
static uint64_t gOP2BtnEnq = 0;
static uint64_t gOP2BtnDrop = 0;

class OP2ButtonsUserClient : public IOUserClient {
	OSDeclareDefaultStructors(OP2ButtonsUserClient);

private:
	OP2Buttons *fOwner;
	task_t      fTask;

public:
	virtual bool initWithTask(task_t owningTask, void *securityToken, UInt32 type) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
	    IOExternalMethodDispatch *dispatch = 0, OSObject *target = 0,
	    void *reference = 0) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(OP2ButtonsUserClient, IOUserClient);

bool
OP2Digitizer::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) {
		return false;
	}

	fLock = IOLockAlloc();
	fQueue = IOSharedDataQueue::withCapacity(16384);
	if (!fLock || !fQueue) {
		IOLog("OP2 Digitizer: queue/lock allocation failed\n");
		return false;
	}

	/* Properties required by userland IOHIDEventSystem service matching */
	setProperty("HIDServiceSupport", kOSBooleanTrue);
	setProperty("QueueSize", 16384ULL, 32);

	/* Primary HID usage: Digitizer (13), TouchScreen (4) */
	setProperty("DeviceUsagePage", 13ULL, 32);
	setProperty("DeviceUsage", 4ULL, 32);
	setProperty("PrimaryUsagePage", 13ULL, 32);
	setProperty("PrimaryUsage", 4ULL, 32);
	setProperty("display-integrated", kOSBooleanTrue);

	/* DeviceUsagePairs array required by BKDigitizerArbiterAccess */
	OSArray *pairs = OSArray::withCapacity(1);
	if (pairs) {
		OSDictionary *pair = OSDictionary::withCapacity(2);
		if (pair) {
			OSNumber *numPage = OSNumber::withNumber(13ULL, 32);
			OSNumber *numUsage = OSNumber::withNumber(4ULL, 32);
			pair->setObject("DeviceUsagePage", numPage);
			pair->setObject("DeviceUsage", numUsage);
			OSSafeReleaseNULL(numPage);
			OSSafeReleaseNULL(numUsage);
			pairs->setObject(pair);
			pair->release();
		}
		setProperty("DeviceUsagePairs", pairs);
		pairs->release();
	}

	/* Flags required by backboardd -[BKIOHIDService isBuiltIn] and authentication */
	setProperty("Built-In", kOSBooleanTrue);
	setProperty("Authenticated", kOSBooleanTrue);
	setProperty("Transport", "Built-In");
	setProperty("Product", "OnePlus 2 Touchscreen");
	setProperty("Manufacturer", "Synaptics");
	setProperty("VendorID", 0x06cbULL, 32);
	setProperty("ProductID", 0x3320ULL, 32);

	/* Plugin type UUIDs pointing to stock IOHIDLib.plugin */
	OSDictionary *pluginTypes = OSDictionary::withCapacity(5);
	if (pluginTypes) {
		OSString *libPlugin = OSString::withCString("/System/Library/Extensions/IOHIDFamily.kext/PlugIns/IOHIDLib.plugin");
		pluginTypes->setObject("7DDEECA8-A7B4-11DA-8A0E-0014519758EF", libPlugin);
		pluginTypes->setObject("0516B563-B15B-11DA-96EB-0014519758EF", libPlugin);
		pluginTypes->setObject("0B842ADD-C395-4352-95F6-6585EB515623", libPlugin);
		pluginTypes->setObject("FA12FA38-6F1A-11D4-BA0C-0005028F18D5", libPlugin);
		pluginTypes->setObject("40A57A4E-26A0-11D8-9295-000A958A2C78", libPlugin);
		OSSafeReleaseNULL(libPlugin);
		setProperty("IOCFPlugInTypes", pluginTypes);
		pluginTypes->release();
	}

	setProperty(kIOUserClientClassKey, "OP2DigitizerUserClient");

	fSenderID = getRegistryEntryID();
	fTapStep = 0;

	/*
	 * First tap after 40 s, not 220 s.
	 *
	 * 220 s was tuned for the OnePlus 2, whose boot took 5-6 minutes; the
	 * point is to fire after backboardd has taken the display over so the
	 * Home pulse is not lost before there is a screen to light. On this
	 * port the hand-off completes around t=35 s (see the OP2 FB present
	 * lines), so 220 s would simply never happen inside a test cycle.
	 */
	fWorkLoop = IOWorkLoop::workLoop();
	if (fWorkLoop) {
		fTapTimer = IOTimerEventSource::timerEventSource(this, &OP2Digitizer::tapTimerFired);
		if (fTapTimer && fWorkLoop->addEventSource(fTapTimer) == kIOReturnSuccess) {
			fTapTimer->setTimeoutMS(40000);
		}
	}

	gOP2Digitizer = this;
	registerService();
	IOLog("OP2 Digitizer: started and registered as built-in digitizer service (senderID 0x%llx)\n", fSenderID);
	return true;
}

void
OP2Digitizer::stop(IOService *provider)
{
	gOP2Digitizer = NULL;
	if (fTapTimer) {
		fTapTimer->cancelTimeout();
		if (fWorkLoop) {
			fWorkLoop->removeEventSource(fTapTimer);
		}
		fTapTimer->release();
		fTapTimer = NULL;
	}
	if (fWorkLoop) {
		fWorkLoop->release();
		fWorkLoop = NULL;
	}
	IOHIDEventService::stop(provider);
}

void
OP2Digitizer::free(void)
{
	if (fQueue) {
		fQueue->release();
		fQueue = NULL;
	}
	if (fLock) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOService::free();
}

extern "C" void op2_digitizer_post(uint32_t touchDown, uint32_t x_fp16, uint32_t y_fp16, uint32_t z_raw);
extern "C" void op2_home_button_post(uint32_t down);
extern "C" void op2_home_button_post_path(uint32_t down, uint32_t path);

/*
 * Per-call override of the Home delivery path.
 *
 * postHomeButtonEvent() caches op2_homepath once and never revisits it, which
 * is fine for normal use but useless for diagnosis: from the outside we cannot
 * tell whether backboardd is reading OP2Buttons, the digitizer queue, or both,
 * and the symptom is identical (a press that does nothing). Letting one caller
 * force a path means a single boot can try all three.
 */
static uint32_t sHomePathOverride = 0;

extern "C" void
op2_home_button_post_path(uint32_t down, uint32_t path)
{
	uint32_t saved = sHomePathOverride;
	sHomePathOverride = path;
	op2_home_button_post(down);
	sHomePathOverride = saved;
}

extern "C" void
op2_home_button_post(uint32_t down)
{
	/*
	 * Exactly one delivery path. postHomeButtonEvent() already owns the
	 * op2_homepath selection and, in mode 1 (the default), posts through
	 * OP2Buttons and returns. Calling gOP2Buttons->key() again here posted
	 * every press TWICE, which iOS reads as a double-click Home -- the
	 * app-switcher gesture. B102 showed "posted key 0x40 DOWN" twice per
	 * pulse for exactly this reason.
	 */
	if (gOP2Digitizer != NULL) {
		gOP2Digitizer->postHomeButtonEvent(down);
	} else if (gOP2Buttons != NULL) {
		gOP2Buttons->key(0x0040, down);
	}
}

extern "C" void
op2_digitizer_post(uint32_t touchDown, uint32_t x_fp16, uint32_t y_fp16, uint32_t z_raw)
{
	if (gOP2Digitizer != NULL) {
		gOP2Digitizer->postDigitizerEvent(touchDown, x_fp16, y_fp16, z_raw, true);
	}
}

void
OP2Digitizer::postDigitizerEvent(uint32_t touchDown, uint32_t x_fp16, uint32_t y_fp16, uint32_t z_raw, bool quiet)
{
	if (!fQueue) return;

	IOHIDDigitizerPacket pkt;
	bzero(&pkt, sizeof(pkt));

	pkt.hdr.timestamp = mach_absolute_time();
	pkt.hdr.senderID = fSenderID;
	pkt.hdr.options = 0;
	pkt.hdr.attributeLength = 0;
	pkt.hdr.eventCount = 2; /* parent + 1 child */

	/* Parent: collection frame (centroid = finger pos). Not a transducer:
	 * absolute|collection only, no range/touch, cumulative child mask. */
	pkt.parent.size = sizeof(IOHIDDigitizerRecord);
	pkt.parent.type = 0x0b;
	pkt.parent.options = 0x00000003; /* absolute | collection */
	pkt.parent.depth = 0;
	pkt.parent.x = x_fp16;
	pkt.parent.y = y_fp16;
	/* Parent carries the frame's update mask too: ContainsUpdates is
	 * evaluated on the top-level event. No cancel bit (0x80) ever. */
	pkt.parent.eventMask = touchDown ? 0x07 : 0x03;
	pkt.parent.childEventMask = touchDown ? 0x07 : 0x03;

	/* Child: the finger transducer (depth 1). */
	pkt.child.size = sizeof(IOHIDDigitizerRecord);
	pkt.child.type = 0x0b; /* kIOHIDEventTypeDigitizer */
	/* absolute(0x1) | range(0x10000) | touch(0x20000); lift = absolute only */
	pkt.child.options = touchDown ? 0x00030001 : 0x00000001;
	pkt.child.depth = 1;
	pkt.child.x = x_fp16;
	pkt.child.y = y_fp16;
	pkt.child.z = 0;
	pkt.child.transducerIndex = 1;
	pkt.child.transducerType = 2; /* finger */
	pkt.child.identity = 2; /* finger */
	/* Update mask (IOHIDDigitizerEventMask): BKSHIDEventContainsUpdates
	 * gates the arbiter on this. DOWN/MOVE = range|touch|position;
	 * UP = range|touch cleared. Mask 0x00 = "nothing updated" = ignored. */
	pkt.child.eventMask = touchDown ? 0x07 : 0x03;
	pkt.child.childEventMask = 0;
	pkt.child.buttonMask = touchDown ? 1 : 0;
	if (touchDown) {
		pkt.child.pressure = (z_raw != 0) ? (int32_t)((z_raw * 65536U) / 255U) : 0x8000;
	} else {
		pkt.child.pressure = 0;
	}
	pkt.child.auxPressure = 0;
	pkt.child.twist = 0;
	pkt.child.orientationType = 2; /* quality */
	pkt.child.orientation[3] = 5 << 16;
	pkt.child.orientation[4] = 5 << 16;
	pkt.child.orientation[5] = 5 << 16;

	IOLockLock(fLock);
	bool ok = fQueue->enqueue(&pkt, sizeof(pkt));
	IOLockUnlock(fLock);

	if (ok) {
		gOP2DigPostCount++;
		if (!quiet) {
			IOLog("OP2 Digitizer: posted %s at (%d%%, %d%%) [sender 0x%llx]\n",
			    touchDown ? "TOUCH_DOWN" : "TOUCH_UP",
			    (x_fp16 * 100) >> 16, (y_fp16 * 100) >> 16, fSenderID);
		}
	} else {
		gOP2DigDropCount++;
		IOLog("OP2 Digitizer: queue full, event dropped\n");
	}
}

/*
 * Is anybody actually reading the queue?
 *
 * Everything so far only proves we enqueue: postDigitizerEvent succeeds, and
 * the sampler logs the finger bytes it decoded. It proves nothing about the
 * consumer, and "backboardd never calls GetElementCount/GetElements" (B247)
 * leaves open the possibility that nobody ever drains the queue at all.
 *
 * IOSharedDataQueue is shared memory, so the consumer's head offset is visible
 * to us through the same pages we enqueue into. head == 0 after thousands of
 * enqueues means nobody has ever taken a record; a moving head means the
 * consumer is reading and the problem is downstream of the queue.
 */
extern "C" void
op2_digitizer_queue_probe(void)
{
	static uint64_t sProbes = 0;

	++sProbes;

	if (gOP2Digitizer == NULL) {
		return;
	}

	IOSharedDataQueue *q = gOP2Digitizer->getQueue();
	if (q == NULL) {
		IOLog("OP2 Digitizer: QUEUE probe %llu: no queue\n",
		    (unsigned long long)sProbes);
		return;
	}

	IOMemoryDescriptor *md = q->getMemoryDescriptor();
	if (md == NULL) {
		IOLog("OP2 Digitizer: QUEUE probe %llu posts=%llu drops=%llu: "
		    "no memory descriptor\n",
		    (unsigned long long)sProbes,
		    (unsigned long long)gOP2DigPostCount,
		    (unsigned long long)gOP2DigDropCount);
		return;
	}

	/*
	 * This XNU has no IOMemoryDescriptor::getBytesNoCopy(), so map the
	 * queue into the kernel map once and cache it. The mapping is a second
	 * view of the same physical pages the consumer has mapped, which is
	 * the whole point: its head writes land here too.
	 */
	static IOMemoryMap *sMap = NULL;
	if (sMap == NULL) {
		sMap = md->map(kIOMapDefaultCache);
	}
	if (sMap == NULL) {
		IOLog("OP2 Digitizer: QUEUE probe %llu posts=%llu drops=%llu: "
		    "kernel map failed\n",
		    (unsigned long long)sProbes,
		    (unsigned long long)gOP2DigPostCount,
		    (unsigned long long)gOP2DigDropCount);
		return;
	}

	IODataQueueMemory *qm = (IODataQueueMemory *)sMap->getVirtualAddress();
	if (qm == NULL) {
		return;
	}

	IOLog("OP2 Digitizer: QUEUE probe %llu posts=%llu drops=%llu size=%u "
	    "head=%u tail=%u -> %s\n",
	    (unsigned long long)sProbes,
	    (unsigned long long)gOP2DigPostCount,
	    (unsigned long long)gOP2DigDropCount,
	    qm->queueSize, qm->head, qm->tail,
	    qm->head == 0 ? "nobody has ever consumed a record"
	                  : "consumer is reading the queue");
}

void
OP2Digitizer::postHomeButtonEvent(uint32_t down)
{
	/*
	 * Deliver each press ONCE. Posting on both OP2Buttons and the digitizer
	 * queue made backboardd see two presses -> iOS double-click Home ->
	 * app switcher. boot-arg op2_homepath: 1 = OP2Buttons (default),
	 * 2 = digitizer queue, 3 = both (old behaviour).
	 */
	static uint32_t sHomePath = 0;
	if (sHomePath == 0) {
		sHomePath = 1;   /* Mode 1: OP2Buttons (backboardd consumer control input stream) */
		PE_parse_boot_argn("op2_homepath", &sHomePath, sizeof(sHomePath));
	}
	/* A caller-supplied path wins for this one press (see
	 * op2_home_button_post_path); 0 means "use the boot-arg default". */
	uint32_t path = sHomePathOverride ? sHomePathOverride : sHomePath;
	IOLog("OP2 Home: post down=%u path=0x%x buttons=%p bqueue=%p dqueue=%p\n", down, path,
	    gOP2Buttons, gOP2Buttons ? gOP2Buttons->getQueue() : NULL, fQueue);
	if ((path & 1) && gOP2Buttons != NULL) {
		gOP2Buttons->key(0x0040, down);
		if (!(path & 2)) {
			return;
		}
	}
	/* Fallback / mode 2: digitizer queue */
	if (!fQueue) return;

	IOHIDKeyboardPacket pkt;
	bzero(&pkt, sizeof(pkt));

	pkt.hdr.timestamp = mach_absolute_time();
	pkt.hdr.senderID = fSenderID;
	pkt.hdr.options = 0;
	pkt.hdr.attributeLength = 0;
	pkt.hdr.eventCount = 1;

	pkt.rec.size = sizeof(IOHIDKeyboardRecord);
	pkt.rec.type = 0x03; /* kIOHIDEventTypeKeyboard */
	pkt.rec.options = 0;
	pkt.rec.depth = 0;
	pkt.rec.usagePage = 0x000c; /* kHIDPage_Consumer */
	pkt.rec.usage = 0x0040;     /* kHIDUsage_Csmr_Menu (Home Button) */
	pkt.rec.down = down ? 1 : 0;

	IOLockLock(fLock);
	bool ok = fQueue->enqueue(&pkt, sizeof(pkt));
	IOLockUnlock(fLock);

	if (ok) {
		IOLog("OP2 Digitizer: posted HOME_BUTTON_%s [sender 0x%llx]\n",
		    down ? "DOWN" : "UP", fSenderID);
	} else {
		IOLog("OP2 Digitizer: queue full, home button event dropped\n");
	}
}

/* External display synchronization getters from OP2Framebuffer */
extern "C" uint32_t op2_fb_get_last_shown(void);
extern "C" uint32_t op2_fb_get_last_nz(void);
extern "C" uint32_t op2_fb_get_last_content_w(void);
extern "C" uint32_t op2_fb_get_last_content_h(void);
extern "C" uint32_t op2_fb_get_last_width(void);
extern "C" bool op2_fb_is_power_off(void);
extern "C" void op2_fb_ascii_panel(const char *tag);
extern "C" uint32_t op2_fb_panel_mean(void);
extern "C" int op2_touch_probe(void);

static bool sHandsOnUnlocked = false;

/*
 * "Is the Lock Screen actually lit?"
 *
 * The OnePlus 2 port used a hardcoded `last_nz >= 500` here, and its lock
 * screen genuinely measures nz~618 on a black wallpaper
 * (docs/milestone-19-lockscreen-homescreen-verified.md:84).
 *
 * This port originally lowered that to 32 because B103 measured 456 "with the
 * display genuinely being drawn". **That reading was wrong.** B111/B112 showed
 * the frame is byte-identical across boots (same nz, same bbox), which no real
 * lock screen can be, and the exhaustive bbox scan put all of its content in
 * 194x237 at the centre of a 1242x2208 surface -- exactly the raw size of
 * apple_logo_alpha. So 456 is the ProgressUI boot splash, not the lock screen.
 *
 * That matters because 456 (splash) and 618 (real lock screen) overlap: no nz
 * threshold can separate them, and firing on the splash is actively harmful --
 * it stops the phase-0 Home pulse after a single attempt, so nothing ever
 * wakes the display. Hence the extent test in op2_lock_screen_lit() below.
 *
 * nz still earns its place as a cheap first check: a handful of stray pixels
 * should not count as content. op2_litnz overrides.
 */
#define OP2_LIT_NZ_DEFAULT 32

static uint32_t
op2_lit_nz_threshold(void)
{
	static uint32_t sThreshold = 0;
	if (sThreshold == 0) {
		sThreshold = OP2_LIT_NZ_DEFAULT;
		PE_parse_boot_argn("op2_litnz", &sThreshold, sizeof(sThreshold));
		if (sThreshold == 0) {
			sThreshold = OP2_LIT_NZ_DEFAULT;
		}
	}
	return sThreshold;
}

/*
 * Width of the content in the last presented frame, as a percentage of the
 * surface width. See the long note in OP2Framebuffer.cpp for why a pixel
 * count alone is not enough.
 *
 * Boot splash: 194 px wide in a 1242 px surface = 15.6%.
 * Lock screen: the clock and date span most of the width.
 *
 * Default 30% sits clear of the splash with room to spare, and any real
 * SpringBoard UI (lock screen, alert, home screen) clears it easily. Override
 * with op2_litw=<percent>; 0 disables the extent test entirely and restores
 * the old nz-only behaviour.
 */
#define OP2_LIT_W_DEFAULT 30

static uint32_t
op2_lit_w_threshold(void)
{
	static uint32_t sPercent = 0;
	if (sPercent == 0) {
		uint32_t v = OP2_LIT_W_DEFAULT;
		PE_parse_boot_argn("op2_litw", &v, sizeof(v));
		sPercent = v + 1;	/* +1 so a parsed 0 is distinguishable */
	}
	return sPercent - 1;
}

static bool
op2_lock_screen_lit(void)
{
	if (op2_fb_get_last_shown() < 2) {
		return false;
	}
	if (op2_fb_get_last_nz() < op2_lit_nz_threshold()) {
		return false;
	}
	uint32_t pct = op2_lit_w_threshold();
	if (pct == 0) {
		return true;		/* extent test disabled */
	}
	uint32_t sw = op2_fb_get_last_width();
	if (sw == 0) {
		return false;
	}
	/* content_w * 100 >= sw * pct, without overflowing 32 bits */
	uint64_t need = (uint64_t)sw * pct;
	return (uint64_t)op2_fb_get_last_content_w() * 100 >= need;
}

/* Unattended synthetic user: op2_tapms=N re-arms a periodic center-ish
 * tap every N ms after the one-shot setup sequence (default off = single
 * pass). Drives renders for crash reproduction with nobody watching. */
static uint32_t op2_autotap_ms = 0;
static int op2_autotap_parsed = 0;
static uint32_t op2_autoinput_mode = 1; /* boot-arg op2_autoinput */

/* Read by the F11 sampler, which now runs in every mode: the synthetic
 * centre tap it posts must not fight a mode that is already driving input. */
extern "C" uint32_t
op2_digitizer_autoinput_mode(void)
{
	return op2_autoinput_mode;
}
static uint32_t op2_autotap_count = 0;

/*
 * op2_autoinput=3: the iPhone X gesture test (rounds fable-33+, MobileGestalt HomeButtonType 2). Touch only -- never
 * the Home key, which a phone without one should not see. 120 s after the first tick (SpringBoard up), then a
 * ~70 s cycle forever: unlock swipe, Home swipe, Control Center from the top-right, dismiss, app-switcher
 * swipe-and-hold, Home. Each gesture is logged as "OP2 Digitizer: G3 ..." so the backboardd frame captures
 * (every 40 s) can be read against it.
 */
struct op2_g3_gesture {
	const char *name;
	uint16_t x0, y0, x1, y1;   /* fp16 screen fractions */
	uint8_t samples;           /* moves, 16 ms apart */
	uint16_t hold_ms;          /* finger stays down at the end */
	uint32_t wait_ms;          /* after the lift */
};
static const struct op2_g3_gesture op2_g3[] = {
	/* round fable-34: the 14-move 0.22 s unlock swipe dragged the cover sheet half up and it fell back every time;
	 * 40 moves over 0.65 s to 12% of the height, like a deliberate thumb */
	{ "unlock: slow swipe up from the bottom edge",   0x8000, 0xfff0, 0x8000, 0x2000, 40, 0,   6000 },
	{ "unlock: fast swipe up from the bottom edge",   0x8000, 0xfff0, 0x8000, 0x4000, 14, 0,   6000 },
	{ "control center: swipe down from top-right",    0xe800, 0x0010, 0xd800, 0x8000, 14, 0,   6000 },
	{ "dismiss: swipe up from the bottom edge",       0x8000, 0xfff0, 0x8000, 0x2000, 40, 0,   6000 },
	{ "app switcher: swipe up and hold",              0x8000, 0xfff0, 0x8000, 0xa800, 30, 900, 6000 },
	{ "home: slow swipe up from the bottom edge",     0x8000, 0xfff0, 0x8000, 0x2000, 40, 0,  40000 },
};
static uint32_t op2_g3_index, op2_g3_sample, op2_g3_cycle;

static void
op2_g3_tick(OP2Digitizer *me, IOTimerEventSource *sender)
{
	static bool started;
	if (!started) {
		started = true;
		IOLog("OP2 Digitizer: G3 gesture test armed: first gesture in 120 s\n");
		sender->setTimeoutMS(120000);
		return;
	}
	const struct op2_g3_gesture *g = &op2_g3[op2_g3_index];
	uint32_t n = g->samples;
	if (op2_g3_sample == 0)
		IOLog("OP2 Digitizer: G3 cycle %u gesture %u: %s\n", op2_g3_cycle, op2_g3_index, g->name);
	if (op2_g3_sample <= n) {
		/* down at the start, then n moves to the end */
		uint32_t x = g->x0 + (int32_t)(g->x1 - g->x0) * (int32_t)op2_g3_sample / (int32_t)n;
		uint32_t y = g->y0 + (int32_t)(g->y1 - g->y0) * (int32_t)op2_g3_sample / (int32_t)n;
		me->postDigitizerEvent(1, x, y, 0, true);
		op2_g3_sample++;
		sender->setTimeoutMS(op2_g3_sample > n && g->hold_ms ? g->hold_ms : 16);
		return;
	}
	me->postDigitizerEvent(0, g->x1, g->y1, 0, true);
	op2_g3_sample = 0;
	if (++op2_g3_index == sizeof op2_g3 / sizeof op2_g3[0]) {
		op2_g3_index = 0;
		op2_g3_cycle++;
	}
	sender->setTimeoutMS(g->wait_ms);
}

/*
 * op2_autoinput=6: Setup Assistant advancer.
 *
 * Why this mode exists. B193-B196 brought the touch bus up far enough to prove
 * it is clocked, out of reset and pinmuxed, but the controller still does not
 * answer (bus error, no NACK) -- the touch rails are RPM-controlled. Setup
 * Assistant is therefore driven with synthetic HID events, which are known to
 * be delivered and consumed on this port.
 *
 * It deliberately does NOT press Home. Setup Assistant is a full-screen app,
 * not the Lock Screen, so a Home press would background it. The only gesture
 * needed first is the swipe-up that dismisses a Lock Screen if one is showing.
 *
 * After that it taps a rotating set of plausible button positions. iOS 12
 * Setup Assistant puts its primary button at the bottom, centred, so that is
 * tried first and most often; the other entries cover the language/country
 * lists and the higher "Get Started" placement. Every tenth tap photographs
 * the panel as ASCII and logs the surface id, so one boot says which screen
 * the taps are reaching instead of only that nothing happened.
 */
static const struct {
	uint32_t x, y;
	const char *what;
} op2_setup_taps[] = {
	{ 0x8000, 0xe800, "bottom centre (Continue)" },
	{ 0x8000, 0xd000, "lower third" },
	{ 0x8000, 0x3000, "upper list row" },
	{ 0x8000, 0x8000, "centre" },
	{ 0xe000, 0xe800, "bottom right" },
};
static uint32_t op2_setup_i, op2_setup_down, op2_setup_n;

static void
op2_setup_tick(OP2Digitizer *me, IOTimerEventSource *sender)
{
	static bool started;
	static uint32_t swipe;

	if (!started) {
		started = true;
		IOLog("OP2 Digitizer: SETUP mode armed; unlock swipe in 90 s\n");
		sender->setTimeoutMS(90000);
		return;
	}

	/* Phase 0: swipe up from the bottom edge to clear a Lock Screen. */
	if (swipe < 24) {
		uint32_t y = 0xfff0 - ((0xfff0 - 0x2000) * swipe) / 24;
		if (swipe == 0) {
			IOLog("OP2 Digitizer: SETUP swipe up (unlock)\n");
		}
		me->postDigitizerEvent(1, 0x8000, y, 0, true);
		swipe++;
		sender->setTimeoutMS(16);
		return;
	}
	if (swipe == 24) {
		me->postDigitizerEvent(0, 0x8000, 0x2000, 0, true);
		swipe++;
		sender->setTimeoutMS(3000);
		return;
	}

	/* Phase 1: tap the rotating targets. */
	if (op2_setup_down) {
		op2_setup_down = 0;
		me->postDigitizerEvent(0, op2_setup_taps[op2_setup_i].x,
		    op2_setup_taps[op2_setup_i].y, 0, true);
		op2_setup_n++;
		if ((op2_setup_n % 10) == 0) {
			IOLog("OP2 Digitizer: SETUP %u taps, shown=%u\n",
			    op2_setup_n, op2_fb_get_last_shown());
			op2_fb_ascii_panel("setup");
		}
		if (++op2_setup_i ==
		    sizeof op2_setup_taps / sizeof op2_setup_taps[0]) {
			op2_setup_i = 0;
		}
		sender->setTimeoutMS(2800);
		return;
	}
	IOLog("OP2 Digitizer: SETUP tap %u: %s\n", op2_setup_n,
	    op2_setup_taps[op2_setup_i].what);
	me->postDigitizerEvent(1, op2_setup_taps[op2_setup_i].x,
	    op2_setup_taps[op2_setup_i].y, 0, true);
	op2_setup_down = 1;
	sender->setTimeoutMS(70);
}

/*
 * op2_autoinput=4: the unlock hunter.
 *
 * Why this exists. The mode-1 sequence presses Home twice and then simply
 * *asserts* success -- it prints "HANDS-ON MODE: Home Screen unlocked!" and
 * stops. B182 and B185 both reached that line and both left the Lock Screen
 * on the panel, so the claim is false: the sequence never verifies anything.
 *
 * This mode verifies. Each attempt photographs the panel as ASCII, acts once,
 * waits, and photographs again, so one boot answers "did that press do
 * anything" from the log alone.
 *
 * It also escalates across the delivery paths, because from the outside they
 * are indistinguishable: op2_homepath defaults to 1 (OP2Buttons) in this port,
 * but the OnePlus 2 reference reached its Home Screen with BOTH paths posting
 * for the same press (milestone-19, section 3.3), and only one of the two is
 * certainly wired to backboardd here. The last two entries try a swipe-up in
 * case this Lock Screen is the cover-sheet style rather than "Press home".
 */
enum { OP2_HUNT_HOME = 0, OP2_HUNT_SWIPE = 1 };

struct op2_hunt_plan {
	uint8_t  kind;
	uint8_t  path;
	uint16_t hold;
	uint16_t gap;
};

static const struct op2_hunt_plan op2_hunt[] = {
	{ OP2_HUNT_HOME,  1, 120, 7000 },	/* OP2Buttons only (port default) */
	{ OP2_HUNT_HOME,  2, 120, 7000 },	/* digitizer queue only */
	{ OP2_HUNT_HOME,  3, 120, 7000 },	/* both, like the reference */
	{ OP2_HUNT_HOME,  3, 500, 7000 },	/* both, long hold */
	{ OP2_HUNT_SWIPE, 0,   0, 7000 },	/* cover-sheet style unlock */
	{ OP2_HUNT_SWIPE, 0,   0, 12000 },
};

#define OP2_HUNT_N (sizeof op2_hunt / sizeof op2_hunt[0])

static uint32_t op2_hunt_idx;		/* plan entry being tried */
static uint32_t op2_hunt_phase;		/* 0 act, 1 release, 2 observe, 3 swiping */
static uint32_t op2_hunt_cycle;		/* completed passes */
static uint32_t op2_hunt_wait;		/* throttle for the waiting log */
static uint32_t op2_hunt_sw;		/* swipe sample counter */
static uint32_t op2_hunt_done;		/* attempts completed */
static bool     op2_hunt_armed;

/*
 * Dump RATE, not a dump cap.
 *
 * The ramoops ring is 256 KiB and keeps only the tail, so the replayed log is
 * always the LAST ~260 s of the boot (measured: B185 covered t=320..580 of a
 * 600 s run). A hard cap of N dumps is therefore wrong for a long boot -- the
 * pictures get spent in the first two minutes and the tail, which is the only
 * part we ever see, contains none of them.
 *
 * Instead: dump the "before" frame once, then one "after" frame every fourth
 * attempt. That keeps a recent picture near the tail no matter how long the
 * boot runs, and costs ~2.4 KB per dump against 256 KiB.
 */
#define OP2_HUNT_DUMP_EVERY 4

static void
op2_unlock_hunt(OP2Digitizer *me, IOTimerEventSource *sender)
{
	if (!op2_hunt_armed) {
		op2_hunt_armed = true;
		IOLog("OP2 Hunt: armed, %u attempts planned, waiting for the Lock Screen\n",
		    (unsigned)OP2_HUNT_N);
		sender->setTimeoutMS(10000);
		return;
	}

	/*
	 * Hold until a full-width UI is actually on the panel. Pressing Home
	 * before SpringBoard has drawn anything is what the old sequence did,
	 * and a press into a screen that does not exist yet is lost.
	 *
	 * But do not wait forever: op2_lock_screen_lit() is a heuristic
	 * (shown>=2, nz>=32, content width >=30% of the surface) and if it
	 * never trips this mode would sit silent and waste the boot. After
	 * eight waits (~48 s) press anyway -- a wasted press costs nothing,
	 * a wasted boot costs fifteen minutes.
	 */
	if (!op2_lock_screen_lit()) {
		op2_hunt_wait++;
		if (op2_hunt_wait <= 8) {
			if ((op2_hunt_wait % 6) == 1) {
				IOLog("OP2 Hunt: waiting: shown=%u nz=%u cw=%u ch=%u\n",
				    op2_fb_get_last_shown(), op2_fb_get_last_nz(),
				    op2_fb_get_last_content_w(), op2_fb_get_last_content_h());
			}
			sender->setTimeoutMS(6000);
			return;
		}
		if (op2_hunt_wait == 9) {
			IOLog("OP2 Hunt: no lit UI after 8 waits -- attempting anyway\n");
		}
	}

	const struct op2_hunt_plan *p = &op2_hunt[op2_hunt_idx];

	switch (op2_hunt_phase) {
	case 0:
		if (op2_hunt_done == 0) {
			op2_fb_ascii_panel("before");
		}
		IOLog("OP2 Hunt: attempt %u/%u kind=%s path=%u hold=%u "
		    "shown=%u nz=%u cw=%u ch=%u mean=%u enq=%llu drop=%llu\n",
		    op2_hunt_idx + 1, (unsigned)OP2_HUNT_N,
		    p->kind == OP2_HUNT_HOME ? "home" : "swipe", p->path, p->hold,
		    op2_fb_get_last_shown(), op2_fb_get_last_nz(),
		    op2_fb_get_last_content_w(), op2_fb_get_last_content_h(),
		    op2_fb_panel_mean(), gOP2BtnEnq, gOP2BtnDrop);
		if (p->kind == OP2_HUNT_HOME) {
			op2_home_button_post_path(1, p->path);
			op2_hunt_phase = 1;
			sender->setTimeoutMS(p->hold ? p->hold : 120);
		} else {
			op2_hunt_sw = 0;
			me->postDigitizerEvent(1, 0x8000, 0xffe0, 0, true);
			op2_hunt_phase = 3;
			sender->setTimeoutMS(16);
		}
		break;

	case 1:
		op2_home_button_post_path(0, p->path);
		op2_hunt_phase = 2;
		sender->setTimeoutMS(2500);
		break;

	case 2:
		if ((op2_hunt_done % OP2_HUNT_DUMP_EVERY) == 0) {
			op2_fb_ascii_panel("after");
			/*
			 * peek() returns NULL when the queue is empty. That is
			 * the only way to tell "backboardd consumed our Home
			 * press" from "the event is sitting in shared memory
			 * forever" -- enq only proves we wrote it. Sampled 2.5 s
			 * after the release, so a live consumer has had ample
			 * time to drain.
			 */
			IOSharedDataQueue *bq = gOP2Buttons ? gOP2Buttons->getQueue() : NULL;
			IOSharedDataQueue *dq = me->getQueue();
			IOLog("OP2 HID: btn_map=%u dig_map=%u enq=%llu drop=%llu "
			    "btn_pend=%d dig_pend=%d\n",
			    gOP2BtnMapCount, gOP2DigMapCount, gOP2BtnEnq, gOP2BtnDrop,
			    (bq && bq->peek() != NULL), (dq && dq->peek() != NULL));
		}
		IOLog("OP2 Hunt: attempt %u done: shown=%u nz=%u cw=%u ch=%u "
		    "mean=%u enq=%llu drop=%llu\n",
		    op2_hunt_idx + 1, op2_fb_get_last_shown(), op2_fb_get_last_nz(),
		    op2_fb_get_last_content_w(), op2_fb_get_last_content_h(),
		    op2_fb_panel_mean(), gOP2BtnEnq, gOP2BtnDrop);
		op2_hunt_done++;
		op2_hunt_phase = 0;
		op2_hunt_idx++;
		if (op2_hunt_idx >= (uint32_t)OP2_HUNT_N) {
			/*
			 * Restart the whole escalation rather than parking on
			 * path=3. The first pass runs while the panel is still
			 * blank, so the only pass that can tell us which
			 * delivery path works is one that runs after the Lock
			 * Screen is actually up -- and we cannot know in
			 * advance when that is.
			 */
			op2_hunt_idx = 0;
			op2_hunt_cycle++;
			IOLog("OP2 Hunt: pass %u complete, restarting escalation\n",
			    op2_hunt_cycle);
		}
		sender->setTimeoutMS(p->gap);
		break;

	case 3: {
		/* ~0.25 s drag from the bottom edge to 9% of the height. */
		int64_t y;
		op2_hunt_sw++;
		y = 0xffe0 + ((int64_t)0x1800 - 0xffe0) * (int64_t)op2_hunt_sw / 14;
		me->postDigitizerEvent(1, 0x8000, (uint32_t)y, 0, true);
		if (op2_hunt_sw >= 14) {
			me->postDigitizerEvent(0, 0x8000, (uint32_t)y, 0, true);
			op2_hunt_phase = 2;
			sender->setTimeoutMS(2500);
		} else {
			sender->setTimeoutMS(18);
		}
		break;
	}

	default:
		op2_hunt_phase = 0;
		sender->setTimeoutMS(5000);
		break;
	}
}

void
OP2Digitizer::tapTimerFired(OSObject *owner, IOTimerEventSource *sender)
{
	OP2Digitizer *me = (OP2Digitizer *)owner;
	if (!me) return;

	if (!op2_autotap_parsed) {
		op2_autotap_parsed = 1;
		PE_parse_boot_argn("op2_tapms", &op2_autotap_ms, sizeof(op2_autotap_ms));
		PE_parse_boot_argn("op2_autoinput", &op2_autoinput_mode, sizeof(op2_autoinput_mode));
		IOLog("OP2 Digitizer: synthetic input mode %u (0=off, 1=wake-only, 2=full test script, 3=X gestures, 4=unlock hunter, 5=touch bus probe, 6=setup advancer, 7=observe only)\n",
		    op2_autoinput_mode);
	}

	/*
	 * Synthetic input is a test harness, not a feature. In normal use it
	 * fought the real user (Home presses / swipes / taps every 2.5 s and a
	 * forced re-unlock whenever an app created new surfaces). Default is
	 * wake-only: pulse Home until the Lock Screen is lit, then stop forever.
	 */
	if (op2_autoinput_mode == 0) {
		return;
	}

	/*
	 * Bring the touch bus up for EVERY mode, once.
	 *
	 * op2_touch_probe() is also what starts the F11 sampler thread, and it
	 * used to be reachable only through mode 5. That made the two things we
	 * need mutually exclusive: mode 4 (unlock hunter) is what drives
	 * SpringBoard off the boot logo and onto the Home Screen - photo
	 * 19:01:49 on B203 - but mode 5, the read-only probe, is the only mode
	 * that delivers real fingers. So we could have a visible UI or working
	 * touch, never both.
	 *
	 * The probe is a one-shot: it power-cycles the rails, sweeps pages and
	 * leaves the part on page 0, and the sampler is started from inside it
	 * behind its own guard. Running it here therefore adds the sampler to
	 * whichever mode is selected without disturbing the synthetic input.
	 */
	{
		static bool sProbeDone;

		if (!sProbeDone) {
			sProbeDone = true;
			int prc = op2_touch_probe();
			IOLog("OP2 Digitizer: touch bus probe returned %d "
			    "(mode %u, sampler independent of mode)\n",
			    prc, (unsigned)op2_autoinput_mode);
		}
	}

	if (op2_autoinput_mode == 3) {
		op2_g3_tick(me, sender);
		return;
	}
	if (op2_autoinput_mode == 4) {
		op2_unlock_hunt(me, sender);
		return;
	}
	if (op2_autoinput_mode == 5) {
		/*
		 * Read-only touch-bus probe. Runs late (this timer first fires
		 * well into the boot) so the log line survives in the ramoops
		 * ring.
		 */
		int rc = op2_touch_probe();
		IOLog("OP2 Digitizer: touch bus probe returned %d\n", rc);
		sender->setTimeoutMS(60000);
		return;
	}
	if (op2_autoinput_mode == 6) {
		op2_setup_tick(me, sender);
		return;
	}
	if (op2_autoinput_mode == 7) {
		/*
		 * Observe only: photograph the panel on a slow cadence and do
		 * nothing else. Used to verify a rootfs change (the Setup
		 * Assistant bypass) without synthetic input confounding the
		 * result -- mode 6 taps, which is exactly what we must not do
		 * when the question is "did the device come up past setup".
		 */
		static uint32_t obs;
		obs++;
		IOLog("OP2 Digitizer: OBSERVE tick %u shown=%u\n", obs,
		    op2_fb_get_last_shown());
		op2_fb_ascii_panel("obs");
		sender->setTimeoutMS(45000);
		return;
	}

	switch (me->fTapStep) {
	case 0: {
		/*
		 * Phase 0: Synchronize with SpringBoard display presentation.
		 * SpringBoard starts in SBDashBoardScreenOff mode on boot.
		 * If no non-zero frame is rendered yet, pulse the Home button
		 * every 6 seconds to turn on the screen.
		 *
		 * ONCE HANDS-ON HAS BEEN REACHED, NEVER PULSE AGAIN.
		 *
		 * "wake-only" is documented as "pulse Home until the Lock
		 * Screen is lit, then stop forever", but the stop condition is
		 * op2_lock_screen_lit(), which is a framebuffer heuristic and a
		 * known-unreliable one: with op2fb_scanout=1 the pipe points at
		 * direct_phys while the counters sample the shadow buffer, and
		 * `presents` is intermittent rather than a regression signal.
		 * When it fails to fire -- during an app launch, a surface
		 * change, a page swipe -- case 18 below sends the state machine
		 * back here and the kernel presses Home every ~6 s, which
		 * closes whatever app the user just opened. That is the
		 * "apps close while opening or navigating" symptom, and it is
		 * self-inflicted.
		 *
		 * The user has already unlocked the phone by the time this
		 * matters, so the honest answer is that the harness has done its
		 * job and must get out of the way permanently.
		 */
		if (op2_autoinput_mode == 1 && sHandsOnUnlocked) {
			me->fTapStep = 7;
			sender->setTimeoutMS(5000);
			break;
		}
		static uint32_t sPollCycles = 0;
		sPollCycles++;
		/*
		 * Printed from the timer, not from service start: the ramoops ring
		 * had already wrapped past the driver-start lines by the time B102
		 * was captured, so anything logged at probe time is unrecoverable.
		 * btn_map == 0 means no userland process ever mapped the queue and
		 * the events are going nowhere.
		 */
		if ((sPollCycles % 3) == 0) {
			IOLog("OP2 HID: btn_map=%u dig_map=%u enq=%llu drop=%llu shown=%u nz=%u\n",
			    gOP2BtnMapCount, gOP2DigMapCount, gOP2BtnEnq, gOP2BtnDrop,
			    op2_fb_get_last_shown(), op2_fb_get_last_nz());
		}
		if (op2_lock_screen_lit()) {
			IOLog("OP2 Digitizer: === USERLAND UI LIT: surface %u content %ux%u in %u wide (nz=%u) ===\n",
			    op2_fb_get_last_shown(), op2_fb_get_last_content_w(),
			    op2_fb_get_last_content_h(), op2_fb_get_last_width(),
			    op2_fb_get_last_nz());
			/* Surface carries full-width content: proceed to interaction. */
			me->fTapStep = 1;
			sender->setTimeoutMS(2500);
			break;
		}
		if ((sPollCycles % 3) == 0) {
			IOLog("OP2 Digitizer: pulsing Home button to wake display (poll cycle %u)...\n", sPollCycles);
			op2_home_button_post(1);
			me->fTapStep = 18;
			sender->setTimeoutMS(120);
			break;
		}
		sender->setTimeoutMS(2000);
		break;
	}

	case 1:
		/* Phase 1: Lock Screen interaction - test touch delivery */
		IOLog("OP2 Digitizer: [LOCK SCREEN] test touch down on Lock Screen clock\n");
		me->postDigitizerEvent(1, 0x8000, 0x6000);
		me->fTapStep = 2;
		sender->setTimeoutMS(100);
		break;

	case 2:
		IOLog("OP2 Digitizer: [LOCK SCREEN] test touch up\n");
		me->postDigitizerEvent(0, 0x8000, 0x6000);
		me->fTapStep = 3;
		sender->setTimeoutMS(1500);
		break;

	case 3:
		/* Prime / Wake Home button press */
		IOLog("OP2 Digitizer: [LOCK SCREEN] Home button press (wake/prime)\n");
		op2_home_button_post(1);
		me->fTapStep = 4;
		sender->setTimeoutMS(120);
		break;

	case 4:
		IOLog("OP2 Digitizer: [LOCK SCREEN] Home button release\n");
		op2_home_button_post(0);
		/* Wait 2200ms for wake animation to finish so SpringBoard is in awake state */
		me->fTapStep = 5;
		sender->setTimeoutMS(2200);
		break;

	case 5:
		/*
		 * Phase 2: Home Screen Unlock Transition!
		 * Screen is awake (isInScreenOffMode == false, _isWakeAnimationInProgress == false).
		 * Press Home button to dismiss Lock Screen.
		 */
		IOLog("OP2 Digitizer: === UNLOCKING TO HOME SCREEN: pressing Home button while awake ===\n");
		op2_home_button_post(1);
		me->fTapStep = 6;
		sender->setTimeoutMS(120);
		break;

	case 6:
		IOLog("OP2 Digitizer: [HOME SCREEN] Home button released -> dismissing Lock Screen to Home Screen\n");
		op2_home_button_post(0);
		/* Wait 2500ms for unlock transition to complete and Home Screen icon grid to settle */
		me->fTapStep = 7;
		sender->setTimeoutMS(2500);
		break;

	case 7:
		if (op2_autoinput_mode == 1) {
			static bool sHandsOnLogged = false;
			sHandsOnUnlocked = true;
			if (!sHandsOnLogged) {
				sHandsOnLogged = true;
				IOLog("OP2 Digitizer: === HANDS-ON MODE: Home Screen unlocked! User in full control ===\n");
			}
			/* If the display was turned off, wake it with the Home key */
			if (op2_fb_is_power_off()) {
				IOLog("OP2 Digitizer: display off, waking SpringBoard with Home key\n");
				op2_home_button_post(1);
				me->fTapStep = 18;
				sender->setTimeoutMS(3000);
				break;
			}
			/*
			 * Hands-on mode: NO synthetic touch events! Screen is kept awake via op2fb_keepon=1.
			 * Zero auto-input so user has complete, uninterrupted physical hands-on control.
			 */
			sender->setTimeoutMS(5000);
			break;
		}
		/*
		 * Phase 3: Home Screen Icon Grid Navigation!
		 * Swipe horizontally left from right edge to center (x=0.80 -> x=0.20) to transition pages.
		 */
		IOLog("OP2 Digitizer: === HOME SCREEN ICON GRID: swiping left to page 2 (x=0.8 -> x=0.2) ===\n");
		me->postDigitizerEvent(1, 0xcccc, 0x8000);
		me->fTapStep = 8;
		sender->setTimeoutMS(60);
		break;

	case 8:
		me->postDigitizerEvent(1, 0x8000, 0x8000);
		me->fTapStep = 9;
		sender->setTimeoutMS(60);
		break;

	case 9:
		me->postDigitizerEvent(1, 0x3333, 0x8000);
		me->fTapStep = 10;
		sender->setTimeoutMS(60);
		break;

	case 10:
		IOLog("OP2 Digitizer: [HOME SCREEN] swipe left complete (page 2 displayed)\n");
		me->postDigitizerEvent(0, 0x3333, 0x8000);
		me->fTapStep = 11;
		sender->setTimeoutMS(2000);
		break;

	case 11:
		/* Swipe right back to main icon page */
		IOLog("OP2 Digitizer: === HOME SCREEN ICON GRID: swiping right back to main page (x=0.2 -> x=0.8) ===\n");
		me->postDigitizerEvent(1, 0x3333, 0x8000);
		me->fTapStep = 12;
		sender->setTimeoutMS(60);
		break;

	case 12:
		me->postDigitizerEvent(1, 0x8000, 0x8000);
		me->fTapStep = 13;
		sender->setTimeoutMS(60);
		break;

	case 13:
		me->postDigitizerEvent(1, 0xcccc, 0x8000);
		me->fTapStep = 14;
		sender->setTimeoutMS(60);
		break;

	case 14:
		IOLog("OP2 Digitizer: [HOME SCREEN] swipe right complete (main icon page displayed)\n");
		me->postDigitizerEvent(0, 0xcccc, 0x8000);
		me->fTapStep = 15;
		sender->setTimeoutMS(2000);
		break;

	case 15: {
		/*
		 * Phase 4: Continuous Home Screen Keep-Alive & Interactive Loop.
		 * Defeats idle timer and keeps screen permanently illuminated.
		 * Detects if SpringBoard crashed & respawned: when SpringBoard respawns,
		 * surface ID advances by >= 2 (e.g. from 2 to 10). When detected,
		 * reset state machine to Phase 0 to automatically wake and unlock back to Home Screen!
		 */
		static uint32_t s_last_tracked_shown = 0;
		uint32_t cur_shown = op2_fb_get_last_shown();
		if (s_last_tracked_shown != 0 && cur_shown >= s_last_tracked_shown + 2) {
			IOLog("OP2 Digitizer: SpringBoard restart detected (surface jumped %u -> %u)! Resetting unlock sequence...\n",
			    s_last_tracked_shown, cur_shown);
			s_last_tracked_shown = cur_shown;
			me->fTapStep = 0;
			sender->setTimeoutMS(1500);
			break;
		}
		if (s_last_tracked_shown == 0) {
			s_last_tracked_shown = cur_shown;
		}

		/* Periodic Home unlock retry if device is still on Lock Screen (shown >= 2) */
		static uint32_t s_unlock_pulse_cycle = 0;
		s_unlock_pulse_cycle++;
		if ((s_unlock_pulse_cycle % 4) == 0 && cur_shown >= 2) {
			IOLog("OP2 Digitizer: keepalive unlock pulse (cycle %u), pressing Home...\n", s_unlock_pulse_cycle);
			op2_home_button_post(1);
			me->fTapStep = 18;
			sender->setTimeoutMS(120);
			break;
		}

		/* Safe screen keepalive tap (away from edge bezels so iOS doesn't reject as palm) */
		uint32_t n = ++op2_autotap_count;
		if ((n % 40) == 0) {
			IOLog("OP2 Digitizer: keepalive active (tick %u)\n", n);
		}
		me->postDigitizerEvent(1, 0x8000, 0x8000, 0, true);
		me->fTapStep = 16;
		sender->setTimeoutMS(50);
		break;
	}
	case 16: {
		me->postDigitizerEvent(0, 0x8000, 0x8000, 0, true);
		me->fTapStep = 15;
		sender->setTimeoutMS(2500); /* 2.5s interval keeps screen permanently awake! */
		break;
	}
	case 17:
		op2_home_button_post(0);
		/* Wait 1200ms for wake, then pulse Home a second time to unlock if screen was locked */
		me->fTapStep = 19;
		sender->setTimeoutMS(1200);
		break;

	case 18:
		op2_home_button_post(0);
		/*
		 * Do not consult op2_lock_screen_lit() once the user has had
		 * control: see the note in case 0. A failed heuristic here is
		 * what put the driver back into the Home-pulsing loop.
		 */
		if (op2_autoinput_mode == 1 && sHandsOnUnlocked) {
			me->fTapStep = 7;
		} else if (op2_lock_screen_lit()) {
			me->fTapStep = (op2_autoinput_mode == 1) ? (sHandsOnUnlocked ? 7 : 1) : 15;
		} else {
			me->fTapStep = 0;
		}
		sender->setTimeoutMS(2000);
		break;

	case 19:
		IOLog("OP2 Digitizer: [HOME SCREEN] periodic Home unlock pulse\n");
		op2_home_button_post(1);
		me->fTapStep = 20;
		sender->setTimeoutMS(120);
		break;

	case 20:
		op2_home_button_post(0);
		me->fTapStep = 15;
		sender->setTimeoutMS(2500);
		break;

	case 21:
		me->fTapStep = 7;
		sender->setTimeoutMS(5000);
		break;

	default:
		break;
	}
}

void
OP2Digitizer::startTapSequence(uint32_t delayMs)
{
	if (fTapTimer) {
		fTapTimer->cancelTimeout();
		fTapStep = 0;
		fTapTimer->setTimeoutMS(delayMs);
		IOLog("OP2 Digitizer: scheduled simulated tap sequence in %u ms\n", delayMs);
	}
}

/* User Client implementation */
bool
OP2DigitizerUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityToken, type)) {
		return false;
	}
	fTask = owningTask;
	fOwner = NULL;
	return true;
}

bool
OP2DigitizerUserClient::start(IOService *provider)
{
	if (!IOUserClient::start(provider)) {
		return false;
	}
	fOwner = OSDynamicCast(OP2Digitizer, provider);
	if (!fOwner) {
		return false;
	}
	char name[32] = {0};
	proc_selfname(name, sizeof(name));
	IOLog("OP2 Digitizer: user client started for task %p (%s)\n", (void *)fTask, name);
	return true;
}

void
OP2DigitizerUserClient::stop(IOService *provider)
{
	fOwner = NULL;
	IOUserClient::stop(provider);
}

IOReturn
OP2DigitizerUserClient::clientClose(void)
{
	char name[32] = {0};
	proc_selfname(name, sizeof(name));
	IOLog("OP2 Digitizer: client close called by %s\n", name);
	terminate();
	return kIOReturnSuccess;
}

IOReturn
OP2DigitizerUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	if (fOwner && fOwner->getQueue()) {
		char name[32] = {0};
		proc_selfname(name, sizeof(name));
		if (strcmp(name, "backboardd") == 0) {
			IOLog("OP2 Digitizer: backboardd set notification port %p (refCon %llu)\n", (void *)port, refCon);
			fOwner->getQueue()->setNotificationPort(port);
			/* Start checking for SpringBoard UI presentation immediately (polls every 2s in case 0) */
			fOwner->startTapSequence(2000);
		} else {
			IOLog("OP2 Digitizer: ignoring notification port from %s (preserving backboardd port)\n", name);
		}
		return kIOReturnSuccess;
	}
	return kIOReturnNotReady;
}

IOReturn
OP2DigitizerUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon)
{
	return registerNotificationPort(port, type, (io_user_reference_t)refCon);
}

IOReturn
OP2DigitizerUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	if (type == 0 && fOwner && fOwner->getQueue()) {
		IOMemoryDescriptor *md = fOwner->getQueue()->getMemoryDescriptor();
		if (md) {
			md->retain();
			*memory = md;
			char name[32] = {0};
			proc_selfname(name, sizeof(name));
			IOLog("OP2 Digitizer: %s mapped data queue memory (%llu bytes)\n", name, (uint64_t)md->getLength());
			gOP2DigMapCount++;
			return kIOReturnSuccess;
		}
	}
	return kIOReturnBadArgument;
}

/*
 * Which selector is which, without trusting a header version.
 *
 * Our case labels came from a macOS IOHIDLibUserClientCommandCodes enum and
 * this device runs iOS 12.2, so the mapping may be shifted. Rather than guess
 * a second time (two layout guesses already cost a cycle each), log the ABI
 * shape of every call: the scalar/structure counts differ per command, so one
 * run names each selector regardless of which header applies.
 *
 * DeviceIsValid is 0-in / 2-out (bool*, uint64_t*), Open 0/0, Close 0/0,
 * CreateQueue 2/1, GetElementCount 0/2, GetElements 1-in-struct/1-out-struct.
 *
 * Tally per selector and only print the first few, or the touch-post selector
 * floods the 256 KiB ramoops ring and evicts the very lines we want.
 */
static uint32_t gOP2DigMethodCount[128];

static void
op2_dig_log_shape(const char *name, uint32_t selector,
    IOExternalMethodArguments *arguments)
{
	uint32_t idx = (selector < 128) ? selector : 127;
	uint32_t n = gOP2DigMethodCount[idx]++;

	if (n >= 4) {
		return;
	}

	IOLog("OP2 Digitizer: %s METHOD sel=%u n=%u in=%u out=%u sIn=%lu sOut=%lu\n",
	    name, selector, n,
	    (unsigned)arguments->scalarInputCount,
	    (unsigned)arguments->scalarOutputCount,
	    (unsigned long)arguments->structureInputSize,
	    (unsigned long)arguments->structureOutputSize);

	/* The scalar arguments name the command far more often than not. */
	if (arguments->scalarInput && arguments->scalarInputCount) {
		uint32_t k, lim = arguments->scalarInputCount < 4 ?
		    arguments->scalarInputCount : 4;
		IOLog("OP2 Digitizer: %s   in[%u] = %llu %llu %llu %llu\n", name, lim,
		    lim > 0 ? arguments->scalarInput[0] : 0,
		    lim > 1 ? arguments->scalarInput[1] : 0,
		    lim > 2 ? arguments->scalarInput[2] : 0,
		    lim > 3 ? arguments->scalarInput[3] : 0);
		for (k = lim; k < arguments->scalarInputCount && k < 8; k++) {
			IOLog("OP2 Digitizer: %s   in[%u] = %llu\n", name, k,
			    arguments->scalarInput[k]);
		}
	}

	/*
	 * A structure payload identifies the command outright: a serialized
	 * property dictionary is ASCII key/value, a HID report is binary. 60
	 * bytes round-tripped by selector 2 is the one call backboardd makes
	 * before it stops talking to us, so print the bytes instead of
	 * theorising about them a third time.
	 */
	if (arguments->structureInput && arguments->structureInputSize) {
		const uint8_t *p = (const uint8_t *)arguments->structureInput;
		uint32_t len = (uint32_t)arguments->structureInputSize;
		uint32_t off;

		if (len > 64) {
			len = 64;
		}
		for (off = 0; off < len; off += 16) {
			uint32_t j, end = off + 16 < len ? off + 16 : len;
			char line[16 * 3 + 1];
			char *o = line;
			for (j = off; j < end; j++) {
				static const char hx[] = "0123456789abcdef";
				*o++ = hx[p[j] >> 4];
				*o++ = hx[p[j] & 0xf];
				*o++ = ' ';
			}
			*o = '\0';
			IOLog("OP2 Digitizer: %s   data+%02x: %s\n", name, off, line);
		}
	}
}

IOReturn
OP2DigitizerUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
	char name[32] = {0};
	proc_selfname(name, sizeof(name));

	op2_dig_log_shape(name, selector, arguments);

	switch (selector) {
	case 0: /* Open -- proven: 1 scalar in, no outputs (B247) */
		/*
		 * B247 settled the header question with the ABI shape: selector 0
		 * arrives with in=1/out=0, selector 1 with in=1/out=0 and is
		 * immediately followed by clientClose(), so 0=Open and 1=Close.
		 * The "DeviceIsValid needs two outputs" theory was wrong; the
		 * guarded fill below can therefore never fire. It is kept only
		 * because writing nothing to a declared output buffer would hand
		 * back stack garbage if a future caller ever declares one.
		 */
		if (arguments->scalarOutput && arguments->scalarOutputCount >= 2) {
			arguments->scalarOutput[0] = 1; /* valid */
			arguments->scalarOutput[1] = 0; /* no extra token */
			IOLog("OP2 Digitizer: %s sel 0 answered valid=1\n", name);
		}
		IOLog("OP2 Digitizer: %s client open (selector 0, type %llu)\n",
		    name, arguments->scalarInputCount ? arguments->scalarInput[0] : 0);
		return kIOReturnSuccess;

	case 1: /* Close -- proven: 1 scalar in, no outputs (B247) */
		IOLog("OP2 Digitizer: %s client close (selector 1)\n", name);
		return kIOReturnSuccess;

	case 2: /* Unknown, and it is where backboardd goes quiet */
		/*
		 * B247: this arrives as in=2/out=0 with a 60-byte structure both
		 * ways, and it is the last thing backboardd ever sends us - it
		 * never reaches GetElementCount/GetElements (14/15) or any queue
		 * selector, so no events can ever be consumed. It is NOT Close:
		 * Close is selector 1, and ioupsd's call to it is what triggers
		 * clientClose().
		 *
		 * Behaviour is deliberately unchanged here so this run isolates
		 * the question. The shape log above dumps the 60 bytes, which
		 * will name the command (ASCII keys => serialized properties,
		 * binary => a report) and tell us whether the empty 60-byte
		 * output buffer is what makes backboardd give up.
		 */
		IOLog("OP2 Digitizer: %s sel 2 (60-byte payload) - output not "
		    "written\n", name);
		return kIOReturnSuccess;

	case 14: /* kIOHIDLibUserClientGetElementCount */
		if (arguments->scalarOutput && arguments->scalarOutputCount >= 2) {
			arguments->scalarOutput[0] = 1; /* 1 element */
			arguments->scalarOutput[1] = 1; /* 1 report handler */
			arguments->scalarOutputCount = 2;
		}
		IOLog("OP2 Digitizer: %s getElementCount (selector 14) -> elements=1 reports=1\n", name);
		return kIOReturnSuccess;

	case 15: /* kIOHIDLibUserClientGetElements */
		if (arguments->structureOutput && arguments->structureOutputSize >= sizeof(struct IOHIDElementStruct)) {
			struct IOHIDElementStruct *elem = (struct IOHIDElementStruct *)arguments->structureOutput;
			bzero(elem, sizeof(struct IOHIDElementStruct));
			uint32_t type = (arguments->scalarInput && arguments->scalarInputCount > 0) ? (uint32_t)arguments->scalarInput[0] : 0;
			if (type == 0) {
				elem->cookieMin = 1;
				elem->cookieMax = 1;
				elem->parentCookie = 0;
				elem->type = 1; /* kIOHIDElementTypeInput_Misc */
				elem->collectionType = 0;
				elem->flags = 0;
				elem->usagePage = 13; /* kHIDPage_Digitizer */
				elem->usageMin = 4;  /* kHIDUsage_Dig_TouchScreen */
				elem->usageMax = 4;
				elem->min = 0;
				elem->max = 65535;
				elem->scaledMin = 0;
				elem->scaledMax = 65535;
				elem->size = 32;
				elem->reportSize = 32;
				elem->reportCount = 1;
				elem->reportID = 0;
			} else {
				elem->cookieMin = 2;
				elem->cookieMax = 2;
				elem->parentCookie = 0;
				elem->type = 1;
				elem->usagePage = 13;
				elem->usageMin = 4;
				elem->usageMax = 4;
				elem->reportID = 0;
			}
			arguments->structureOutputSize = sizeof(struct IOHIDElementStruct);
			IOLog("OP2 Digitizer: %s getElements (selector 15, type %u) -> returned element struct (%lu bytes)\n",
			    name, type, (unsigned long)sizeof(struct IOHIDElementStruct));
		}
		return kIOReturnSuccess;

	case 100: /* kOP2DigitizerPostTouch (touchDown, x_fp16, y_fp16) */
		if (arguments->scalarInputCount >= 3 && fOwner != NULL) {
			fOwner->postDigitizerEvent((uint32_t)arguments->scalarInput[0],
			                           (uint32_t)arguments->scalarInput[1],
			                           (uint32_t)arguments->scalarInput[2]);
			return kIOReturnSuccess;
		}
		return kIOReturnBadArgument;

	default:
		/*
		 * Unhandled selector. The shape line above already named it; say so
		 * once more only for the first hit so a hot unknown selector cannot
		 * evict the ring.
		 */
		if (selector < 128 && gOP2DigMethodCount[selector] == 1) {
			IOLog("OP2 Digitizer: %s UNHANDLED selector %u\n", name, selector);
		}
		return kIOReturnSuccess;
	}
}

bool
OP2Buttons::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) {
		return false;
	}

	fLock = IOLockAlloc();
	fQueue = IOSharedDataQueue::withCapacity(4096);
	if (!fLock || !fQueue) {
		IOLog("OP2 Buttons: queue/lock allocation failed\n");
		return false;
	}

	/* Properties required by userland IOHIDEventSystem service matching */
	setProperty("HIDServiceSupport", kOSBooleanTrue);
	setProperty("QueueSize", 4096ULL, 32);

	/* Primary HID usage: Consumer (12), ConsumerControl (1) */
	setProperty("DeviceUsagePage", 12ULL, 32);
	setProperty("DeviceUsage", 1ULL, 32);
	setProperty("PrimaryUsagePage", 12ULL, 32);
	setProperty("PrimaryUsage", 1ULL, 32);

	OSArray *pairs = OSArray::withCapacity(1);
	if (pairs) {
		OSDictionary *pair = OSDictionary::withCapacity(2);
		if (pair) {
			OSNumber *numPage = OSNumber::withNumber(12ULL, 32);
			OSNumber *numUsage = OSNumber::withNumber(1ULL, 32);
			pair->setObject("DeviceUsagePage", numPage);
			pair->setObject("DeviceUsage", numUsage);
			OSSafeReleaseNULL(numPage);
			OSSafeReleaseNULL(numUsage);
			pairs->setObject(pair);
			pair->release();
		}
		setProperty("DeviceUsagePairs", pairs);
		pairs->release();
	}

	setProperty("Built-In", kOSBooleanTrue);
	setProperty("Authenticated", kOSBooleanTrue);
	setProperty("Transport", "Built-In");
	setProperty("Product", "OnePlus 2 Buttons");
	setProperty("Manufacturer", "OnePlus");
	setProperty("VendorID", 0x05c6ULL, 32);
	setProperty("ProductID", 0x3321ULL, 32);

	OSDictionary *pluginTypes = OSDictionary::withCapacity(5);
	if (pluginTypes) {
		OSString *libPlugin = OSString::withCString("/System/Library/Extensions/IOHIDFamily.kext/PlugIns/IOHIDLib.plugin");
		pluginTypes->setObject("7DDEECA8-A7B4-11DA-8A0E-0014519758EF", libPlugin);
		pluginTypes->setObject("0516B563-B15B-11DA-96EB-0014519758EF", libPlugin);
		pluginTypes->setObject("0B842ADD-C395-4352-95F6-6585EB515623", libPlugin);
		pluginTypes->setObject("FA12FA38-6F1A-11D4-BA0C-0005028F18D5", libPlugin);
		pluginTypes->setObject("40A57A4E-26A0-11D8-9295-000A958A2C78", libPlugin);
		OSSafeReleaseNULL(libPlugin);
		setProperty("IOCFPlugInTypes", pluginTypes);
		pluginTypes->release();
	}

	setProperty(kIOUserClientClassKey, "OP2ButtonsUserClient");

	fHasNotificationPort = false;
	fSenderID = getRegistryEntryID();
	gOP2Buttons = this;
	registerService();
	IOLog("OP2 Buttons: started and registered as built-in consumer service (senderID 0x%llx)\n", fSenderID);
	return true;
}

void
OP2Buttons::stop(IOService *provider)
{
	IOLog("OP2 Buttons: service stop (gOP2Buttons cleared)\n");
	gOP2Buttons = NULL;
	IOHIDEventService::stop(provider);
}

void
OP2Buttons::free(void)
{
	if (fQueue) {
		fQueue->release();
		fQueue = NULL;
	}
	if (fLock) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOService::free();
}

void
OP2Buttons::key(uint32_t usage, uint32_t down)
{
	if (!fQueue) {
		IOLog("OP2 Buttons: key 0x%x dropped, no queue (service stopped?) down=%u\n", usage, down);
		return;
	}

	IOHIDKeyboardPacket pkt;
	bzero(&pkt, sizeof(pkt));

	pkt.hdr.timestamp = mach_absolute_time();
	pkt.hdr.senderID = fSenderID;
	pkt.hdr.options = 0;
	pkt.hdr.attributeLength = 0;
	pkt.hdr.eventCount = 1;

	pkt.rec.size = sizeof(IOHIDKeyboardRecord);
	pkt.rec.type = 0x03; /* kIOHIDEventTypeKeyboard */
	pkt.rec.options = 0;
	pkt.rec.depth = 0;
	pkt.rec.usagePage = 0x000c; /* kHIDPage_Consumer */
	pkt.rec.usage = (uint16_t)usage;
	pkt.rec.down = down ? 1 : 0;

	IOLockLock(fLock);
	bool ok = fQueue->enqueue(&pkt, sizeof(pkt));
	IOLockUnlock(fLock);

	if (ok) {
		gOP2BtnEnq++;
		IOLog("OP2 Buttons: posted key 0x%x %s [sender 0x%llx]\n",
		    usage, down ? "DOWN" : "UP", fSenderID);
	} else {
		gOP2BtnDrop++;
		IOLog("OP2 Buttons: queue full, key event dropped\n");
	}
}

bool
OP2ButtonsUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityToken, type)) {
		return false;
	}
	fTask = owningTask;
	fOwner = NULL;
	return true;
}

bool
OP2ButtonsUserClient::start(IOService *provider)
{
	if (!IOUserClient::start(provider)) {
		return false;
	}
	fOwner = OSDynamicCast(OP2Buttons, provider);
	if (!fOwner) {
		return false;
	}
	char name[32] = {0};
	proc_selfname(name, sizeof(name));
	IOLog("OP2 Buttons: user client started for task %p (%s)\n", (void *)fTask, name);
	return true;
}

void
OP2ButtonsUserClient::stop(IOService *provider)
{
	fOwner = NULL;
	IOUserClient::stop(provider);
}

IOReturn
OP2ButtonsUserClient::clientClose(void)
{
	char name[32] = {0};
	proc_selfname(name, sizeof(name));
	IOLog("OP2 Buttons: client close called by %s\n", name);
	terminate();
	return kIOReturnSuccess;
}

IOReturn
OP2ButtonsUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	if (fOwner && fOwner->getQueue()) {
		char name[32] = {0};
		proc_selfname(name, sizeof(name));
		if (strcmp(name, "backboardd") == 0) {
			IOLog("OP2 Buttons: backboardd set notification port %p (refCon %llu)\n", (void *)port, refCon);
			fOwner->setHasNotificationPort(true);
			fOwner->getQueue()->setNotificationPort(port);
		} else {
			IOLog("OP2 Buttons: ignoring notification port from %s (preserving backboardd port)\n", name);
		}
		return kIOReturnSuccess;
	}
	return kIOReturnNotReady;
}

IOReturn
OP2ButtonsUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon)
{
	return registerNotificationPort(port, type, (io_user_reference_t)refCon);
}

IOReturn
OP2ButtonsUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	if (!fOwner || !fOwner->getQueue()) {
		return kIOReturnNotReady;
	}
	IOMemoryDescriptor *md = fOwner->getQueue()->getMemoryDescriptor();
	if (!md) {
		return kIOReturnNoMemory;
	}
	md->retain();
	*memory = md;
	if (options) {
		*options = 0;
	}
	gOP2BtnMapCount++;
	return kIOReturnSuccess;
}

IOReturn
OP2ButtonsUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
	char name[32] = {0};
	proc_selfname(name, sizeof(name));

	switch (selector) {
	case 0: /* kIOHIDLibUserClientOpen */
		IOLog("OP2 Buttons: %s client open (selector 0)\n", name);
		return kIOReturnSuccess;

	case 1: /* kIOHIDLibUserClientClose */
		IOLog("OP2 Buttons: %s client close (selector 1)\n", name);
		return kIOReturnSuccess;

	case 2: /* kIOHIDLibUserClientStop */
		IOLog("OP2 Buttons: %s client stop (selector 2)\n", name);
		return kIOReturnSuccess;

	case 14: /* kIOHIDLibUserClientGetElementCount */
		if (arguments->scalarOutput && arguments->scalarOutputCount >= 2) {
			arguments->scalarOutput[0] = 1; /* 1 element */
			arguments->scalarOutput[1] = 1; /* 1 report handler */
			arguments->scalarOutputCount = 2;
		}
		IOLog("OP2 Buttons: %s getElementCount (selector 14) -> elements=1 reports=1\n", name);
		return kIOReturnSuccess;

	case 15: /* kIOHIDLibUserClientGetElements */
		if (arguments->structureOutput && arguments->structureOutputSize >= sizeof(struct IOHIDElementStruct)) {
			struct IOHIDElementStruct *elem = (struct IOHIDElementStruct *)arguments->structureOutput;
			bzero(elem, sizeof(struct IOHIDElementStruct));
			elem->cookieMin = 1;
			elem->cookieMax = 1;
			elem->parentCookie = 0;
			elem->type = 2; /* kIOHIDElementTypeInput_Button */
			elem->collectionType = 0;
			elem->flags = 0;
			elem->usagePage = 12; /* kHIDPage_Consumer */
			elem->usageMin = 0x40;  /* kHIDUsage_Csmr_Menu */
			elem->usageMax = 0x40;
			elem->min = 0;
			elem->max = 1;
			elem->scaledMin = 0;
			elem->scaledMax = 1;
			elem->size = 8;
			elem->reportSize = 8;
			elem->reportCount = 1;
			elem->reportID = 0;
			arguments->structureOutputSize = sizeof(struct IOHIDElementStruct);
			IOLog("OP2 Buttons: %s getElements (selector 15) -> consumer/menu button element (%lu bytes)\n",
			    name, (unsigned long)sizeof(struct IOHIDElementStruct));
		}
		return kIOReturnSuccess;

	case 100: /* kOP2ButtonsPostKey (usage, down) */
		if (arguments->scalarInputCount >= 2 && fOwner != NULL) {
			fOwner->key((uint32_t)arguments->scalarInput[0], (uint32_t)arguments->scalarInput[1]);
			return kIOReturnSuccess;
		}
		return kIOReturnBadArgument;

	default:
		IOLog("OP2 Buttons: %s method selector %u (inScalars %u, inStruct %lu)\n",
		    name, selector, arguments->scalarInputCount, (unsigned long)arguments->structureInputSize);
		return kIOReturnSuccess;
	}
}

#endif /* ARM64_BOARD_CONFIG_MSM8994 || ARM64_BOARD_CONFIG_MSM8916 */
