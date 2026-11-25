/*
 * OP2AGX.h - stub AGXAccelerator service for MSM8916.
 *
 * The userland Metal driver for the A8 identity (AGXMetalA8, which lives in the
 * dyld shared cache) opens an IOKit user client on a service it looks up by
 * name and calls struct method `getDriverInfo` before it does anything else.
 * Publishing the name gets us called; what it asks for next is discoverable
 * from the driver's own error text. See docs/08-gpu-plan.md.
 */
#ifndef _OP2AGX_H_
#define _OP2AGX_H_

#include <IOKit/IOService.h>

class OP2AGXAccelerator : public IOService {
	OSDeclareDefaultStructors(OP2AGXAccelerator);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

#endif /* _OP2AGX_H_ */
