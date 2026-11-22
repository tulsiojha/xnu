/*
 * Copyright (c) 1998-2012 Apple Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */
/*
 * NOTICE: This file was modified by SPARTA, Inc. in 2005 to introduce
 * support for mandatory and extensible security protections.  This notice
 * is included in support of clause 2.2 (b) of the Apple Public License,
 * Version 2.0.
 */

const char * gIOKernelConfigTables =
    "("
#if defined(ARM64_BOARD_CONFIG_MSM8994)
    "   {"
    "     'IOClass'         = OP2PlatformExpert;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IONameMatch'     = 'N56AP';"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    "   {"
    "     'IOClass'         = OP2CPU;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'arm,cortex-a53';"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    "   {"
    "     'IOClass'         = AppleKeyStore;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = AppleKeyStore;"
    "   },"
    "   {"
    "     'IOClass'         = IOWatchdog;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = IOWatchdog;"
    "   },"
    "   {"
    "     'IOClass'         = IOCoreSurfaceRoot;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = IOCoreSurfaceRoot;"
    "   },"
    "   {"
    "     'IOClass'         = AppleCLCD;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = ('disp0', 'op2,display');"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    "   {"
    "     'IOClass'         = OP2Digitizer;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2Digitizer;"
    "   },"
    "   {"
    "     'IOClass'         = OP2Buttons;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2Buttons;"
    "   },"
    "   {"
    "     'IOClass'         = OP2GPU;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2GPU;"
    "   },"
    "   {"
    "     'IOClass'         = OP2Battery;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2Battery;"
    "   },"
    "   {"
    "     'IOClass'         = AppleM2ScalerCSCDriver;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = AppleM2ScalerCSCDriver;"
    "   },"
    "   {"
    "     'IOClass'         = OP2I2C;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = ('i2c2', 'op2,i2c2');"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
#endif /* ARM64_BOARD_CONFIG_MSM8994 */
/*
 * MSM8916 is a SIBLING of the MSM8994 block above, not a nested case.
 *
 * It used to be nested inside it, which meant an MSM8916-only build -- one that
 * defines ARM64_BOARD_CONFIG_MSM8916 and nothing else -- compiled the entire
 * table away. Only the IOPanicPlatform fallback at the bottom survived, so the
 * root IOPlatformExpertDevice had no candidate to match, IOPanicPlatform won by
 * default and every boot ended in
 *
 *   panic: "Unable to find driver for this platform: \"N56AP\"."
 *
 * immediately after "PE_init_iokit: StartIOKit returned". Keep the two blocks
 * siblings; the classes they name are mutually exclusive (OP2PlatformExpert and
 * VivoPlatformExpert both claim N56AP at probe score 10000, so nesting them, or
 * compiling both in, would make the winner arbitrary).
 */
#if defined(ARM64_BOARD_CONFIG_MSM8916)
    "   {"
    "     'IOClass'         = VivoPlatformExpert;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IONameMatch'     = 'N56AP';"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    "   {"
    "     'IOClass'         = OP2CPU;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'arm,cortex-a53';"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    "   {"
    "     'IOClass'         = AppleKeyStore;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = AppleKeyStore;"
    "   },"
    "   {"
    "     'IOClass'         = IOWatchdog;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = IOWatchdog;"
    "   },"
    "   {"
    "     'IOClass'         = IOCoreSurfaceRoot;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = IOCoreSurfaceRoot;"
    "   },"
    "   {"
    "     'IOClass'         = AppleCLCD;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = ('disp0', 'vivo,display');"
    "     'IOProbeScore'    = 10000:32;"
    "   },"
    /*
     * Synthetic HID input. Both are hardware-free: they publish built-in HID
     * services and inject events through an IOSharedDataQueue, so they work
     * on MSM8916 even though the real touch controller is on a different I2C
     * bus. SpringBoard parks in its Mach run loop until something arrives, so
     * without these it never draws -- B101 showed it idle with 2 threads at
     * both t=60 and t=120 while every daemon waited normally.
     *
     * These are only useful because the config table is a STRING: a class
     * that is not compiled in fails silently at match time rather than
     * erroring, so leaving them out looks exactly like "the driver never
     * probed".
     */
    "   {"
    "     'IOClass'         = OP2Digitizer;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2Digitizer;"
    "   },"
    "   {"
    "     'IOClass'         = OP2Buttons;"
    "     'IOProviderClass' = IOResources;"
    "     'IOMatchCategory' = OP2Buttons;"
    "   },"
#endif /* ARM64_BOARD_CONFIG_MSM8916 */
    "   {"
    "     'IOClass'         = IOPanicPlatform;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IOProbeScore'    = 0:32;"
    "   }"
    ")";

/* This stuff is no longer used at all but was exported in prior
 * releases, so we'll keep them around for PPC/i386 only.
 * See libkern's OSKext.cpp for other symbols, which have been moved
 * there for sanity.
 */
