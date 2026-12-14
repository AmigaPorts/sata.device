/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "os4/volume.h"
#include <exec/devices.h>
#include <exec/io.h>

struct AhciHost;
struct PCIEIFace;

struct AhciDiskUnit {
    struct Unit unit;
    struct AhciDiskUnit* next;
    struct AhciVolume volume;
    uint32_t number;
    volatile BOOL abort;
    UBYTE sense[18];
};

// The startup task owns all timer requests and serializes access to the ports.
// Start with zeroed storage. If shutdown fails, retain it and retry shutdown
// before releasing the driver or allowing a new scan.
struct AhciInventory {
    struct ExecIFace* exec;
    struct Library* library;
    struct PCIEIFace* pci;
    struct AhciHost* hosts;
    struct AhciDiskUnit* units;
    struct AhciDiskUnit* last;
    uint32_t count;
};

BOOL discoverAhciDisks(struct AhciInventory* inventory, struct ExecIFace* exec);
BOOL releaseAhciDisks(struct AhciInventory* inventory);
