/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "os4/discovery.h"

struct SataDevice {
    struct Device device;
    struct ExecIFace* exec;
    struct AhciInventory disks;
    struct MsgPort* queue;
    struct IOStdReq* active;
    struct Task* caller;
    ULONG ready_signal;
};

extern const APTR sataManagerMethods[];

BOOL serviceSataRequest(struct SataDevice* base);
