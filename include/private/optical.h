/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <exec/devices.h>
#include <exec/io.h>

enum { CD_SECTOR = 2048 };

struct OpticalDrive {
    volatile BOOL* abort;
    ULONG blocks;
    ULONG changes;
    void* context;
    LONG (*packet)(void* context, const UBYTE* command, UBYTE* data, ULONG length, ULONG* actual);
    LONG (*identify)(void* context, UBYTE data[512]);
    // Maximum sectors per READ(10). Zero keeps single-sector transfers.
    UBYTE read_limit;
};

void performOpticalIO(struct OpticalDrive* drive, struct IOStdReq* request);
