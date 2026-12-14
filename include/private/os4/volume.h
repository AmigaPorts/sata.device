/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "os4/port.h"
#include "rdb_reader.h"

// Whole disk or one bounded MBR/GPT container on this port.
struct AhciVolume {
    struct AhciPolledPort* port;
    uint64_t first, count;
};

// Read and write the port's DMA buffer using volume-relative sector numbers.
BOOL commandAhciVolume(struct AhciVolume* volume, enum AtaOperation operation, uint64_t block, uint32_t sectors);
BOOL findVolumeRdb(struct AhciVolume* volume, struct Rdb* rdb);
