/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include <exec/types.h>
#include <devices/hardblocks.h>
#include <stdint.h>

// Both guest targets are big-endian. Supply one aligned sector of scratch
// space and a reader for a whole disk or a partition-backed unit.
struct Rdb {
    void* context;
    BOOL (*read)(void* context, ULONG number, UBYTE* block);
    uint64_t blocks;
    ULONG bytes;
    UBYTE* block;

    ULONG low, high, partitions, filesystems, remaining;
};

BOOL readRdbBlock(struct Rdb* rdb, ULONG number, ULONG type, ULONG minimum);
BOOL findRdb(struct Rdb* rdb);

// Return one mountable partition, zero at the end or -1 on a broken chain.
int nextRdbPartition(struct Rdb* rdb, struct PartitionBlock* result);
