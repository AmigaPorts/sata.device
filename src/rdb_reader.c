/*
 * Copyright © 2021 Michal Schulz <michal.schulz@gmx.de>
 * RDB handling based on brcm-sdhc.device.
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. https://mozilla.org/MPL/2.0/
 */
#include "rdb_reader.h"

#include <dos/filehandler.h>
#include <stddef.h>

#ifdef __amigaos4__
// OS4 names these same on-disk fields in terms of physical sectors.
#define DE_SIZEBLOCK DE_SECSIZE
#define DE_NUMHEADS DE_SURFACES
#define DE_BLKSPERTRACK DE_SECSPERTRACK
#endif

BOOL readRdbBlock(struct Rdb* rdb, ULONG number, ULONG type, ULONG minimum)
{
    if (number < rdb->low || number > rdb->high || number >= rdb->blocks ||
        !rdb->read(rdb->context, number, rdb->block)) {
        return FALSE;
    }

    const ULONG* words = (void*)rdb->block;

    if (words[0] != type || words[1] < minimum || words[1] > rdb->bytes / 4) {
        return FALSE;
    }

    ULONG sum = 0;

    for (ULONG i = 0; i < words[1]; ++i) {
        sum += words[i];
    }

    return !sum;
}

BOOL findRdb(struct Rdb* rdb)
{
    if (!rdb || !rdb->read || !rdb->block || !rdb->blocks || rdb->bytes < sizeof(struct PartitionBlock) ||
        rdb->bytes < sizeof(struct RigidDiskBlock) || (rdb->bytes & 3)) {
        return FALSE;
    }

    rdb->low = 0;
    rdb->high = RDB_LOCATION_LIMIT - 1;
    rdb->remaining = 0;

    for (unsigned i = 0; i < RDB_LOCATION_LIMIT; ++i) {
        if (!readRdbBlock(rdb, i, IDNAME_RIGIDDISK, 38)) {
            continue;
        }

        const struct RigidDiskBlock* disk = (void*)rdb->block;

        if (disk->rdb_BlockBytes != rdb->bytes || disk->rdb_RDBBlocksHi < disk->rdb_RDBBlocksLo ||
            disk->rdb_RDBBlocksHi == 0xffffffffUL || disk->rdb_RDBBlocksHi >= rdb->blocks) {
            continue;
        }

        rdb->low = disk->rdb_RDBBlocksLo;
        rdb->high = disk->rdb_RDBBlocksHi;
        rdb->partitions = disk->rdb_PartitionList;
        rdb->filesystems = disk->rdb_FileSysHeaderList;
        rdb->remaining = rdb->high - rdb->low + 1;
        return TRUE;
    }

    return FALSE;
}

int nextRdbPartition(struct Rdb* rdb, struct PartitionBlock* result)
{
    while (rdb->partitions != 0xffffffffUL) {
        if (!rdb->remaining || !readRdbBlock(rdb, rdb->partitions, IDNAME_PARTITION, 49)) {
            return -1;
        }

        --rdb->remaining;
        struct PartitionBlock* partition = (void*)rdb->block;
        rdb->partitions = partition->pb_Next;

        if (partition->pb_Flags & PBFF_NOMOUNT) {
            continue;
        }

        ULONG* environment = partition->pb_Environment;
        ULONG words = environment[DE_TABLESIZE] + 1;

        if (words <= DE_DOSTYPE || words > sizeof(partition->pb_Environment) / sizeof(ULONG) ||
            partition->pb_SummedLongs < offsetof(struct PartitionBlock, pb_Environment) / 4 + words ||
            environment[DE_SECORG] || !environment[DE_NUMHEADS] || !environment[DE_BLKSPERTRACK] ||
            environment[DE_UPPERCYL] < environment[DE_LOWCYL] || !partition->pb_DriveName[0] ||
            (UBYTE)partition->pb_DriveName[0] > 31 || environment[DE_SIZEBLOCK] != rdb->bytes / 4) {
            continue;
        }

        uint64_t per_cylinder = (uint64_t)environment[DE_NUMHEADS] * environment[DE_BLKSPERTRACK];

        if ((uint64_t)environment[DE_UPPERCYL] + 1 > rdb->blocks / per_cylinder) {
            continue;
        }

        // A filesystem lookup is allowed to reuse the scratch block.
        *result = *partition;
        return 1;
    }

    return 0;
}
