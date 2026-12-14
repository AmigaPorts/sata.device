/* SPDX-License-Identifier: MPL-2.0 */
#include "rdb_reader.h"

#include <dos/filehandler.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { return __LINE__; } } while (0)

static ULONG disk[4][128], buffer[128];

static BOOL readSector(void* context, ULONG number, UBYTE* block)
{
    if (context != disk || number >= 4) {
        return FALSE;
    }

    memcpy(block, disk[number], 512);
    return TRUE;
}

static void checksum(ULONG* block)
{
    block[2] = 0;
    ULONG sum = 0;

    for (unsigned i = 0; i < block[1]; ++i) {
        sum += block[i];
    }

    block[2] = 0 - sum;
}

int main(void)
{
    struct Rdb reader = {.context = disk, .read = readSector, .blocks = 4096,
        .bytes = 512, .block = (UBYTE*)buffer};
    struct PartitionBlock result;

    struct RigidDiskBlock* root = (void*)disk[1];
    root->rdb_ID = IDNAME_RIGIDDISK;
    root->rdb_SummedLongs = 128;
    root->rdb_BlockBytes = 512;
    root->rdb_RDBBlocksHi = 3;
    root->rdb_PartitionList = 2;

    struct PartitionBlock* part = (void*)disk[2];
    part->pb_ID = IDNAME_PARTITION;
    part->pb_SummedLongs = 64;
    part->pb_Flags = PBFF_NOMOUNT;
    part->pb_Next = 3;
    checksum(disk[2]);

    part = (void*)disk[3];
    part->pb_ID = IDNAME_PARTITION;
    part->pb_SummedLongs = 64;
    part->pb_Flags = PBFF_BOOTABLE;
    part->pb_Next = 0xffffffffUL;
    part->pb_DriveName[0] = 3;
    memcpy(part->pb_DriveName + 1, "DH0", 3);
    ULONG* env = part->pb_Environment;
    env[DE_TABLESIZE] = 19;
    env[1] = 128;
    env[3] = 2;
    env[5] = 32;
    env[DE_LOWCYL] = 1;
    env[DE_UPPERCYL] = 63;
    env[DE_DOSTYPE] = 0x53465300;
    checksum(disk[3]);

    CHECK(!findRdb(&reader));
    checksum(disk[1]);
    CHECK(findRdb(&reader));
    CHECK(nextRdbPartition(&reader, &result) == 1);
    CHECK(result.pb_Flags == PBFF_BOOTABLE && result.pb_Environment[DE_DOSTYPE] == 0x53465300);
    CHECK(nextRdbPartition(&reader, &result) == 0);

    env[DE_UPPERCYL] = 64;
    CHECK(findRdb(&reader) && nextRdbPartition(&reader, &result) == -1);
    checksum(disk[3]);
    CHECK(findRdb(&reader) && nextRdbPartition(&reader, &result) == 0);
    env[DE_UPPERCYL] = 63;
    part->pb_SummedLongs = 49;
    checksum(disk[3]);
    CHECK(findRdb(&reader) && nextRdbPartition(&reader, &result) == 0);

    part->pb_SummedLongs = 64;
    part->pb_Next = 3;
    part->pb_Flags = PBFF_NOMOUNT;
    checksum(disk[3]);
    CHECK(findRdb(&reader) && nextRdbPartition(&reader, &result) == -1);

    root->rdb_RDBBlocksHi = 4096;
    checksum(disk[1]);
    CHECK(!findRdb(&reader));
    return 0;
}
