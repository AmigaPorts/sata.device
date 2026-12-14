/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/volume.h"

static BOOL validVolume(const struct AhciVolume* volume)
{
    if (!volume || !volume->port || !volume->port->running || !volume->count) {
        return FALSE;
    }

    uint64_t sectors = volume->port->identity.sectors;
    return volume->first < sectors && volume->count <= sectors - volume->first;
}

BOOL commandAhciVolume(struct AhciVolume* volume, enum AtaOperation operation, uint64_t block, uint32_t sectors)
{
    if (!validVolume(volume)) {
        return FALSE;
    }

    if (operation == ATA_FLUSH) {
        return !block && !sectors && commandPolledAhci(volume->port, operation, 0, 0);
    }

    if ((operation != ATA_READ && operation != ATA_WRITE) || !sectors ||
        block >= volume->count || sectors > volume->count - block) {
        return FALSE;
    }

    return commandPolledAhci(volume->port, operation, volume->first + block, sectors);
}

static BOOL readSector(void* context, ULONG number, UBYTE* block)
{
    struct AhciVolume* volume = context;
    struct AhciPolledPort* port = volume->port;

    return port->running && block == port->transfer.dma->buffer &&
        commandAhciVolume(volume, ATA_READ, number, 1);
}

BOOL findVolumeRdb(struct AhciVolume* volume, struct Rdb* rdb)
{
    if (!rdb || !validVolume(volume)) {
        return FALSE;
    }

    struct AhciPolledPort* port = volume->port;

    // Only the owning worker may issue commands while walking the RDB.
    rdb->context = volume;
    rdb->read = readSector;
    rdb->blocks = volume->count;
    rdb->bytes = port->identity.sector_bytes;
    rdb->block = port->transfer.dma->buffer;

    return findRdb(rdb);
}
