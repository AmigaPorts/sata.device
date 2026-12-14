/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include <exec/errors.h>
#include <devices/trackdisk.h>

#ifdef __amigaos4__
#include "os4/discovery.h"
#include <interfaces/exec.h>

typedef struct AhciDiskUnit DiskUnit;

static inline const struct AtaIdentity* diskIdentity(const DiskUnit* unit)
{
    return &unit->volume.port->identity;
}

static inline uint64_t diskBlocks(const DiskUnit* unit)
{
    return unit->volume.count;
}

static inline BOOL diskFailed(const DiskUnit* unit)
{
    return !unit->volume.port->running;
}

static inline BOOL diskAborted(const DiskUnit* unit)
{
    return unit->abort;
}

static inline LONG issueCommand(DiskUnit* unit, enum AtaOperation op, uint64_t block, ULONG count)
{
    return commandAhciVolume(&unit->volume, op, block, count) ? 0 : TDERR_NotSpecified;
}

static inline void copyDiskBuffer(DiskUnit* unit, UBYTE* data, ULONG bytes, BOOL write)
{
    struct AhciTransfer* transfer = &unit->volume.port->transfer;
    UBYTE* buffer = transfer->dma->buffer;
    transfer->exec->CopyMem(write ? data : buffer, write ? buffer : data, bytes);
}

void performIO(struct IOStdReq* request);
void performScsi(struct IOStdReq* request);
LONG transferBlocks(DiskUnit* unit, APTR data, uint64_t offset, ULONG length, BOOL write, ULONG* actual);

#else
#include "sata.h"

#define __NOLIBBASE__
#include <proto/exec.h>

typedef struct SataUnit DiskUnit;

static inline const struct AtaIdentity* diskIdentity(const DiskUnit* unit)
{
    return &unit->port->identity;
}

static inline uint64_t diskBlocks(const DiskUnit* unit)
{
    return unit->block_count;
}

static inline BOOL diskFailed(const DiskUnit* unit)
{
    return unit->port->failed;
}

static inline BOOL diskAborted(const DiskUnit* unit)
{
    return unit->controller->abort;
}

static inline LONG issueCommand(DiskUnit* unit, enum AtaOperation op, uint64_t block, ULONG count)
{
    return commandAhci(unit->port, op, op == ATA_FLUSH ? 0 : unit->start_block + block, count);
}

static inline void copyDiskBuffer(DiskUnit* unit, UBYTE* data, ULONG bytes, BOOL write)
{
    struct ExecBase* SysBase = unit->controller->base->exec_base;
    UBYTE* buffer = unit->port->dma.buffer;
    CopyMem(write ? data : buffer, write ? buffer : data, bytes);
}
#endif

static inline LONG flushDisk(DiskUnit* unit)
{
    const struct AtaIdentity* identity = diskIdentity(unit);

    if (identity->flush_command) {
        return issueCommand(unit, ATA_FLUSH, 0, 0);
    }

    return identity->write_cache ? IOERR_NOCMD : 0;
}
