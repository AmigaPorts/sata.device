/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/discovery.h"
#include "os4/controller.h"
#include "partition.h"

#include <exec/exec.h>
#include <interfaces/exec.h>
#include <interfaces/pcie.h>

struct AhciHost {
    struct AhciHost* next;
    struct AhciPolledController controller;
};

struct DiskScan {
    struct ExecIFace* exec;
    struct AhciDiskUnit* disk;
    struct AhciDiskUnit* last;
    BOOL allocation_failed;
};

static APTR allocate(struct ExecIFace* exec, ULONG bytes)
{
    const struct TagItem tags[] = {
        { AVT_Type, MEMF_SHARED },
        { AVT_ClearWithValue, 0 },
        { TAG_DONE, 0 }
    };

    return exec->AllocVecTagList(bytes, tags);
}

static void freeUnits(struct ExecIFace* exec, struct AhciDiskUnit* unit)
{
    while (unit) {
        struct AhciDiskUnit* next = unit->next;
        exec->FreeVec(unit);
        unit = next;
    }
}

static bool readSector(void* context, uint64_t block, void* buffer)
{
    struct DiskScan* scan = context;
    struct AhciVolume* disk = &scan->disk->volume;

    return disk->port->running && buffer == disk->port->transfer.dma->buffer &&
        commandAhciVolume(disk, ATA_READ, block, 1);
}

static bool addContainer(void* context, uint64_t first, uint64_t count)
{
    struct DiskScan* scan = context;

    // Check only this disk's containers. Identical offsets on other disks
    // are independent. The shared partition parser already bounds each range.
    for (struct AhciDiskUnit* unit = scan->disk->next; unit; unit = unit->next) {
        const struct AhciVolume* volume = &unit->volume;
        if (first < volume->first + volume->count && volume->first < first + count) {
            return false;
        }
    }

    struct AhciDiskUnit* unit = allocate(scan->exec, sizeof(*unit));
    if (!unit) {
        scan->allocation_failed = TRUE;
        return false;
    }

    unit->volume.port = scan->disk->volume.port;
    unit->volume.first = first;
    unit->volume.count = count;
    scan->last->next = unit;
    scan->last = unit;

    return true;
}

static BOOL scanDisk(struct AhciInventory* inventory, struct AhciPolledController* controller, unsigned number)
{
    struct AhciPolledPort* port = &controller->units[number].port;
    struct AhciDiskUnit* disk = allocate(inventory->exec, sizeof(*disk));
    if (!disk) {
        return FALSE;
    }

    disk->volume.port = port;
    disk->volume.count = port->identity.sectors;

    // The parser caches GPT entries in the DMA buffer. Defer all RDB reads
    // until the scan finishes so one container cannot overwrite the next.
    struct DiskScan scan = { inventory->exec, disk, disk, FALSE };
    struct PartitionDisk table = {
        disk->volume.count, port->identity.sector_bytes, port->transfer.dma->buffer,
        &scan, readSector, addContainer
    };

    // As on 68k, keep the whole disk and previously accepted containers
    // on malformed input. A failed transfer can shut down the port itself.
    if (port->media.packet) {
        port->media.abort = &disk->abort;
    } else if (!findAmigaPartitions(&table) && (scan.allocation_failed || !port->running)) {
        freeUnits(inventory->exec, disk);
        return !scan.allocation_failed && closePolledAhciUnit(controller, number);
    }

    for (struct AhciDiskUnit* unit = disk; unit; unit = unit->next) {
        unit->number = inventory->count++;
    }

    if (inventory->last) {
        inventory->last->next = disk;
    } else {
        inventory->units = disk;
    }

    inventory->last = scan.last;
    return TRUE;
}

BOOL releaseAhciDisks(struct AhciInventory* inventory)
{
    if (!inventory) {
        return FALSE;
    }

    struct ExecIFace* exec = inventory->exec;
    if (!exec) {
        return TRUE;
    }

    freeUnits(exec, inventory->units);
    inventory->units = NULL;
    inventory->last = NULL;
    inventory->count = 0;

    while (inventory->hosts) {
        struct AhciHost* host = inventory->hosts;
        if (!closePolledAhciController(&host->controller)) {
            return FALSE;
        }

        inventory->hosts = host->next;
        exec->FreeVec(host);
    }

    if (inventory->pci) {
        exec->DropInterface((struct Interface*)inventory->pci);
        inventory->pci = NULL;
    }

    if (inventory->library) {
        exec->CloseLibrary(inventory->library);
        inventory->library = NULL;
    }

    inventory->exec = NULL;
    return TRUE;
}

BOOL discoverAhciDisks(struct AhciInventory* inventory, struct ExecIFace* exec)
{
    if (!inventory || inventory->exec || !exec) {
        return FALSE;
    }

    inventory->exec = exec;
    inventory->library = exec->OpenLibrary("pcie.library", 2);
    if (!inventory->library) {
        goto fail;
    }

    inventory->pci = (struct PCIEIFace*)exec->GetInterface(inventory->library, "main", 1, NULL);
    if (!inventory->pci) {
        goto fail;
    }

    struct pci_dev* board = NULL;

    while ((board = inventory->pci->pci_find_class(0x010601, board))) {
        struct AhciHost* host = allocate(exec, sizeof(*host));
        if (!host) {
            goto fail;
        }

        host->next = inventory->hosts;
        inventory->hosts = host;
        struct AhciPolledController* controller = &host->controller;
        uint32_t before = inventory->count;

        if (openPolledAhciController(controller, exec, inventory->pci, board)) {
            struct AhciTimeout links = {0};
            for (unsigned i = 0; i < 32; ++i) {
                if (!(controller->implemented & (UINT32_C(1) << i))) {
                    continue;
                }

                if (openPolledAhciUnit(controller, i, &links) && !scanDisk(inventory, controller, i)) {
                    goto fail;
                }
            }
        }

        if (inventory->count == before) {
            if (!closePolledAhciController(controller)) {
                goto fail;
            }

            inventory->hosts = host->next;
            exec->FreeVec(host);
        }
    }

    return TRUE;

fail:
    releaseAhciDisks(inventory);
    return FALSE;
}
