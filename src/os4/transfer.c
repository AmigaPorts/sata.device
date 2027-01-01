/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/transfer.h"

#include <exec/execbase.h>
#include <interfaces/exec.h>

enum {
    FIS_BYTES = AHCI_TABLE_OFFSET - AHCI_FIS_OFFSET,
    HEADER_BYTES = 32
};

int beginAhciReception(struct AhciTransfer* transfer, struct ExecIFace* exec, struct AhciDma* dma)
{
    if (!transfer || transfer->dma || !exec || !dma || !dma->bus || !dma->command_list) {
        return 0;
    }

    // The FIS receiver may write even between commands. Give it its own
    // lifetime from before FRE is set until FR is confirmed clear.
    if (!exec->StartDMA(dma->command_list + AHCI_FIS_OFFSET, FIS_BYTES, 0)) {
        return 0;
    }

    transfer->exec = exec;
    transfer->dma = dma;
    return 1;
}

int endAhciReception(struct AhciTransfer* transfer)
{
    if (!transfer || !transfer->dma || transfer->active) {
        return 0;
    }

    transfer->exec->EndDMA(transfer->dma->command_list + AHCI_FIS_OFFSET, FIS_BYTES, 0);
    transfer->dma = NULL;
    transfer->exec = NULL;
    return 1;
}

static int startTransfer(struct AhciTransfer* transfer, int write, uint32_t bytes)
{
    struct AhciDma* dma = transfer->dma;
    struct ExecIFace* exec = transfer->exec;

    // pcie.library already translates the pinned contiguous allocation to
    // bus addresses. Exec manages cache ownership for each accessed range.
    if (!exec->StartDMA(dma->command_table, AHCI_TABLE_BYTES, DMAF_ReadFromRAM)) {
        return 0;
    }

    if (!exec->StartDMA(dma->command_list, HEADER_BYTES, 0)) {
        exec->EndDMA(dma->command_table, AHCI_TABLE_BYTES, DMAF_NoModify);
        return 0;
    }

    if (bytes && !exec->StartDMA(dma->buffer, bytes, write ? DMAF_ReadFromRAM : 0)) {
        exec->EndDMA(dma->command_list, HEADER_BYTES, DMAF_NoModify);
        exec->EndDMA(dma->command_table, AHCI_TABLE_BYTES, DMAF_NoModify);
        return 0;
    }

    transfer->bytes = bytes;
    transfer->write = write;
    transfer->active = 1;
    return 1;
}

int beginAhciPacket(struct AhciTransfer* transfer, const uint8_t* packet, uint32_t bytes)
{
    return transfer && transfer->dma && !transfer->active &&
        prepareAhciPacket(transfer->dma, packet, bytes) && startTransfer(transfer, 0, bytes);
}

int beginAhciTransfer(struct AhciTransfer* transfer, const struct AtaIdentity* disk,
    enum AtaOperation operation, uint64_t lba, uint32_t sectors)
{
    uint8_t fis[20];

    if (!transfer || !transfer->dma || transfer->active ||
        !buildAtaFis(fis, operation, disk, lba, sectors)) {
        return 0;
    }

    uint32_t bytes = operation == ATA_IDENTIFY ? 512 : 0;

    if (operation == ATA_READ || operation == ATA_WRITE) {
        if (!disk->sector_bytes || sectors > AHCI_BUFFER_BYTES / disk->sector_bytes) {
            return 0;
        }

        bytes = sectors * disk->sector_bytes;
    }

    int write = operation == ATA_WRITE;
    return prepareAhciDma(transfer->dma, fis, write, bytes) && startTransfer(transfer, write, bytes);
}

int endAhciTransfer(struct AhciTransfer* transfer, int succeeded)
{
    if (!transfer || !transfer->active) {
        return 0;
    }

    struct AhciDma* dma = transfer->dma;
    struct ExecIFace* exec = transfer->exec;

    if (transfer->bytes) {
        exec->EndDMA(dma->buffer, transfer->bytes, transfer->write ? DMAF_NoModify : 0);
    }

    // The controller can update the header and read buffer on error too.
    exec->EndDMA(dma->command_list, HEADER_BYTES, 0);
    exec->EndDMA(dma->command_table, AHCI_TABLE_BYTES, DMAF_NoModify);
    transfer->active = 0;

    return succeeded && ahciTransferred(dma) == transfer->bytes;
}
