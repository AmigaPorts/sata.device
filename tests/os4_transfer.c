/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/transfer.h"

#include <exec/execbase.h>
#include <interfaces/exec.h>
#include <stdlib.h>

#define CHECK(test) do { if (!(test)) { return __LINE__; } } while (0)

static uint8_t allocation[AHCI_ALLOCATION_BYTES] __attribute__((aligned(1024)));
static unsigned depth, fail_at;
static uint32_t reported;

static struct Range {
    CONST_APTR data;
    ULONG size, flags;
} ranges[4];

static ULONG start(struct ExecIFace* self, CONST_APTR data, ULONG size, ULONG flags)
{
    (void)self;

    if (depth == fail_at) {
        return 0;
    }

    if (depth >= 4 || !size) {
        abort();
    }

    ranges[depth++] = (struct Range){data, size, flags};
    return 1;
}

static void end(struct ExecIFace* self, CONST_APTR data, ULONG size, ULONG flags)
{
    (void)self;

    if (!depth) {
        abort();
    }

    struct Range* range = &ranges[--depth];
    ULONG expected = fail_at < 4 || range->flags == DMAF_ReadFromRAM ? DMAF_NoModify : 0;

    if (range->data != data || range->size != size || flags != expected) {
        abort();
    }

    // A cached byte count must only become visible after EndDMA.
    if (data == allocation && !flags) {
        for (unsigned i = 0; i < 4; ++i) {
            allocation[4 + i] = reported >> (8 * i);
        }
    }
}

int main(void)
{
    static struct ExecIFace exec = { .StartDMA = start, .EndDMA = end };
    struct AhciTransfer transfer = {0};
    struct AhciDma dma;
    struct AtaIdentity disk = { .sector_bytes = 512, .sectors = 4096, .lba48 = 1, .flush_command = 0xea };

    CHECK(initAhciDma(&dma, allocation, sizeof(allocation), 1024, 1023 + sizeof(allocation)));
    CHECK(!beginAhciTransfer(&transfer, &disk, ATA_READ, 0, 1));
    CHECK(!beginAhciReception(&transfer, &exec, &dma));
    CHECK(!depth && !transfer.dma);

    fail_at = 4;
    CHECK(beginAhciReception(&transfer, &exec, &dma));
    CHECK(!beginAhciReception(&transfer, &exec, &dma));
    CHECK(depth == 1 && ranges[0].data == allocation + 1024 && ranges[0].size == 256);
    CHECK(!beginAhciTransfer(&transfer, &disk, ATA_READ, 0, 129));
    CHECK(!beginAhciTransfer(&transfer, &disk, ATA_WRITE, 4095, 2));

    for (fail_at = 1; fail_at < 4; ++fail_at) {
        CHECK(!beginAhciTransfer(&transfer, &disk, ATA_READ, 0, 1));
        CHECK(depth == 1 && !transfer.active);
    }

    CHECK(beginAhciTransfer(&transfer, NULL, ATA_IDENTIFY, 0, 0));
    CHECK(!beginAhciTransfer(&transfer, &disk, ATA_WRITE, 0, 1));
    CHECK(!endAhciReception(&transfer));
    CHECK(depth == 4 && ranges[1].data == dma.command_table && ranges[1].flags == DMAF_ReadFromRAM);
    CHECK(ranges[2].data == dma.command_list && !ranges[2].flags);
    CHECK(ranges[3].data == dma.buffer && ranges[3].size == 512 && !ranges[3].flags);
    reported = 512;
    CHECK(endAhciTransfer(&transfer, 1));
    CHECK(!endAhciTransfer(&transfer, 1) && depth == 1);

    CHECK(beginAhciTransfer(&transfer, &disk, ATA_READ, 1, 128));
    CHECK(!endAhciTransfer(&transfer, 1) && depth == 1);
    CHECK(beginAhciTransfer(&transfer, &disk, ATA_WRITE, 8, 128));
    CHECK(ranges[3].flags == DMAF_ReadFromRAM && ranges[3].size == 65536);
    reported = 65536;
    CHECK(!endAhciTransfer(&transfer, 0) && depth == 1);

    CHECK(beginAhciTransfer(&transfer, &disk, ATA_FLUSH, 0, 0));
    reported = 0;
    CHECK(depth == 3 && endAhciTransfer(&transfer, 1));
    CHECK(endAhciReception(&transfer) && !depth);
    CHECK(!endAhciReception(&transfer));
    return 0;
}
