/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_dma.h"

#define CHECK(test) do { if (!(test)) { return __LINE__; } } while (0)

static uint8_t allocation[AHCI_ALLOCATION_BYTES];

int main(void)
{
    struct AhciDma dma = {0};
    uint8_t fis[20];

    for (unsigned offset = 0; offset < 1024; ++offset) {
        uint32_t first = 0x02000000 + offset;
        uint32_t adjustment = (0U - first) & 1023;
        uint32_t size = adjustment + AHCI_DATA_OFFSET + AHCI_BUFFER_BYTES;

        CHECK(!initAhciDma(&dma, allocation, size - 1, first, first + size - 2));
        CHECK(!initAhciDma(&dma, allocation, size, first, first + size));
        CHECK(initAhciDma(&dma, allocation, size, first, first + size - 1));
        CHECK(dma.bus == first + adjustment);
        CHECK(!(dma.bus & 1023));
        CHECK(dma.command_list == allocation + adjustment);
        CHECK(dma.command_table == allocation + adjustment + 1280);
        CHECK(dma.buffer == allocation + adjustment + 2048);
    }

    CHECK(!initAhciDma(&dma, allocation, sizeof(allocation), 0xffff0000, 0x00000fff));
    CHECK(!initAhciDma(&dma, allocation, sizeof(allocation), 0, sizeof(allocation) - 1));
    CHECK(initAhciDma(&dma, allocation, sizeof(allocation), 0xfffef000, 0xffffffff));
    CHECK(buildAtaFis(fis, ATA_IDENTIFY, NULL, 0, 0));
    CHECK(!prepareAhciDma(&dma, fis, 0, AHCI_BUFFER_BYTES + 2));
    CHECK(prepareAhciDma(&dma, fis, 0, 512));
    CHECK(dma.command_list[0] == 5 && dma.command_list[2] == 1);
    CHECK(dma.command_table[2] == 0xec);
    CHECK(dma.command_table[128] == 0 && dma.command_table[129] == 0xf8);
    CHECK(dma.command_table[130] == 0xfe && dma.command_table[131] == 0xff);
    CHECK(dma.command_table[140] == 0xff && dma.command_table[141] == 1);
    CHECK(!ahciTransferred(&dma));
    dma.command_list[6] = 1;
    CHECK(ahciTransferred(&dma) == AHCI_BUFFER_BYTES);

    struct AtaIdentity disk = {.sector_bytes = 512, .sectors = 4096, .lba48 = 1, .flush_command = 0xea};
    CHECK(buildAtaFis(fis, ATA_WRITE, &disk, 1, 128));
    CHECK(prepareAhciDma(&dma, fis, 1, AHCI_BUFFER_BYTES));
    CHECK(dma.command_list[0] == 0x45 && dma.command_table[2] == 0x35);
    CHECK(!ahciTransferred(&dma));
    CHECK(buildAtaFis(fis, ATA_FLUSH, &disk, 0, 0));
    CHECK(prepareAhciDma(&dma, fis, 0, 0));
    CHECK(!dma.command_list[2] && dma.command_table[2] == 0xea);
    uint8_t cdb[12] = {0x28, 0, 0, 0, 0, 16, 0, 0, 1};
    CHECK(!prepareAhciPacket(&dma, NULL, 0));
    CHECK(prepareAhciPacket(&dma, NULL, 512));
    CHECK(dma.command_list[0] == 5 && dma.command_table[2] == 0xa1);
    CHECK(!prepareAhciPacket(&dma, cdb, 65536));
    CHECK(!prepareAhciPacket(&dma, cdb, 3));
    CHECK(prepareAhciPacket(&dma, cdb, 2048));
    CHECK(dma.command_list[0] == 0x25 && dma.command_list[2] == 1);
    CHECK(dma.command_table[2] == 0xa0 && dma.command_table[3] == 1);
    CHECK(!dma.command_table[5] && dma.command_table[6] == 8);
    CHECK(dma.command_table[64] == 0x28 && dma.command_table[69] == 16 && dma.command_table[72] == 1);
    CHECK(dma.command_table[140] == 0xff && dma.command_table[141] == 7);
    cdb[0] = 0;
    CHECK(prepareAhciPacket(&dma, cdb, 0));
    CHECK(!dma.command_list[2] && !dma.command_table[3]);

    uint8_t identify[512] = {0x80, 0x85};
    CHECK(!identifyAhciOptical(identify));
    identify[99] = 1;
    CHECK(identifyAhciOptical(identify));
    identify[510] = 0xa5;
    CHECK(!identifyAhciOptical(identify));
    identify[510] = 0;
    identify[1] = 0x80;
    CHECK(!identifyAhciOptical(identify));
    return 0;
}
