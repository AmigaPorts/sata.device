/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_dma.h"

int initAhciDma(struct AhciDma* dma, uint8_t* memory, uint32_t size, uint32_t first, uint32_t last)
{
    if (!dma || !memory || !first || !size || last < first || last - first != size - 1) {
        return 0;
    }

    uint32_t adjustment = (0U - first) & 1023;

    if (size < adjustment + AHCI_DATA_OFFSET + AHCI_BUFFER_BYTES) {
        return 0;
    }

    dma->command_list = memory + adjustment;
    dma->command_table = dma->command_list + AHCI_TABLE_OFFSET;
    dma->buffer = dma->command_list + AHCI_DATA_OFFSET;
    dma->bus = first + adjustment;

    return 1;
}

int prepareAhciDma(struct AhciDma* dma, const uint8_t fis[20], int write, uint32_t bytes)
{
    if (!dma || !dma->bus || bytes > AHCI_BUFFER_BYTES) {
        return 0;
    }

    struct AhciRegion region = {dma->bus + AHCI_DATA_OFFSET, bytes};

    return buildAhciCommand(dma->command_list, dma->command_table, AHCI_TABLE_BYTES,
        dma->bus + AHCI_TABLE_OFFSET, 0, fis, write, &region, bytes ? 1 : 0);
}

uint32_t ahciTransferred(const struct AhciDma* dma)
{
    // PRDBC is written by the controller. Read only after DMA completion.
    const uint8_t* count = dma->command_list + 4;

    return (uint32_t)count[0] | (uint32_t)count[1] << 8 | (uint32_t)count[2] << 16 | (uint32_t)count[3] << 24;
}

int prepareAhciPacket(struct AhciDma* dma, const uint8_t* cdb, uint32_t bytes)
{
    uint8_t fis[20] = {0x27, 0x80, 0xa1};

    if (!cdb) {
        return bytes == 512 && prepareAhciDma(dma, fis, 0, bytes);
    }

    if (bytes > AHCI_PACKET_BYTES || (bytes & 1)) {
        return 0;
    }

    fis[2] = 0xa0; // PACKET
    fis[3] = bytes ? 1 : 0;
    fis[5] = bytes;
    fis[6] = bytes >> 8;

    if (!prepareAhciDma(dma, fis, 0, bytes)) {
        return 0;
    }

    dma->command_list[0] |= 1U << 5;
    for (unsigned i = 0; i < 12; ++i) {
        dma->command_table[64 + i] = cdb[i];
    }

    return 1;
}

int identifyAhciOptical(const uint8_t data[512])
{
    // Removable CD/DVD, 12-byte packets, DMA supported.
    if (!data || data[1] != 0x85 || (data[0] & 0x83) != 0x80 || !(data[99] & 1)) {
        return 0;
    }

    if (data[510] == 0xa5) {
        uint8_t sum = 0;
        for (unsigned i = 0; i < 512; ++i) {
            sum += data[i];
        }
        return sum == 0;
    }
    return 1;
}
