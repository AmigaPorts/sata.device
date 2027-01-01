/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "ata.h"

#define AHCI_BUFFER_BYTES 65536UL
#define AHCI_ALLOCATION_BYTES (AHCI_BUFFER_BYTES + 4096UL)
// The PACKET byte count must fit the two FIS bytes and be even.
#define AHCI_PACKET_BYTES 0xfffeUL

enum {
    AHCI_FIS_OFFSET = 1024,
    AHCI_TABLE_OFFSET = 1280,
    AHCI_TABLE_BYTES = 256,
    AHCI_DATA_OFFSET = 2048
};

struct AhciDma {
    uint8_t* command_list;
    uint8_t* command_table;
    uint8_t* buffer;
    uint32_t bus;
};

// The PCI allocator guarantees a pinned, contiguous range. Verify the device's
// translation at both ends before placing the command list on a 1 KiB boundary.
int initAhciDma(struct AhciDma* dma, uint8_t* memory, uint32_t size, uint32_t first, uint32_t last);
int prepareAhciDma(struct AhciDma* dma, const uint8_t fis[20], int write, uint32_t bytes);
uint32_t ahciTransferred(const struct AhciDma* dma);

// A null CDB selects IDENTIFY PACKET DEVICE. Otherwise issue a read-only
// 12-byte ATAPI packet with an even-sized DMA buffer.
int prepareAhciPacket(struct AhciDma* dma, const uint8_t* cdb, uint32_t bytes);
int identifyAhciOptical(const uint8_t data[512]);
