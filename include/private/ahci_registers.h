/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include <stdint.h>

enum {
    HBA_CAP = 0,
    HBA_GHC = 4,
    HBA_IS = 8,
    HBA_PI = 12,
    HBA_VS = 16,
    HBA_CAP2 = 36,
    HBA_BOHC = 40,
    PORT_CLB = 0,
    PORT_CLBU = 4,
    PORT_FB = 8,
    PORT_FBU = 12,
    PORT_IS = 16,
    PORT_IE = 20,
    PORT_CMD = 24,
    PORT_TFD = 32,
    PORT_SIG = 36,
    PORT_SSTS = 40,
    PORT_SCTL = 44,
    PORT_SERR = 48,
    PORT_SACT = 52,
    PORT_CI = 56
};

enum {
    PCI_COMMAND = 4,
    PCI_MEMORY = 2,
    PCI_MASTER = 4,
    HBA_RESET = 1,
    HBA_INTERRUPTS = 2,
    HBA_AHCI = 0x80000000U,
    SIGNATURE_ATA = 0x00000101,
    SIGNATURE_ATAPI = 0xeb140101U,
    CMD_ATAPI = 1U << 24,
    CMD_LIST_ENABLE = 1,
    CMD_FIS_ENABLE = 0x10,
    CMD_FIS_RUNNING = 0x4000,
    CMD_LIST_RUNNING = 0x8000,
    BIOS_OWNED = 1,
    OS_OWNED = 2,
    OWNERSHIP_CHANGED = 8,
    BIOS_BUSY = 16
};

#define PORT_ERRORS 0x79000010UL
#define PORT_INTERRUPTS (PORT_ERRORS | 0x0040004fUL)

static inline uint32_t ahciPortOffset(unsigned number)
{
    return 0x100 + number * 0x80;
}
