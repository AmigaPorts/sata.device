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

#define PORT_ERRORS 0x79000010UL
#define PORT_INTERRUPTS (PORT_ERRORS | 0x0040004fUL)

static inline uint32_t ahciPortOffset(unsigned number)
{
    return 0x100 + number * 0x80;
}
