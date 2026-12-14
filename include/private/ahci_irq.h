/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "ahci_registers.h"

// Offsets are relative to BAR5. The PCI accessors transfer native integers.
struct AhciInterrupts {
    void* context;
    uint32_t (*read)(void* context, uint32_t offset);
    void (*write)(void* context, uint32_t offset, uint32_t value);
    volatile uint32_t pending[32];
};

// The owner validates implemented ports against the BAR size before enabling
// delivery. Clear pending[port] under interrupt exclusion before each command.
uint32_t acknowledgeAhciInterrupt(struct AhciInterrupts* interrupts, uint32_t implemented);
