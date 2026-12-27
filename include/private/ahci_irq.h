/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "ahci_registers.h"

// Offsets are relative to BAR5. The PCI accessors transfer native integers.
struct AhciInterrupts {
    void* context;
    uint32_t (*read)(void* context, uint32_t offset);
    void (*write)(void* context, uint32_t offset, uint32_t value);
    volatile uint32_t pending[32];
    int check_ownership;
};

// Only HBAs advertising CAP2.BOH have an ownership semaphore.
int ahciOwnershipHeld(const struct AhciInterrupts* registers);

// The port must be implemented and within BAR5. Recheck immediately
// before stopping an inherited engine. Clearing ST also clears CI and SACT.
int ahciPortIdle(const struct AhciInterrupts* registers, unsigned number);

// After firmware handoff, check all implemented ports before stopping any
// engine. Return their mask with interrupt delivery disabled, or zero on failure.
uint32_t prepareAhciPorts(const struct AhciInterrupts* registers, uint32_t bar_bytes);

// Mask delivery on a configured controller before stopping its engines.
int beginAhciShutdown(const struct AhciInterrupts* registers, uint32_t implemented);

// Recheck the previously validated set of ports immediately before
// requesting bus mastering. The caller has stopped all their engines.
int ahciPortsStopped(const struct AhciInterrupts* registers, uint32_t implemented);

// Clear pending[port] under interrupt exclusion before each command.
uint32_t acknowledgeAhciInterrupt(struct AhciInterrupts* interrupts, uint32_t implemented);
