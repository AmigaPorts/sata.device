/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_irq.h"

uint32_t acknowledgeAhciInterrupt(struct AhciInterrupts* interrupts, uint32_t implemented)
{
    uint32_t pending = interrupts->read(interrupts->context, HBA_IS) & implemented;

    if (!pending) {
        return 0;
    }

    // Both registers are write-one-to-clear. Preserve unrelated causes and
    // latch each port's errors before acknowledging the controller summary.
    for (uint32_t ports = pending; ports; ports &= ports - 1) {
        unsigned number = __builtin_ctz(ports);
        uint32_t offset = ahciPortOffset(number) + PORT_IS;
        uint32_t status = interrupts->read(interrupts->context, offset);

        interrupts->pending[number] |= status;
        interrupts->write(interrupts->context, offset, status);
    }

    interrupts->write(interrupts->context, HBA_IS, pending);

    return pending;
}
