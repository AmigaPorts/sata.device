/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_irq.h"

int ahciOwnershipHeld(const struct AhciInterrupts* registers)
{
    if (!registers->check_ownership) {
        return 1;
    }

    uint32_t ownership = registers->read(registers->context, HBA_BOHC);

    return (ownership & (BIOS_OWNED | OS_OWNED | BIOS_BUSY)) == OS_OWNED;
}

int ahciPortIdle(const struct AhciInterrupts* registers, unsigned number)
{
    uint32_t base = ahciPortOffset(number);

    return !registers->read(registers->context, base + PORT_CI) &&
        !registers->read(registers->context, base + PORT_SACT);
}

static int sameHandoff(const struct AhciInterrupts* registers, uint32_t ports, uint32_t control)
{
    const uint32_t mask = HBA_AHCI | HBA_INTERRUPTS | HBA_RESET;

    return registers->read(registers->context, HBA_PI) == ports &&
        (registers->read(registers->context, HBA_GHC) & mask) == (control & mask) &&
        ahciOwnershipHeld(registers);
}

uint32_t prepareAhciPorts(const struct AhciInterrupts* registers, uint32_t bar_bytes)
{
    if (bar_bytes < ahciPortOffset(1)) {
        return 0;
    }

    uint32_t control = registers->read(registers->context, HBA_GHC);
    if ((control & HBA_RESET) || !ahciOwnershipHeld(registers)) {
        return 0;
    }

    if (!(control & HBA_AHCI)) {
        registers->write(registers->context, HBA_GHC, HBA_AHCI);
        control = registers->read(registers->context, HBA_GHC);
        if ((control & (HBA_AHCI | HBA_RESET)) != HBA_AHCI) {
            return 0;
        }
    }

    // PI can be sparse. Check the end of the highest implemented port
    // before reading any port through a truncated BAR.
    uint32_t ports = registers->read(registers->context, HBA_PI);
    if (!ports || ahciPortOffset(32 - __builtin_clz(ports)) > bar_bytes) {
        return 0;
    }

    // Validate all ports before touching any command engine. A firmware
    // request still in flight must not be aborted or given new DMA buffers.
    for (uint32_t remaining = ports; remaining; remaining &= remaining - 1) {
        if (!ahciPortIdle(registers, __builtin_ctz(remaining))) {
            return 0;
        }
    }

    // A reset or firmware transition during the scan invalidates the
    // sampled ports even if interrupt delivery was already disabled.
    if (!sameHandoff(registers, ports, control)) {
        return 0;
    }

    if (control & HBA_INTERRUPTS) {
        registers->write(registers->context, HBA_GHC, HBA_AHCI);
        if (!sameHandoff(registers, ports, HBA_AHCI)) {
            return 0;
        }
    }

    return ports;
}

int beginAhciShutdown(const struct AhciInterrupts* registers, uint32_t implemented)
{
    uint32_t control = registers->read(registers->context, HBA_GHC);

    if (!implemented || (control & (HBA_AHCI | HBA_RESET)) != HBA_AHCI ||
        !sameHandoff(registers, implemented, control)) {
        return 0;
    }

    if (control & HBA_INTERRUPTS) {
        registers->write(registers->context, HBA_GHC, control & ~HBA_INTERRUPTS);
        return sameHandoff(registers, implemented, HBA_AHCI);
    }

    return 1;
}

int ahciPortsStopped(const struct AhciInterrupts* registers, uint32_t implemented)
{
    const uint32_t engines = CMD_LIST_ENABLE | CMD_LIST_RUNNING | CMD_FIS_ENABLE | CMD_FIS_RUNNING;
    const uint32_t control = HBA_AHCI | HBA_INTERRUPTS | HBA_RESET;

    if (!implemented || registers->read(registers->context, HBA_PI) != implemented ||
        (registers->read(registers->context, HBA_GHC) & control) != HBA_AHCI) {
        return 0;
    }

    // An earlier port may have changed while a later engine was stopping
    // or the interrupt server was being installed.
    for (uint32_t ports = implemented; ports; ports &= ports - 1) {
        unsigned number = __builtin_ctz(ports);
        uint32_t base = ahciPortOffset(number);

        if ((registers->read(registers->context, base + PORT_CMD) & engines) ||
            !ahciPortIdle(registers, number)) {
            return 0;
        }
    }

    // Both sides of the PCI master request depend on the complete
    // handoff still being valid after the last queue read.
    return sameHandoff(registers, implemented, HBA_AHCI);
}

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
