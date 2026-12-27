/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_irq.h"

// A hosted exit status retains only eight bits. Line 256 must fail too.
#define CHECK(test) do { if (!(test)) { return 1 + (__LINE__ - 1) % 255; } } while (0)

struct TestController {
    uint32_t summary, status[32];
    unsigned reads, writes;
    int failed;
};

static uint32_t readRegister(void* context, uint32_t offset)
{
    struct TestController* controller = context;

    ++controller->reads;

    if (offset == 8) {
        return controller->summary;
    }

    if (offset == 0x110 || offset == 0x1090) {
        return controller->status[offset == 0x110 ? 0 : 31];
    }

    controller->failed = 1;
    return 0;
}

static void writeRegister(void* context, uint32_t offset, uint32_t value)
{
    struct TestController* controller = context;

    ++controller->writes;

    if (offset == 8) {
        if (controller->status[0] || controller->status[31] || (value & 2)) {
            controller->failed = 1;
        }

        controller->summary &= ~value;
    } else if (offset == 0x110 || offset == 0x1090) {
        uint32_t* status = &controller->status[offset == 0x110 ? 0 : 31];

        if (value != *status) {
            controller->failed = 1;
        }

        *status &= ~value;
    } else {
        controller->failed = 1;
    }
}

struct Handoff {
    uint32_t control, ports, busy, command, ownership;
    unsigned reads, writes, ownership_reads;
    uint32_t change_control, change_ports, change_owner;
    int on_disable;
    int ignore, failed;
};

static void changeHandoff(struct Handoff* hba)
{
    hba->control ^= hba->change_control;
    hba->ports ^= hba->change_ports;
    hba->ownership ^= hba->change_owner;
}

static uint32_t readHandoff(void* context, uint32_t offset)
{
    struct Handoff* hba = context;

    switch (offset) {
    case HBA_GHC:
        return hba->control;
    case HBA_PI:
        return hba->ports;
    case HBA_BOHC:
        ++hba->ownership_reads;
        return hba->ownership;
    case 0x100 + PORT_CMD:
        return 6;
    case 0x1080 + PORT_CMD:
        return hba->command;
    case 0x100 + PORT_CI:
    case 0x100 + PORT_SACT:
    case 0x1080 + PORT_CI:
    case 0x1080 + PORT_SACT:
        ++hba->reads;
        if (offset == 0x1080 + PORT_SACT && !hba->on_disable) {
            changeHandoff(hba);
        }

        return offset == hba->busy ? UINT32_C(0x80000000) : 0;
    default:
        hba->failed = 1;
        return UINT32_MAX;
    }
}

static void writeHandoff(void* context, uint32_t offset, uint32_t value)
{
    struct Handoff* hba = context;

    ++hba->writes;
    if (offset != HBA_GHC || value != UINT32_C(0x80000000)) {
        hba->failed = 1;
    }
    if (!hba->ignore) {
        hba->control = value;
    }

    if (hba->on_disable) {
        changeHandoff(hba);
    }
}

static int testChangedHandoff(void)
{
    const struct Handoff changes[] = {
        { .change_ports = 1 },
        { .change_control = HBA_RESET },
        { .change_control = HBA_AHCI },
        { .change_control = HBA_INTERRUPTS },
        { .change_owner = OS_OWNED },
        { .change_owner = BIOS_OWNED },
        { .change_owner = BIOS_BUSY }
    };
    struct Handoff hba;
    struct AhciInterrupts io = {
        .context = &hba, .read = readHandoff, .write = writeHandoff, .check_ownership = 1
    };

    // Sample a change on the last queue read with interrupts off or on,
    // then repeat during the interrupt disable write.
    for (unsigned phase = 0; phase < 3; ++phase) {
        for (unsigned change = 0; change < sizeof(changes) / sizeof(changes[0]); ++change) {
            hba = changes[change];
            hba.control = HBA_AHCI | (phase ? HBA_INTERRUPTS : 0);
            hba.ports = UINT32_C(0x80000001);
            hba.ownership = OS_OWNED;
            hba.on_disable = phase == 2;

            CHECK(!prepareAhciPorts(&io, 0x1100));
            CHECK(!hba.failed && hba.reads == 4 && hba.writes == (phase == 2));
        }
    }

    // The stopped-engine check runs on both sides of pci_set_master.
    // Change the global state as the last port's queue is sampled.
    for (unsigned change = 0; change < sizeof(changes) / sizeof(changes[0]); ++change) {
        hba = changes[change];
        hba.control = HBA_AHCI;
        hba.ports = UINT32_C(0x80000001);
        hba.ownership = OS_OWNED;

        CHECK(!ahciPortsStopped(&io, hba.ports));
        CHECK(!hba.failed && hba.reads == 4 && !hba.writes);

        hba = changes[change];
        hba.control = HBA_AHCI | HBA_INTERRUPTS;
        hba.ports = UINT32_C(0x80000001);
        hba.ownership = OS_OWNED;
        hba.on_disable = 1;

        CHECK(!beginAhciShutdown(&io, hba.ports));
        CHECK(!hba.failed && !hba.reads && hba.writes == 1);
    }

    return 0;
}

static int testHandoff(void)
{
    const uint32_t ports = UINT32_C(0x80000001);
    const uint32_t enabled = UINT32_C(0x80000002);
    struct Handoff hba = { .control = enabled, .ports = ports };
    struct AhciInterrupts io = { .context = &hba, .read = readHandoff, .write = writeHandoff };

    CHECK(!beginAhciShutdown(&io, 0));
    CHECK(!beginAhciShutdown(&io, 1));
    hba.control |= HBA_RESET;
    CHECK(!beginAhciShutdown(&io, ports));
    CHECK(!hba.writes);

    hba.control = enabled;
    hba.ignore = 1;
    CHECK(!beginAhciShutdown(&io, ports));
    hba.ignore = 0;
    CHECK(beginAhciShutdown(&io, ports));
    CHECK(beginAhciShutdown(&io, ports));
    CHECK(!hba.failed && !hba.ownership_reads && hba.writes == 2 && hba.control == HBA_AHCI);
    hba = (struct Handoff){ .control = enabled, .ports = ports };

    // Every truncated port map must fail before reading even port 0.
    for (unsigned i = 0; i < 32; ++i) {
        hba.ports = 1 | (UINT32_C(1) << i);
        CHECK(!prepareAhciPorts(&io, 0x100 + 0x80 * (i + 1) - 1));
        CHECK(!hba.reads && !hba.writes && !hba.failed);
    }

    hba.ports = 0;
    CHECK(!prepareAhciPorts(&io, 0x1100));
    CHECK(!hba.reads && !hba.writes && !hba.failed);
    hba.ports = ports;

    hba.busy = 0x1080 + PORT_CI;
    CHECK(!prepareAhciPorts(&io, 0x1100));
    hba.busy = 0x1080 + PORT_SACT;
    CHECK(!prepareAhciPorts(&io, 0x1100));
    CHECK(hba.control == enabled && !hba.writes && !hba.failed);

    hba.busy = 0;
    hba.control = enabled | 1;
    CHECK(!prepareAhciPorts(&io, 0x1100) && !hba.writes);
    hba.control = enabled;
    hba.ignore = 1;
    CHECK(!prepareAhciPorts(&io, 0x1100) && hba.control == enabled);
    hba.ignore = 0;
    hba.reads = 0;
    CHECK(prepareAhciPorts(&io, 0x1100) == ports);
    CHECK(hba.reads == 4 && hba.control == (enabled & ~2U) && !hba.failed);

    unsigned writes = hba.writes;
    CHECK(ahciPortIdle(&io, 0) && ahciPortIdle(&io, 31));
    hba.busy = 0x1080 + PORT_CI;
    CHECK(ahciPortIdle(&io, 0) && !ahciPortIdle(&io, 31));
    hba.busy = 0x100 + PORT_SACT;
    CHECK(!ahciPortIdle(&io, 0) && ahciPortIdle(&io, 31));
    hba.busy = 0;

    CHECK(ahciPortsStopped(&io, ports));
    CHECK(!ahciPortsStopped(&io, 0));
    CHECK(!ahciPortsStopped(&io, 1));

    // Firmware can leave FIS reception enabled on an otherwise idle port.
    const uint32_t active[] = {CMD_LIST_ENABLE, CMD_LIST_RUNNING, CMD_FIS_ENABLE,
        CMD_FIS_RUNNING, 0x4014, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(active) / sizeof(active[0]); ++i) {
        hba.command = active[i];
        CHECK(!ahciPortsStopped(&io, ports));
    }

    hba.command = 0;
    hba.busy = 0x100 + PORT_CI;
    CHECK(!ahciPortsStopped(&io, ports));
    hba.busy = 0x1080 + PORT_SACT;
    CHECK(!ahciPortsStopped(&io, ports));
    hba.busy = 0;
    hba.control = HBA_AHCI | HBA_RESET;
    CHECK(!ahciPortsStopped(&io, ports));
    hba.control = enabled;
    CHECK(!ahciPortsStopped(&io, ports));
    hba.control = 0;
    CHECK(!ahciPortsStopped(&io, ports));
    CHECK(!hba.ownership_reads);

    io.check_ownership = 1;
    hba.control = HBA_AHCI;
    const uint32_t lost[] = {0, OS_OWNED | BIOS_OWNED, OS_OWNED | BIOS_BUSY, UINT32_MAX};

    for (unsigned i = 0; i < sizeof(lost) / sizeof(lost[0]); ++i) {
        hba.ownership = lost[i];
        CHECK(!prepareAhciPorts(&io, 0x1100));
        CHECK(!ahciOwnershipHeld(&io));
        CHECK(!ahciPortsStopped(&io, ports));
        CHECK(!beginAhciShutdown(&io, ports));
    }

    hba.ownership = OS_OWNED | OWNERSHIP_CHANGED;
    CHECK(prepareAhciPorts(&io, 0x1100) == ports);
    CHECK(ahciOwnershipHeld(&io));
    CHECK(ahciPortsStopped(&io, ports));
    CHECK(!hba.failed && hba.writes == writes);
    return 0;
}

int main(void)
{
    int result = testChangedHandoff();
    if (result) {
        return result;
    }

    result = testHandoff();
    if (result) {
        return result;
    }

    struct TestController controller = { .summary = 2 };
    struct AhciInterrupts interrupts = {
        .context = &controller,
        .read = readRegister,
        .write = writeRegister
    };

    const uint32_t implemented = UINT32_C(0x80000001);

    CHECK(!acknowledgeAhciInterrupt(&interrupts, implemented));
    CHECK(controller.reads == 1 && !controller.writes);

    controller.summary |= implemented;
    controller.status[0] = 3;
    controller.status[31] = 0x40000000;

    CHECK(acknowledgeAhciInterrupt(&interrupts, implemented) == implemented);
    CHECK(controller.summary == 2 && controller.reads == 4 && controller.writes == 3);
    CHECK(interrupts.pending[0] == 3 && !interrupts.pending[1]);
    CHECK(interrupts.pending[31] & PORT_ERRORS);

    // A second notification before the worker runs must preserve the error.
    controller.summary |= UINT32_C(0x80000000);
    controller.status[31] = 1;

    CHECK(acknowledgeAhciInterrupt(&interrupts, implemented) == UINT32_C(0x80000000));
    CHECK(interrupts.pending[31] == 0x40000001);
    CHECK(controller.summary == 2 && controller.writes == 5 && !controller.failed);

    return 0;
}
