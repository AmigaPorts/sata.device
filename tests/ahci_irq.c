/* SPDX-License-Identifier: MPL-2.0 */
#include "ahci_irq.h"

#define CHECK(test) do { if (!(test)) { return __LINE__; } } while (0)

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

int main(void)
{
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
