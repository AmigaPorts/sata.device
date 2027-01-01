/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/port.h"

#include <exec/execbase.h>
#include <interfaces/exec.h>
#include <interfaces/timer.h>
#include <stdlib.h>
#include <string.h>
#include <devices/scsidisk.h>

#define CHECK(test) do { if (!(test)) { return __LINE__; } } while (0)

enum {
    PORT_NUMBER = 2,
    PORT_BASE = 0x200,
    BAR_SIZE = 0x280
};

static uint8_t memory[AHCI_ALLOCATION_BYTES] __attribute__((aligned(1024)));
static uint32_t registers[BAR_SIZE / 4];
static uint32_t* const port = registers + PORT_BASE / 4;
static unsigned depth, writes, delays, clock_reads;
static ULONG ticks, tick_step = 1000;
static uint32_t stuck;
static int fail_delay, complete, short_read, error;
static enum { ON_DELAY, ON_ISSUE, ON_CLOCK, ON_STATUS } completion;

static void copyBytes(struct ExecIFace* self, CONST_APTR from, APTR to, ULONG bytes)
{
    (void)self;
    memcpy(to, from, bytes);
}

static void finishCommand(void)
{
    if (error) {
        port[PORT_IS / 4] = 1U << 30;
    }

    if (complete) {
        port[PORT_CI / 4] = 0;
        if (memory[AHCI_TABLE_OFFSET + 2] == 0xa0) {
            memory[4] = short_read ? 4 : memory[AHCI_TABLE_OFFSET + 5];
            memory[5] = short_read ? 0 : memory[AHCI_TABLE_OFFSET + 6];
        } else {
            memory[5] = short_read ? 1 : 2;
        }
    }
}

static uint32_t readRegister(void* context, uint32_t offset)
{
    if (context != registers || offset >= BAR_SIZE || offset % 4) {
        abort();
    }

    if (offset == PORT_BASE + PORT_IS && completion == ON_STATUS && port[PORT_CI / 4]) {
        finishCommand();
    }

    return registers[offset / 4];
}

static void writeRegister(void* context, uint32_t offset, uint32_t value)
{
    uint32_t old = readRegister(context, offset);
    ++writes;

    if (offset == HBA_IS || offset == PORT_BASE + PORT_IS || offset == PORT_BASE + PORT_SERR) {
        registers[offset / 4] &= ~value;
        return;
    }

    if (offset == PORT_BASE + PORT_CMD) {
        value |= old & stuck;
        if (!(value & CMD_LIST_ENABLE) && !(stuck & CMD_LIST_RUNNING)) {
            value &= ~CMD_LIST_RUNNING;
            port[PORT_CI / 4] = 0;
        }
    }

    registers[offset / 4] = value;

    if (offset == PORT_BASE + PORT_CI && value && completion == ON_ISSUE) {
        finishCommand();
    }
}

static ULONG start(struct ExecIFace* self, CONST_APTR data, ULONG size, ULONG flags)
{
    (void)self;
    (void)data;
    (void)size;
    (void)flags;
    ++depth;
    return 1;
}

static void end(struct ExecIFace* self, CONST_APTR data, ULONG size, ULONG flags)
{
    (void)self;
    (void)data;
    (void)size;
    (void)flags;

    if (!depth || port[PORT_CI / 4]) {
        abort();
    }

    --depth;
}

static ULONG clockRead(struct TimerIFace* self, struct EClockVal* value)
{
    (void)self;
    ++clock_reads;

    if (completion == ON_CLOCK && port[PORT_CI / 4]) {
        finishCommand();
    }

    value->ev_hi = 0;
    value->ev_lo = ticks;
    return 1000000;
}

static BYTE delay(struct ExecIFace* self, struct IORequest* req)
{
    (void)self;

    struct TimeRequest* timer = (void*)req;
    if (req->io_Command != TR_ADDREQUEST || timer->Time.Seconds || timer->Time.Microseconds != 1000) {
        abort();
    }

    ++delays;
    ticks += tick_step;

    if (completion == ON_DELAY) {
        finishCommand();
    }

    return fail_delay ? -1 : 0;
}

int main(void)
{
    static struct ExecIFace exec = {.StartDMA = start, .EndDMA = end, .DoIO = delay};
    static struct TimerIFace timer = {.ReadEClock = clockRead};
    struct TimeRequest request = {0};
    struct AhciInterrupts io = {.context = registers, .read = readRegister, .write = writeRegister};
    struct AhciPolledPort disk = {.registers = &io, .timer = &timer, .delay = &request};
    struct AhciDma dma;

    CHECK(initAhciDma(&dma, memory, sizeof(memory), 1024, 1023 + sizeof(memory)));
    registers[HBA_PI / 4] = 1U << PORT_NUMBER;
    CHECK(!preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    registers[HBA_GHC / 4] = 1U << 31;
    CHECK(!preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE - 1, NULL));
    CHECK(!preparePolledAhciPort(&disk, &exec, 1, BAR_SIZE, NULL));
    port[PORT_CI / 4] = 1;
    CHECK(!preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    port[PORT_CI / 4] = 0;
    port[PORT_SACT / 4] = 8;
    CHECK(!preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!writes && !depth);

    port[PORT_SACT / 4] = 0;
    struct AhciTimeout links = {0};
    port[PORT_SSTS / 4] = 3;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, &links));
    port[PORT_SSTS / 4] = 0;
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(!depth && !port[PORT_CLB / 4] && !port[PORT_FB / 4]);

    // Detection continues while a previous drive is identified. Check
    // the link even when that work has used up the shared deadline.
    ticks += 998000;
    CHECK(!preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, &links));
    CHECK(delays == 2);
    port[PORT_SSTS / 4] = 3;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, &links));
    CHECK(delays == 2);
    delays = 0;
    port[PORT_CMD / 4] = 0x10;
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(!depth && !port[PORT_CLB / 4] && !port[PORT_FB / 4]);

    port[PORT_CMD / 4] = 0;
    port[PORT_SIG / 4] = 0x101;
    memory[AHCI_DATA_OFFSET + 99] = 3;
    memory[AHCI_DATA_OFFSET + 121] = 16;
    complete = 1;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(startPolledAhciPort(&disk, &exec, &dma));
    CHECK(disk.identity.sectors == 4096 && depth == 1 && delays == 1);
    CHECK(!port[PORT_IE / 4] && port[PORT_CLB / 4] == dma.bus);
    CHECK(commandPolledAhci(&disk, ATA_READ, 4095, 1));
    CHECK(delays == 2);

    completion = ON_ISSUE;
    clock_reads = 0;
    CHECK(commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(!clock_reads && delays == 2 && depth == 1 && !disk.transfer.active);

    completion = ON_CLOCK;
    CHECK(commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(clock_reads && delays == 2 && depth == 1 && !disk.transfer.active);

    // The slot can clear after the first busy sample, before the driver
    // has read the error status. Do not lose a millisecond to that race.
    completion = ON_STATUS;
    CHECK(commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(delays == 2 && depth == 1 && !disk.transfer.active);

    completion = ON_DELAY;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 4095, 2));
    port[PORT_CMD / 4] &= ~1U;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 0, 1));
    port[PORT_CMD / 4] |= 1;
    short_read = 1;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(depth == 1 && !disk.transfer.active);

    completion = ON_ISSUE;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(depth == 1 && !disk.transfer.active);

    short_read = 0;
    error = 1;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(!depth && !disk.running && !port[PORT_CLB / 4]);

    completion = ON_DELAY;
    error = 0;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(startPolledAhciPort(&disk, &exec, &dma));
    complete = 0;
    error = 1;
    stuck = CMD_LIST_RUNNING;
    port[PORT_CMD / 4] |= CMD_LIST_RUNNING;
    delays = 0;
    CHECK(!commandPolledAhci(&disk, ATA_READ, 0, 1));
    CHECK(delays == 501 && !disk.running && depth == 4 && disk.transfer.active);
    CHECK(port[PORT_CLB / 4] == dma.bus && port[PORT_CI / 4] == 1);

    // Even when idle, an engine that ignored a disable write still owns its buffers.
    port[PORT_CMD / 4] = CMD_LIST_ENABLE | CMD_FIS_ENABLE;
    stuck = CMD_LIST_ENABLE;
    CHECK(!closePolledAhciPort(&disk));
    CHECK(depth == 4 && disk.transfer.active && port[PORT_CLB / 4] == dma.bus);

    stuck = CMD_FIS_ENABLE;
    CHECK(!closePolledAhciPort(&disk));
    CHECK(depth == 4 && disk.transfer.active && port[PORT_FB / 4] == dma.bus + AHCI_FIS_OFFSET);

    stuck = 0;
    CHECK(closePolledAhciPort(&disk) && !depth && !disk.transfer.dma);
    CHECK(closePolledAhciPort(&disk));

    error = 0;
    fail_delay = 1;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(!depth && !disk.running);

    fail_delay = 0;
    delays = 0;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(delays == 30000 && !depth && !disk.running);

    // A late wakeup exhausts the deadline even with retries remaining.
    tick_step = 30000000;
    delays = 0;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(delays == 1 && !depth && !disk.running);

    // A stalled clock still has a finite sleep budget.
    tick_step = 0;
    delays = 0;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(delays == 30000 && !depth && !disk.running);
    // A CD on a separate port must never take the disk read/write path.
    completion = ON_ISSUE;
    complete = 1;
    exec.CopyMem = copyBytes;
    port[PORT_SIG / 4] = SIGNATURE_ATAPI;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(!startPolledAhciPort(&disk, &exec, &dma));
    CHECK(!disk.running && !depth);
    memory[AHCI_DATA_OFFSET] = 0xc0;
    memory[AHCI_DATA_OFFSET + 1] = 0x85;
    CHECK(preparePolledAhciPort(&disk, &exec, PORT_NUMBER, BAR_SIZE, NULL));
    CHECK(startPolledAhciPort(&disk, &exec, &dma));
    CHECK(disk.media.packet && (port[PORT_CMD / 4] & CMD_ATAPI));
    CHECK(!commandPolledAhci(&disk, ATA_WRITE, 0, 1));
    UBYTE inquiry[12] = {0x12, 0, 0, 0, 8};
    UBYTE reply[8] = {0};
    ULONG bytes;
    memory[AHCI_DATA_OFFSET] = 5;
    CHECK(!disk.media.packet(&disk, inquiry, reply, sizeof(reply), &bytes));
    CHECK(bytes == sizeof(reply) && reply[0] == 5 && depth == 1);
    CHECK(memory[AHCI_TABLE_OFFSET + 64] == 0x12);

    static UBYTE sectors[31 * CD_SECTOR];
    UBYTE read_cd[12] = {0x28, 0, 0, 0, 0, 16, 0, 0, 31};
    CHECK(disk.media.read_limit == 31);
    memory[AHCI_DATA_OFFSET + sizeof(sectors) - 1] = 0x42;
    CHECK(!disk.media.packet(&disk, read_cd, sectors, sizeof(sectors), &bytes));
    CHECK(bytes == sizeof(sectors) && sectors[sizeof(sectors) - 1] == 0x42 && depth == 1);
    CHECK(memory[AHCI_TABLE_OFFSET + 72] == 31 && memory[AHCI_TABLE_OFFSET + 6] == 0xf8);
    CHECK(memory[AHCI_TABLE_OFFSET + 140] == 0xff && memory[AHCI_TABLE_OFFSET + 141] == 0xf7);
    CHECK(disk.media.packet(&disk, read_cd, sectors, AHCI_BUFFER_BYTES, &bytes) != 0);
    CHECK(!bytes && depth == 1);

    short_read = 1;
    CHECK(!disk.media.packet(&disk, inquiry, reply, sizeof(reply), &bytes));
    CHECK(bytes == 4 && depth == 1);
    error = 1;
    port[PORT_TFD / 4] = 1;
    CHECK(disk.media.packet(&disk, inquiry, reply, sizeof(reply), &bytes) == HFERR_BadStatus);
    CHECK(!bytes && disk.running && depth == 1);
    error = 0;
    port[PORT_TFD / 4] = 0;
    CHECK(!disk.media.packet(&disk, inquiry, reply, sizeof(reply), &bytes));
    CHECK(closePolledAhciPort(&disk) && !depth);
    return 0;
}
