/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/port.h"

#include <exec/execbase.h>
#include <interfaces/exec.h>
#include <interfaces/timer.h>

enum {
    CMD_LIST_ENABLE = 1,
    CMD_FIS_ENABLE = 0x10,
    CMD_FIS_RUNNING = 0x4000,
    CMD_LIST_RUNNING = 0x8000,
    TASK_BUSY = 0x88,
    TASK_ERROR = 0x21
};

static uint32_t readPort(struct AhciPolledPort* port, uint32_t offset)
{
    struct AhciInterrupts* io = port->registers;

    return io->read(io->context, ahciPortOffset(port->number) + offset);
}

static void writePort(struct AhciPolledPort* port, uint32_t offset, uint32_t value)
{
    struct AhciInterrupts* io = port->registers;

    io->write(io->context, ahciPortOffset(port->number) + offset, value);
}

static uint64_t timeoutTicks(struct TimerIFace* timer, struct AhciTimeout* timeout, unsigned milliseconds)
{
    if (!timeout->frequency) {
        struct EClockVal start;
        timeout->frequency = timer->ReadEClock(&start);
        timeout->start = ((uint64_t)start.ev_hi << 32) | start.ev_lo;
    }

    return ((uint64_t)timeout->frequency * milliseconds + 999) / 1000;
}

static int waitPort(struct AhciPolledPort* port, struct ExecIFace* exec, uint32_t offset,
    uint32_t mask, uint32_t expected, unsigned milliseconds, struct AhciTimeout* timeout)
{
    // Shared link detection starts even if the first link is already up.
    struct AhciTimeout local = {0};
    uint64_t limit = timeout ? timeoutTicks(port->timer, timeout, milliseconds) : 0;

    // Check PxCI first. A failed command can leave its slot outstanding.
    // The sleep budget also bounds retries if the clock stops advancing.
    for (;;) {
        uint32_t value = readPort(port, offset);
        if (value == UINT32_MAX) {
            return 0;
        }

        if ((value & mask) == expected) {
            return 1;
        }

        if (offset == PORT_CI && (readPort(port, PORT_IS) & PORT_ERRORS)) {
            return 0;
        }

        // Start a private deadline only on the first busy sample. Recheck
        // the port before sleeping in case DMA finished during setup.
        if (!timeout) {
            timeout = &local;
            limit = timeoutTicks(port->timer, timeout, milliseconds);
            continue;
        }

        struct EClockVal current;
        if (!timeout->frequency || timeout->sleeps >= milliseconds ||
            port->timer->ReadEClock(&current) != timeout->frequency) {
            return 0;
        }

        uint64_t now = ((uint64_t)current.ev_hi << 32) | current.ev_lo;
        if (now - timeout->start >= limit) {
            return 0;
        }

        port->delay->Request.io_Command = TR_ADDREQUEST;
        port->delay->Time.Seconds = 0;
        port->delay->Time.Microseconds = 1000;

        if (exec->DoIO(&port->delay->Request)) {
            return 0;
        }

        ++timeout->sleeps;
    }
}

int stopPolledAhciEngines(struct AhciPolledPort* port, struct ExecIFace* exec)
{
    uint32_t command = readPort(port, PORT_CMD);
    if (command == UINT32_MAX) {
        return 0;
    }

    writePort(port, PORT_IE, 0);
    writePort(port, PORT_CMD, command & ~CMD_LIST_ENABLE);
    if (!waitPort(port, exec, PORT_CMD, CMD_LIST_RUNNING | CMD_LIST_ENABLE, 0, 500, NULL)) {
        return 0;
    }

    command = readPort(port, PORT_CMD);
    if (command == UINT32_MAX) {
        return 0;
    }

    writePort(port, PORT_CMD, command & ~CMD_FIS_ENABLE);
    return waitPort(port, exec, PORT_CMD, CMD_FIS_RUNNING | CMD_FIS_ENABLE, 0, 500, NULL);
}

static void clearStatus(struct AhciPolledPort* port)
{
    struct AhciInterrupts* io = port->registers;

    writePort(port, PORT_IS, UINT32_MAX);
    io->write(io->context, HBA_IS, UINT32_C(1) << port->number);
}

int closePolledAhciPort(struct AhciPolledPort* port)
{
    if (!port) {
        return 0;
    }

    port->running = 0;
    struct AhciTransfer* transfer = &port->transfer;
    if (!transfer->dma) {
        return 1;
    }

    // A timeout does not transfer ownership back to Exec. Keep every DMA
    // range pinned if the command list or the FIS receiver is still active.
    if (!stopPolledAhciEngines(port, transfer->exec)) {
        return 0;
    }

    writePort(port, PORT_CLB, 0);
    writePort(port, PORT_CLBU, 0);
    writePort(port, PORT_FB, 0);
    writePort(port, PORT_FBU, 0);
    clearStatus(port);

    if (transfer->active) {
        endAhciTransfer(transfer, 0);
    }

    return endAhciReception(transfer);
}

int commandPolledAhci(struct AhciPolledPort* port, enum AtaOperation operation, uint64_t lba, uint32_t sectors)
{
    if (!port || !port->running || readPort(port, PORT_CI) || readPort(port, PORT_SACT) ||
        (readPort(port, PORT_TFD) & TASK_BUSY)) {
        return 0;
    }

    uint32_t command = readPort(port, PORT_CMD);
    uint32_t enabled = CMD_LIST_ENABLE | CMD_FIS_ENABLE;
    if (command == UINT32_MAX || (command & enabled) != enabled) {
        return 0;
    }

    struct AhciTransfer* transfer = &port->transfer;
    if (!beginAhciTransfer(transfer, &port->identity, operation, lba, sectors)) {
        return 0;
    }

    clearStatus(port);
    writePort(port, PORT_CI, 1);

    unsigned timeout = operation == ATA_FLUSH ? 120000 : 30000;
    if (!waitPort(port, transfer->exec, PORT_CI, 1, 0, timeout, NULL) ||
        (readPort(port, PORT_IS) & PORT_ERRORS) || (readPort(port, PORT_TFD) & (TASK_BUSY | TASK_ERROR))) {
        closePolledAhciPort(port);
        return 0;
    }

    clearStatus(port);
    return endAhciTransfer(transfer, 1);
}

int preparePolledAhciPort(struct AhciPolledPort* port, struct ExecIFace* exec,
    unsigned number, uint32_t bar_bytes, struct AhciTimeout* links)
{
    if (!port || !exec || port->running || port->transfer.dma || !port->timer || !port->delay ||
        number >= 32 || ahciPortOffset(number + 1) > bar_bytes) {
        return 0;
    }

    struct AhciInterrupts* io = port->registers;
    if (!io || !io->read || !io->write) {
        return 0;
    }

    uint32_t control = io->read(io->context, HBA_GHC);
    uint32_t implemented = io->read(io->context, HBA_PI);
    if (!(control & (UINT32_C(1) << 31)) || (control & 1) || !(implemented & (UINT32_C(1) << number))) {
        return 0;
    }

    port->number = number;
    if (readPort(port, PORT_CI) || readPort(port, PORT_SACT) || !stopPolledAhciEngines(port, exec)) {
        return 0;
    }

    uint32_t command = readPort(port, PORT_CMD);
    uint32_t capabilities = io->read(io->context, HBA_CAP);
    if (command == UINT32_MAX || capabilities == UINT32_MAX) {
        return 0;
    }

    // Ordinary links negotiate concurrently. Give each port that needs
    // staggered spin-up or power-on its full interval after the command.
    if (capabilities & (UINT32_C(1) << 27)) {
        command |= 2;
        links = NULL;
    }

    if (command & (UINT32_C(1) << 20)) {
        command |= 4;
        links = NULL;
    }

    writePort(port, PORT_CMD, command);
    return waitPort(port, exec, PORT_SSTS, 15, 3, 1000, links);
}

int startPolledAhciPort(struct AhciPolledPort* port, struct ExecIFace* exec, struct AhciDma* dma)
{
    // The device can disappear while the caller allocates the DMA area.
    if (!port || !exec || !dma || port->running || port->transfer.dma || (readPort(port, PORT_SSTS) & 15) != 3) {
        return 0;
    }

    uint32_t command = readPort(port, PORT_CMD);
    if ((command & (CMD_LIST_ENABLE | CMD_FIS_ENABLE | CMD_LIST_RUNNING | CMD_FIS_RUNNING)) ||
        readPort(port, PORT_CI) || readPort(port, PORT_SACT) ||
        !beginAhciReception(&port->transfer, exec, dma)) {
        return 0;
    }

    writePort(port, PORT_CLB, dma->bus);
    writePort(port, PORT_CLBU, 0);
    writePort(port, PORT_FB, dma->bus + AHCI_FIS_OFFSET);
    writePort(port, PORT_FBU, 0);
    writePort(port, PORT_SERR, UINT32_MAX);
    clearStatus(port);

    // Signature and task-file status can require the first received FIS.
    writePort(port, PORT_CMD, command | CMD_FIS_ENABLE);
    if (!waitPort(port, exec, PORT_TFD, TASK_BUSY, 0, 30000, NULL) || readPort(port, PORT_SIG) != 0x00000101) {
        closePolledAhciPort(port);
        return 0;
    }

    writePort(port, PORT_CMD, command | CMD_FIS_ENABLE | CMD_LIST_ENABLE);
    port->running = 1;

    if (!commandPolledAhci(port, ATA_IDENTIFY, 0, 0) || !identifyAta(dma->buffer, &port->identity) ||
        port->identity.sector_bytes > AHCI_BUFFER_BYTES) {
        closePolledAhciPort(port);
        return 0;
    }

    return 1;
}
