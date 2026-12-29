/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/controller.h"

#include <devices/timer.h>
#include <exec/exec.h>
#include <interfaces/exec.h>
#include <interfaces/pcie.h>
#include <interfaces/timer.h>
#include <libraries/pcitags.h>

static uint32_t readRegister(void* context, uint32_t offset)
{
    struct AhciPolledController* controller = context;
    return controller->pci->pci_inl(controller->registers + offset);
}

static void writeRegister(void* context, uint32_t offset, uint32_t value)
{
    struct AhciPolledController* controller = context;
    controller->pci->pci_outl(value, controller->registers + offset);
}

static int openTimer(struct AhciPolledController* controller)
{
    struct ExecIFace* exec = controller->exec;
    controller->reply = exec->AllocSysObject(ASOT_PORT, NULL);
    if (!controller->reply) {
        return 0;
    }

    const struct TagItem tags[] = {
        { ASOIOR_Size, sizeof(struct TimeRequest) },
        { ASOIOR_ReplyPort, (ULONG)controller->reply },
        { TAG_DONE, 0 }
    };

    controller->delay = exec->AllocSysObject(ASOT_IOREQUEST, tags);
    if (!controller->delay || exec->OpenDevice(TIMERNAME, UNIT_MICROHZ, &controller->delay->Request, 0)) {
        return 0;
    }

    controller->timer_open = 1;
    struct Library* device = (struct Library*)controller->delay->Request.io_Device;
    controller->timer = (struct TimerIFace*)exec->GetInterface(device, "main", 1, NULL);
    return controller->timer != NULL;
}

static int claimBoard(struct AhciPolledController* controller)
{
    struct PCIEIFace* pci = controller->pci;
    struct pci_dev* board = controller->board;
    controller->owner.ln_Name = "sata.device";
    struct TagItem claim[] = {{PRM_BoardOwner, (ULONG)&controller->owner}, {TAG_DONE, 0}};

    if (!pci->SetBoardAttrsA(board, claim)) {
        return 0;
    }

    controller->claimed = 1;
    ULONG address = 0, size = 0, flags = 0;
    struct TagItem properties[] = {
        { PRM_MemoryAddr5, (ULONG)&address },
        { PRM_MemorySize5, (ULONG)&size },
        { PRM_MemoryFlags5, (ULONG)&flags },
        { TAG_DONE, 0 }
    };

    if (pci->GetBoardAttrsA(board, properties) != 3 || !address || size < ahciPortOffset(1) || (flags & 1)) {
        return 0;
    }

    ULONG bus = (ULONG)pci->pci_logic_to_physic_addr((APTR)address, board);
    controller->command = pci->pci_read_config_word(PCI_COMMAND, board);
    if (!bus || controller->command == UINT16_MAX) {
        return 0;
    }

    controller->registers = pci->ObtainPCIRegion(board, bus, size);
    if (!controller->registers) {
        return 0;
    }

    controller->size = size;
    if (!(controller->command & PCI_MEMORY)) {
        pci->pci_write_config_word(PCI_COMMAND, controller->command | PCI_MEMORY, board);
        if (pci->pci_read_config_word(PCI_COMMAND, board) != (controller->command | PCI_MEMORY)) {
            return 0;
        }
    }

    return 1;
}

static int requestOwnership(struct AhciPolledController* controller)
{
    controller->io.check_ownership = 0;

    uint32_t version = readRegister(controller, HBA_VS);
    if (version < 0x10000 || version >= 0x20000) {
        return 0;
    }

    if (version < 0x10200) {
        return 1;
    }

    uint32_t capabilities = readRegister(controller, HBA_CAP2);
    if (capabilities == UINT32_MAX) {
        return 0;
    }

    if (!(capabilities & 1)) {
        return 1;
    }

    // AHCI 1.3.1 section 10.6.3. Leave the write-one-to-clear status alone.
    uint32_t value = readRegister(controller, HBA_BOHC);
    if (value == UINT32_MAX) {
        return 0;
    }

    writeRegister(controller, HBA_BOHC, (value & ~OWNERSHIP_CHANGED) | OS_OWNED);
    for (unsigned remaining = 2025; ; --remaining) {
        value = readRegister(controller, HBA_BOHC);
        if (value == UINT32_MAX || !(value & OS_OWNED)) {
            return 0;
        }

        if (!(value & (BIOS_OWNED | BIOS_BUSY))) {
            controller->io.check_ownership = 1;
            return 1;
        }

        struct TimeRequest* request = controller->delay;
        request->Request.io_Command = TR_ADDREQUEST;
        request->Time.Seconds = 0;
        request->Time.Microseconds = 1000;
        if (!remaining || controller->exec->DoIO(&request->Request)) {
            return 0;
        }
    }
}

static int preparePorts(struct AhciPolledController* controller)
{
    uint32_t ports = prepareAhciPorts(&controller->io, controller->size);
    if (!ports) {
        return 0;
    }

    for (unsigned i = 0; i < 32; ++i) {
        if (!(ports & (UINT32_C(1) << i))) {
            continue;
        }

        struct AhciPolledPort* port = &controller->units[i].port;
        port->registers = &controller->io;
        port->timer = controller->timer;
        port->delay = controller->delay;
        port->number = i;

        if (!ahciPortIdle(&controller->io, i) || !stopPolledAhciEngines(port, controller->exec)) {
            return 0;
        }

        if (!ahciOwnershipHeld(&controller->io)) {
            return 0;
        }

        writeRegister(controller, ahciPortOffset(i) + PORT_IS, UINT32_MAX);
    }

    // An earlier port may have restarted while a later engine stopped.
    // Preserve the inherited PCI command if the handoff is incomplete.
    if (!ahciPortsStopped(&controller->io, ports)) {
        return 0;
    }

    writeRegister(controller, HBA_IS, ports);
    controller->implemented = ports;

    // All engines have stopped. Leave mastering off on close, even if it
    // was enabled by firmware, and require a fresh request to start DMA.
    controller->command &= ~PCI_MASTER;
    UWORD disabled = controller->command | PCI_MEMORY;
    struct PCIEIFace* pci = controller->pci;
    UWORD command = pci->pci_read_config_word(PCI_COMMAND, controller->board);

    if (command == (disabled | PCI_MASTER)) {
        pci->pci_write_config_word(PCI_COMMAND, disabled, controller->board);
        command = pci->pci_read_config_word(PCI_COMMAND, controller->board);
    }

    return command == disabled && ahciPortsStopped(&controller->io, ports);
}

int openPolledAhciController(struct AhciPolledController* controller, struct ExecIFace* exec,
    struct PCIEIFace* pci, struct pci_dev* board)
{
    if (!controller || controller->exec || !exec || !pci || !board || board->devclass != 0x010601) {
        return 0;
    }

    controller->exec = exec;
    controller->pci = pci;
    controller->board = board;
    controller->io.context = controller;
    controller->io.read = readRegister;
    controller->io.write = writeRegister;

    if (!openTimer(controller) || !claimBoard(controller) || !requestOwnership(controller) ||
        !preparePorts(controller) || !pci->pci_set_master(board) ||
        pci->pci_read_config_word(PCI_COMMAND, board) != (controller->command | PCI_MEMORY | PCI_MASTER) ||
        !ahciPortsStopped(&controller->io, controller->implemented)) {
        closePolledAhciController(controller);
        return 0;
    }

    controller->ready = 1;
    return 1;
}

int closePolledAhciUnit(struct AhciPolledController* controller, unsigned number)
{
    if (!controller || number >= 32) {
        return 0;
    }

    struct AhciPolledUnit* unit = &controller->units[number];
    if (unit->allocation) {
        if (!closePolledAhciPort(&unit->port)) {
            return 0;
        }

        controller->pci->ReleaseDMAMemoryForBoard(controller->board, unit->allocation, AHCI_ALLOCATION_BYTES);
        unit->allocation = NULL;
        unit->dma = (struct AhciDma){0};
    }

    return 1;
}

int openPolledAhciUnit(struct AhciPolledController* controller, unsigned number, struct AhciTimeout* links)
{
    if (!controller || !controller->ready || number >= 32 || !(controller->implemented & (UINT32_C(1) << number))) {
        return 0;
    }

    struct AhciPolledUnit* unit = &controller->units[number];
    if (unit->allocation || !preparePolledAhciPort(&unit->port, controller->exec, number, controller->size, links)) {
        return 0;
    }

    struct PCIEIFace* pci = controller->pci;
    struct pci_dev* board = controller->board;
    unit->allocation = pci->AllocateDMAMemoryForBoard(board, AHCI_ALLOCATION_BYTES, 0);
    if (!unit->allocation) {
        return 0;
    }

    ULONG first = (ULONG)pci->pci_logic_to_physic_addr(unit->allocation, board);
    ULONG last = (ULONG)pci->pci_logic_to_physic_addr(unit->allocation + AHCI_ALLOCATION_BYTES - 1, board);
    if (!initAhciDma(&unit->dma, unit->allocation, AHCI_ALLOCATION_BYTES, first, last) ||
        !startPolledAhciPort(&unit->port, controller->exec, &unit->dma)) {
        closePolledAhciUnit(controller, number);
        return 0;
    }

    return 1;
}

int closePolledAhciController(struct AhciPolledController* controller)
{
    if (!controller) {
        return 0;
    }

    struct ExecIFace* exec = controller->exec;
    if (!exec) {
        return 1;
    }

    controller->ready = 0;
    for (unsigned i = 0; i < 32; ++i) {
        if (!closePolledAhciUnit(controller, i)) {
            return 0;
        }
    }

    struct PCIEIFace* pci = controller->pci;
    struct pci_dev* board = controller->board;
    if (controller->registers) {
        UWORD command = pci->pci_read_config_word(PCI_COMMAND, board);
        if (command != controller->command) {
            if (command == UINT16_MAX) {
                return 0;
            }

            pci->pci_write_config_word(PCI_COMMAND, controller->command, board);
            if (pci->pci_read_config_word(PCI_COMMAND, board) != controller->command) {
                return 0;
            }
        }

        pci->ReleasePCIRegion(board, controller->registers);
        controller->registers = NULL;
    }

    if (controller->claimed) {
        struct TagItem release[] = {{PRM_BoardOwner, 0}, {TAG_DONE, 0}};
        if (!pci->SetBoardAttrsA(board, release)) {
            return 0;
        }

        controller->claimed = 0;
    }

    if (controller->timer) {
        exec->DropInterface((struct Interface*)controller->timer);
        controller->timer = NULL;
    }

    if (controller->timer_open) {
        exec->CloseDevice(&controller->delay->Request);
        controller->timer_open = 0;
    }

    if (controller->delay) {
        exec->FreeSysObject(ASOT_IOREQUEST, controller->delay);
        controller->delay = NULL;
    }

    if (controller->reply) {
        exec->FreeSysObject(ASOT_PORT, controller->reply);
        controller->reply = NULL;
    }

    controller->implemented = 0;
    controller->exec = NULL;
    return 1;
}
