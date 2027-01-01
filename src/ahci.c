/* SPDX-License-Identifier: MPL-2.0 */
// Independent AHCI 1.3.1 transport. PCI access and interrupt ownership are
// exclusively public pcie.library operations; no platform or emulator headers.
#include "ahci.h"

#include <exec/memory.h>
#include <devices/trackdisk.h>
#include <devices/scsidisk.h>
#include <libraries/pcitags.h>
#include <libraries/pci_constants.h>

#define __NOLIBBASE__
#include <proto/exec.h>
#include <proto/pcie.h>
#include <proto/timer.h>

static ULONG readRegister(struct AhciController* controller, UBYTE* registers, ULONG offset)
{
    struct Library* PCIEBase = controller->pci_base;

    return pci_inl(registers + offset);
}

static void writeRegister(struct AhciController* controller, UBYTE* registers, ULONG offset, ULONG value)
{
    struct Library* PCIEBase = controller->pci_base;

    pci_outl(value, registers + offset);
}

static void delayMicros(struct AhciController* controller, ULONG micros)
{
    struct ExecBase* SysBase = controller->exec_base;
    struct timerequest* timer = controller->timer_request;

    timer->tr_node.io_Command = TR_ADDREQUEST;
    timer->tr_time.tv_secs = micros / 1000000;
    timer->tr_time.tv_micro = micros % 1000000;
    DoIO(&timer->tr_node);
}

static BOOL waitRegister(struct AhciController* controller, UBYTE* registers, ULONG offset,
    ULONG mask, ULONG value, ULONG milliseconds)
{
    // Initialization/stop handshakes only. Each retry sleeps through timer.device.
    do {
        if ((readRegister(controller, registers, offset) & mask) == value) {
            return TRUE;
        }

        if (!milliseconds) {
            break;
        }

        delayMicros(controller, 1000);
    } while (milliseconds--);

    return FALSE;
}

static uint32_t readInterruptRegister(void* context, uint32_t offset)
{
    struct AhciController* controller = context;

    return readRegister(controller, controller->registers, offset);
}

static void writeInterruptRegister(void* context, uint32_t offset, uint32_t value)
{
    struct AhciController* controller = context;

    writeRegister(controller, controller->registers, offset, value);
}

static ULONG interruptServer(ULONG irq asm("d0"), struct AhciController* controller asm("a1"),
    struct ExecBase* SysBase asm("a6"))
{
    (void)irq;

    if (!controller->configured ||
        !acknowledgeAhciInterrupt(&controller->interrupts, controller->implemented)) {
        return 0;
    }

    Signal(controller->task, 1UL << controller->signal);

    return 1;
}

static BOOL waitForStop(struct AhciPort* port, ULONG mask, BOOL resetting)
{
    struct AhciController* controller = port->controller;

    if (!resetting) {
        return waitRegister(controller, port->registers, PORT_CMD, mask, 0, 500);
    }

    // ColdReboot may have interrupted a worker using its timer request.
    // ReadEClock is synchronous and does not submit or wait for that request.
    struct Device* TimerBase = controller->timer_request->tr_node.io_Device;
    struct EClockVal start, now;
    ULONG frequency = ReadEClock(&start);
    ULONG previous = start.ev_lo;
    unsigned stalled = 0;

    for (;;) {
        ULONG command = readRegister(controller, port->registers, PORT_CMD);

        if (!(command & mask)) {
            return TRUE;
        }

        if (command == UINT32_MAX || !frequency || ReadEClock(&now) != frequency ||
            now.ev_lo - start.ev_lo >= frequency / 2) {
            return FALSE;
        }

        // A stopped clock must not leave the reboot path spinning forever.
        if (now.ev_lo != previous) {
            previous = now.ev_lo;
            stalled = 0;
        } else if (++stalled == 1024) {
            return FALSE;
        }
    }
}

static BOOL stopPort(struct AhciPort* port, BOOL resetting)
{
    struct AhciController* controller = port->controller;
    ULONG command = readRegister(controller, port->registers, PORT_CMD);

    if (command == UINT32_MAX || !ahciOwnershipHeld(&controller->interrupts)) {
        return FALSE;
    }

    writeRegister(controller, port->registers, PORT_IE, 0);

    // An idle engine can still access its buffers while enabled.
    writeRegister(controller, port->registers, PORT_CMD, command & ~CMD_LIST_ENABLE);

    if (!waitForStop(port, CMD_LIST_RUNNING | CMD_LIST_ENABLE, resetting)) {
        return FALSE;
    }

    command = readRegister(controller, port->registers, PORT_CMD);

    if ((command & (CMD_LIST_ENABLE | CMD_LIST_RUNNING)) || !ahciOwnershipHeld(&controller->interrupts)) {
        return FALSE;
    }

    writeRegister(controller, port->registers, PORT_CMD, command & ~CMD_FIS_ENABLE);

    if (!waitForStop(port, CMD_FIS_RUNNING | CMD_FIS_ENABLE, resetting)) {
        return FALSE;
    }

    port->running = FALSE;

    return TRUE;
}

BOOL closeAhciPort(struct AhciPort* port)
{
    struct AhciController* controller = port->controller;
    struct Library* PCIEBase = controller->pci_base;

    if (!stopPort(port, FALSE)) {
        return FALSE;
    }

    if (port->allocation) {
        writeRegister(controller, port->registers, PORT_CLB, 0);
        writeRegister(controller, port->registers, PORT_CLBU, 0);
        writeRegister(controller, port->registers, PORT_FB, 0);
        writeRegister(controller, port->registers, PORT_FBU, 0);
        ReleaseDMAMemoryForBoard(controller->board, port->allocation, port->allocation_size);
        port->allocation = NULL;
    }

    return TRUE;
}

static void releaseInterrupts(struct AhciController* controller)
{
    struct Library* PCIEBase = controller->pci_base;

    if (controller->server) {
        RemIntVectorServer(controller->board, 0, &controller->interrupt);
    }

    if (controller->vectors) {
        FreeIntVectors(controller->board);
    }

    controller->server = controller->vectors = FALSE;
}

// Keep DMA memory and interrupt bindings until the controller confirms
// it can no longer issue bus-master transactions.
static BOOL disableBusMaster(struct AhciController* controller)
{
    struct Library* PCIEBase = controller->pci_base;
    UWORD command = pci_read_config_word(PCI_COMMAND, controller->board);

    if (command == UINT16_MAX) {
        return FALSE;
    }

    if (command & PCI_MASTER) {
        pci_write_config_word(PCI_COMMAND, command & ~PCI_MASTER, controller->board);
        command = pci_read_config_word(PCI_COMMAND, controller->board);

        if (command == UINT16_MAX || (command & PCI_MASTER)) {
            return FALSE;
        }
    }

    return TRUE;
}

// A failed master request can leave the PCI bit set. No driver buffers
// have been installed yet. Do not stop or acknowledge a changed HBA.
static BOOL cancelMasterRequest(struct AhciController* controller)
{
    if (controller->master_pending) {
        if (!disableBusMaster(controller)) {
            return FALSE;
        }

        controller->master_pending = FALSE;
        releaseInterrupts(controller);
    }

    return TRUE;
}

// Stop an empty controller or prepare for a warm CPU reset. Keep ownership
// and DMA allocations even when all engines have stopped.
BOOL resetAhci(struct AhciController* controller)
{
    if (!controller->configured) {
        return cancelMasterRequest(controller);
    }

    struct Library* PCIEBase = controller->pci_base;
    UWORD command = pci_read_config_word(PCI_COMMAND, controller->board);
    BOOL stopped = command != UINT16_MAX && (command & PCI_MEMORY) &&
        beginAhciShutdown(&controller->interrupts, controller->implemented);

    if (stopped) {
        for (unsigned i = 0; i < 32; ++i) {
            if ((controller->implemented & (1UL << i)) && !stopPort(&controller->ports[i], TRUE)) {
                stopped = FALSE;
            }
        }
    }

    // Always try to contain DMA, including on an engine timeout. Recheck
    // every port after PCI readback before releasing the interrupt bindings.
    if (!disableBusMaster(controller) || !stopped ||
        pci_read_config_word(PCI_COMMAND, controller->board) != (command & ~PCI_MASTER) ||
        !ahciPortsStopped(&controller->interrupts, controller->implemented)) {
        return FALSE;
    }

    releaseInterrupts(controller);

    return TRUE;
}

BOOL closeAhci(struct AhciController* controller)
{
    struct ExecBase* SysBase = controller->exec_base;
    struct Library* PCIEBase = controller->pci_base;

    if (!cancelMasterRequest(controller)) {
        return FALSE;
    }

    if (controller->configured) {
        // Keep ownership and all DMA allocations if any engine cannot stop.
        // Releasing live DMA memory would allow later device writes into Exec.
        for (unsigned i = 0; i < 32; ++i) {
            if ((controller->implemented & (1UL << i)) && !stopPort(&controller->ports[i], FALSE)) {
                return FALSE;
            }
        }

        ULONG control = readRegister(controller, controller->registers, HBA_GHC);

        if (control == UINT32_MAX) {
            return FALSE;
        }

        writeRegister(controller, controller->registers, HBA_GHC, control & ~HBA_INTERRUPTS);

        if (!disableBusMaster(controller) ||
            (readRegister(controller, controller->registers, HBA_GHC) & HBA_INTERRUPTS)) {
            return FALSE;
        }

        for (unsigned i = 0; i < 32; ++i) {
            if ((controller->implemented & (1UL << i)) && !closeAhciPort(&controller->ports[i])) {
                return FALSE;
            }
        }

        controller->configured = FALSE;
    }

    releaseInterrupts(controller);

    if (controller->registers) {
        UWORD command = pci_read_config_word(PCI_COMMAND, controller->board);

        if (command == UINT16_MAX) {
            return FALSE;
        }

        if (command != controller->saved_command) {
            pci_write_config_word(PCI_COMMAND, controller->saved_command, controller->board);

            if (pci_read_config_word(PCI_COMMAND, controller->board) != controller->saved_command) {
                return FALSE;
            }
        }

        ReleasePCIRegion(controller->board, controller->registers);
        controller->registers = NULL;
    }

    if (controller->claimed) {
        struct TagItem tags[] = {{PRM_BoardOwner, 0}, {TAG_DONE, 0}};

        if (!SetBoardAttrsA(controller->board, tags)) {
            return FALSE;
        }

        controller->claimed = FALSE;
    }

    if (controller->signal >= 0) {
        FreeSignal(controller->signal);
        controller->signal = -1;
    }

    if (controller->timer_request) {
        if (controller->timer_request->tr_node.io_Device) {
            CloseDevice(&controller->timer_request->tr_node);
        }

        DeleteIORequest(&controller->timer_request->tr_node);
        controller->timer_request = NULL;
    }

    if (controller->timer_port) {
        DeleteMsgPort(controller->timer_port);
        controller->timer_port = NULL;
    }

    return TRUE;
}

BOOL prepareAhci(struct AhciController* controller, struct ExecBase* exec_base,
    struct Library* pci_base, struct pci_dev* board)
{
    struct ExecBase* SysBase = exec_base;
    struct Library* PCIEBase = pci_base;
    UBYTE* clear = (UBYTE*)controller;

    for (ULONG i = 0; i < sizeof(*controller); ++i) {
        clear[i] = 0;
    }

    controller->exec_base = exec_base;
    controller->pci_base = pci_base;
    controller->board = board;
    controller->signal = -1;
    controller->error = "PCI class";
    controller->task = FindTask(NULL);

    if (!board || board->devclass != 0x010601) {
        return FALSE;
    }

    controller->error = "timer.device";
    controller->timer_port = CreateMsgPort();

    if (!controller->timer_port) {
        return FALSE;
    }

    controller->timer_request = (void*)CreateIORequest(controller->timer_port, sizeof(struct timerequest));

    if (!controller->timer_request) {
        goto fail;
    }

    if (OpenDevice(TIMERNAME, UNIT_MICROHZ, &controller->timer_request->tr_node, 0)) {
        controller->timer_request->tr_node.io_Device = NULL;
        goto fail;
    }

    controller->error = "completion signal";
    controller->signal = AllocSignal(-1);

    if (controller->signal < 0) {
        goto fail;
    }

    controller->error = "AHCI BAR5 attributes";

    ULONG address = 0, size = 0, flags = 0;
    struct TagItem properties[] = {{PRM_MemoryAddr5, (ULONG)&address}, {PRM_MemorySize5, (ULONG)&size},
        {PRM_MemoryFlags5, (ULONG)&flags}, {TAG_DONE, 0}};

    if (GetBoardAttrsA(board, properties) != 3 || !address || size < 0x180 || (flags & 1)) {
        goto fail;
    }

    controller->error = "PCI ownership";
    controller->owner.ln_Name = "sata.device";

    struct TagItem ownership[] = {{PRM_BoardOwner, (ULONG)&controller->owner}, {TAG_DONE, 0}};

    if (!SetBoardAttrsA(board, ownership)) {
        goto fail;
    }

    controller->claimed = TRUE;
    controller->error = "PCI region";

    APTR bus = pci_logic_to_physic_addr((APTR)address, board);

    if (!bus) {
        goto fail;
    }

    controller->error = "PCI command";
    controller->saved_command = pci_read_config_word(PCI_COMMAND, board);

    if (controller->saved_command == UINT16_MAX) {
        goto fail;
    }

    controller->error = "PCI region";
    controller->registers = ObtainPCIRegion(board, (ULONG)bus, size);

    if (!controller->registers) {
        goto fail;
    }

    controller->register_size = size;

    if (!(controller->saved_command & PCI_MEMORY)) {
        controller->error = "PCI memory access";
        pci_write_config_word(PCI_COMMAND, controller->saved_command | PCI_MEMORY, board);
        if (pci_read_config_word(PCI_COMMAND, board) != (controller->saved_command | PCI_MEMORY)) {
            goto fail;
        }
    }

    controller->error = "AHCI version";

    ULONG version = readRegister(controller, controller->registers, HBA_VS);

    if (version < 0x10000 || version >= 0x20000) {
        goto fail;
    }

    controller->error = "BIOS ownership handoff";

    // BIOS ownership is optional in AHCI >= 1.2. Do not touch CAP2 on older HBAs.
    ULONG capabilities = version >= 0x10200 ? readRegister(controller, controller->registers, HBA_CAP2) : 0;
    if (capabilities == UINT32_MAX) {
        goto fail;
    }

    if (capabilities & 1) {
        ULONG ownership = readRegister(controller, controller->registers, HBA_BOHC);
        if (ownership == UINT32_MAX) {
            goto fail;
        }

        // Leave the write-one-to-clear ownership change bit alone. Wait for
        // the OS semaphore as well as both firmware bits to settle.
        writeRegister(controller, controller->registers, HBA_BOHC, (ownership & ~OWNERSHIP_CHANGED) | OS_OWNED);
        if (!waitRegister(controller, controller->registers, HBA_BOHC,
                BIOS_OWNED | OS_OWNED | BIOS_BUSY, OS_OWNED, 2025)) {
            goto fail;
        }
    }

    controller->error = "AHCI port handoff";
    controller->interrupts.context = controller;
    controller->interrupts.read = readInterruptRegister;
    controller->interrupts.write = writeInterruptRegister;
    controller->interrupts.check_ownership = capabilities & 1;

    ULONG implemented = prepareAhciPorts(&controller->interrupts, size);
    if (!implemented) {
        goto fail;
    }

    controller->capabilities = readRegister(controller, controller->registers, HBA_CAP);
    controller->error = "port engine stop";

    for (unsigned i = 0; i < 32; ++i) {
        if (!(implemented & (1UL << i))) {
            continue;
        }

        struct AhciPort* port = &controller->ports[i];

        port->controller = controller;
        port->number = i;
        port->registers = controller->registers + ahciPortOffset(i);

        // A request can appear while we wait for a previous port. Leave
        // this port and the inherited master bit alone in that case.
        if (!ahciPortIdle(&controller->interrupts, i)) {
            goto fail;
        }

        if (!stopPort(port, FALSE) || !ahciOwnershipHeld(&controller->interrupts)) {
            goto fail;
        }

        writeRegister(controller, port->registers, PORT_IS, ~0UL);
    }

    // A previous port can restart while a later engine stops. Until the
    // whole handoff succeeds, cleanup must leave inherited DMA alone.
    controller->error = "AHCI port handoff";
    if (!ahciPortsStopped(&controller->interrupts, implemented)) {
        goto fail;
    }

    controller->implemented = implemented;
    controller->saved_command &= ~PCI_MASTER;
    controller->configured = TRUE;

    writeRegister(controller, controller->registers, HBA_IS, implemented);

    // Firmware can leave bus mastering enabled. After stopping every
    // engine, confirm it is off before installing interrupts or requesting
    // DMA through pci_set_master.
    controller->error = "PCI bus master handoff";

    if (!disableBusMaster(controller) ||
        pci_read_config_word(PCI_COMMAND, board) != (controller->saved_command | PCI_MEMORY)) {
        goto fail;
    }

    // The engines and bus master are off and we have no DMA allocations.
    // If handoff changes during interrupt setup, unwind the PCI bindings
    // without stopping a newly active engine or clearing its interrupts.
    controller->configured = FALSE;
    controller->error = "AHCI port handoff";

    if (!ahciPortsStopped(&controller->interrupts, implemented)) {
        goto fail;
    }

    controller->error = NULL;
    return TRUE;
fail:
    closeAhci(controller);

    return FALSE;
}

BOOL startAhci(struct AhciController* controller)
{
    struct Library* PCIEBase = controller->pci_base;
    struct pci_dev* board = controller->board;
    ULONG implemented = controller->implemented;

    // Other controllers may have taken time to stop. Check PCI decode
    // before touching the HBA and reject a restart before allocating IRQs.
    controller->error = "PCI bus master handoff";
    if (pci_read_config_word(PCI_COMMAND, board) != (controller->saved_command | PCI_MEMORY)) {
        goto fail;
    }

    controller->error = "AHCI port handoff";
    if (!ahciPortsStopped(&controller->interrupts, implemented)) {
        goto fail;
    }

    controller->error = "PCI interrupt allocation";

    if (AllocIntVectors(board, 1, 1, PCI_IRQ_MSI | PCI_IRQ_INTX) != 1) {
        goto fail;
    }

    controller->vectors = TRUE;
    controller->interrupt.is_Node.ln_Type = NT_INTERRUPT;
    controller->interrupt.is_Node.ln_Name = "sata.device";
    controller->interrupt.is_Data = controller;
    controller->interrupt.is_Code = (APTR)interruptServer;
    controller->error = "PCI interrupt registration";

    if (AddIntVectorServer(board, 0, &controller->interrupt) != PCIE_OK) {
        goto fail;
    }

    controller->server = TRUE;
    controller->error = "AHCI port handoff";

    if (!ahciPortsStopped(&controller->interrupts, implemented)) {
        goto fail;
    }

    controller->error = "PCI bus mastering";
    controller->master_pending = TRUE;

    if (!pci_set_master(board)) {
        goto fail;
    }

    // A successful PCI access does not guarantee the HBA accepted the bit.
    UWORD command = pci_read_config_word(PCI_COMMAND, board);
    if (command == UINT16_MAX || (command & (PCI_MEMORY | PCI_MASTER)) != (PCI_MEMORY | PCI_MASTER)) {
        goto fail;
    }

    // PCI command readback alone cannot confirm the handoff survived
    // the request. Recheck all ports before enabling interrupt delivery.
    controller->error = "AHCI port handoff";
    if (!ahciPortsStopped(&controller->interrupts, implemented)) {
        goto fail;
    }

    controller->master_pending = FALSE;
    controller->configured = TRUE;

    // AddIntVectorServer activates delivery. MSI per-vector masking is optional;
    // requiring UnmaskIntVector would reject HBAs without that PCI capability.
    writeRegister(controller, controller->registers, HBA_GHC, HBA_AHCI | HBA_INTERRUPTS);
    controller->error = NULL;

    return TRUE;
fail:
    closeAhci(controller);

    return FALSE;
}

static LONG packet(void* context, const UBYTE* cdb, UBYTE* data, ULONG length, ULONG* actual);

BOOL openAhciPort(struct AhciPort* port)
{
    struct AhciController* controller = port->controller;
    struct ExecBase* SysBase = controller->exec_base;
    struct Library* PCIEBase = controller->pci_base;

    if (port->allocation || !stopPort(port, FALSE)) {
        return FALSE;
    }

    ULONG command = readRegister(controller, port->registers, PORT_CMD);

    // Spin-up and power-on according to the controller's capability bits.
    if (controller->capabilities & (1UL << 27)) {
        command |= 2;
    }

    if (command & (1UL << 20)) {
        command |= 4;
    }

    writeRegister(controller, port->registers, PORT_CMD, command);

    if (!waitRegister(controller, port->registers, PORT_SSTS, 15, 3, 1000)) {
        return FALSE;
    }

    ULONG signature = readRegister(controller, port->registers, PORT_SIG);
    if (signature != SIGNATURE_ATA && signature != SIGNATURE_ATAPI) {
        return FALSE;
    }

    if (!waitRegister(controller, port->registers, PORT_TFD, 0x88, 0, 30000)) {
        return FALSE;
    }

    port->allocation_size = AHCI_ALLOCATION_BYTES;
    port->allocation = AllocateDMAMemoryForBoard(controller->board, port->allocation_size, 0);

    if (!port->allocation) {
        return FALSE;
    }

    UBYTE* end = port->allocation + port->allocation_size - 1;
    APTR first_bus = pci_logic_to_physic_addr(port->allocation, controller->board);
    APTR last_bus = pci_logic_to_physic_addr(end, controller->board);

    // Both ends of a 64-bit PCI range can lose the same high bits at the
    // Classic APTR boundary and still appear contiguous.
    if (!first_bus || !last_bus ||
        pci_physic_to_logic_addr(first_bus, controller->board) != port->allocation ||
        pci_physic_to_logic_addr(last_bus, controller->board) != end ||
        !initAhciDma(&port->dma, port->allocation, port->allocation_size, (ULONG)first_bus, (ULONG)last_bus)) {
        goto fail;
    }

    for (ULONG i = 0; i < port->allocation_size; ++i) {
        port->allocation[i] = 0;
    }

    ULONG bytes = AHCI_DATA_OFFSET;

    CachePreDMA(port->dma.command_list, &bytes, 0);
    CachePostDMA(port->dma.command_list, &bytes, 0);

    if (bytes != AHCI_DATA_OFFSET) {
        goto fail;
    }

    writeRegister(controller, port->registers, PORT_CLB, port->dma.bus);
    writeRegister(controller, port->registers, PORT_CLBU, 0);
    writeRegister(controller, port->registers, PORT_FB, port->dma.bus + AHCI_FIS_OFFSET);
    writeRegister(controller, port->registers, PORT_FBU, 0);
    writeRegister(controller, port->registers, PORT_SERR, ~0UL);
    writeRegister(controller, port->registers, PORT_IS, ~0UL);
    writeRegister(controller, controller->registers, HBA_IS, 1UL << port->number);
    writeRegister(controller, port->registers, PORT_IE, PORT_INTERRUPTS);
    command &= ~CMD_ATAPI;
    if (signature == SIGNATURE_ATAPI) {
        command |= CMD_ATAPI;
    }
    writeRegister(controller, port->registers, PORT_CMD, command | 0x10);
    writeRegister(controller, port->registers, PORT_CMD, command | 0x11);
    port->running = TRUE;

    port->media = (struct OpticalDrive){0};
    if (signature == SIGNATURE_ATAPI) {
        UBYTE identify[512];
        ULONG actual;
        if (packet(port, NULL, identify, sizeof(identify), &actual) || actual != sizeof(identify) ||
            !identifyAhciOptical(identify)) {
            goto fail;
        }
        port->media.context = port;
        port->media.packet = packet;
        port->media.read_limit = AHCI_PACKET_BYTES / CD_SECTOR;
        return TRUE;
    }

    if (commandAhci(port, ATA_IDENTIFY, 0, 0) || !identifyAta(port->dma.buffer, &port->identity) ||
        port->identity.sector_bytes > AHCI_BUFFER_BYTES) {
        goto fail;
    }

    return TRUE;
fail:
    closeAhciPort(port);

    return FALSE;
}

static LONG submit(struct AhciPort* port, ULONG bytes, BOOL write, BOOL flush, BOOL optical)
{
    struct AhciController* controller = port->controller;
    struct ExecBase* SysBase = controller->exec_base;
    ULONG data_length = bytes, header_length = 32, table_length = AHCI_TABLE_BYTES;
    ULONG cache_flags = write ? DMA_ReadFromRAM : 0;

    if (bytes) {
        CachePreDMA(port->dma.buffer, &data_length, cache_flags);
    }

    CachePreDMA(port->dma.command_table, &table_length, DMA_ReadFromRAM);
    CachePreDMA(port->dma.command_list, &header_length, 0);

    if (data_length != bytes || table_length != AHCI_TABLE_BYTES || header_length != 32) {
        if (bytes) {
            CachePostDMA(port->dma.buffer, &data_length, cache_flags);
        }

        CachePostDMA(port->dma.command_list, &header_length, 0);
        CachePostDMA(port->dma.command_table, &table_length, DMA_ReadFromRAM);

        return TDERR_NotSpecified;
    }

    struct timerequest* timer = controller->timer_request;
    volatile uint32_t* pending = &controller->interrupts.pending[port->number];

    timer->tr_node.io_Command = TR_ADDREQUEST;
    timer->tr_time.tv_secs = flush ? 120 : 30;
    timer->tr_time.tv_micro = 0;

    Disable();
    *pending = 0;
    SetSignal(0, 1UL << controller->signal);
    writeRegister(controller, port->registers, PORT_IS, ~0UL);
    Enable();
    SendIO(&timer->tr_node);
    writeRegister(controller, port->registers, PORT_CI, 1);

    BOOL timed_out = FALSE;

    for (;;) {
        if (*pending & PORT_ERRORS) {
            break;
        }

        if (!(readRegister(controller, port->registers, PORT_CI) & 1)) {
            break;
        }

        if (CheckIO(&timer->tr_node)) {
            timed_out = TRUE;
            break;
        }

        Wait((1UL << controller->signal) | (1UL << controller->timer_port->mp_SigBit));
    }

    if (!CheckIO(&timer->tr_node)) {
        AbortIO(&timer->tr_node);
    }

    WaitIO(&timer->tr_node);

    ULONG status = readRegister(controller, port->registers, PORT_TFD);
    BOOL failed = timed_out || (*pending & PORT_ERRORS) || (status & 0x21);

    BOOL check = optical && !timed_out && (*pending & PORT_ERRORS) == (1UL << 30) &&
        (status & 0xa9) == 1;
    if (failed) {
        port->failed = TRUE;

        // Never return or reuse a data buffer while DMA may still be running.
        // On a failed stop, retain the allocation and prevent all later I/O.
        if (!stopPort(port, FALSE)) {
            return TDERR_NotSpecified;
        }
    }

    if (bytes) {
        CachePostDMA(port->dma.buffer, &data_length, cache_flags);
    }

    CachePostDMA(port->dma.command_list, &header_length, 0);
    CachePostDMA(port->dma.command_table, &table_length, DMA_ReadFromRAM);

    // A cleared slot does not excuse a short transfer. Never report unread
    // bytes from a reused DMA buffer as successful disk data.
    if (check) {
        // CHECK CONDITION is recoverable. The stopped engine no longer owns
        // its slot, so a subsequent REQUEST SENSE can use it again.
        ULONG command = readRegister(controller, port->registers, PORT_CMD);
        if (command == UINT32_MAX || !ahciOwnershipHeld(&controller->interrupts)) {
            return TDERR_NotSpecified;
        }
        writeRegister(controller, port->registers, PORT_IS, ~0UL);
        writeRegister(controller, port->registers, PORT_IE, PORT_INTERRUPTS);
        writeRegister(controller, port->registers, PORT_CMD, command | CMD_FIS_ENABLE);
        writeRegister(controller, port->registers, PORT_CMD, command | CMD_FIS_ENABLE | CMD_LIST_ENABLE);
        port->running = TRUE;
        port->failed = FALSE;
        return HFERR_BadStatus;
    }

    if (!failed && !optical && ahciTransferred(&port->dma) != bytes) {
        return TDERR_NotSpecified;
    }

    return failed ? TDERR_NotSpecified : 0;
}

LONG commandAhci(struct AhciPort* port, enum AtaOperation operation, uint64_t lba, ULONG sectors)
{
    struct AhciController* controller = port->controller;
    struct ExecBase* SysBase = controller->exec_base;
    ULONG bytes = operation == ATA_IDENTIFY ? 512 :
        (operation == ATA_FLUSH ? 0 : sectors * port->identity.sector_bytes);

    if (port->media.packet || !port->running || port->failed || FindTask(NULL) != controller->task ||
        (operation != ATA_IDENTIFY && operation != ATA_FLUSH &&
            (!port->identity.sector_bytes || sectors > AHCI_BUFFER_BYTES / port->identity.sector_bytes)) ||
        bytes > AHCI_BUFFER_BYTES) {
        return TDERR_NotSpecified;
    }

    uint8_t fis[20];

    if (!buildAtaFis(fis, operation, &port->identity, lba, sectors)) {
        return TDERR_SeekError;
    }

    if (readRegister(controller, port->registers, PORT_CI) ||
        readRegister(controller, port->registers, PORT_SACT)) {
        return TDERR_DriveInUse;
    }

    if (!prepareAhciDma(&port->dma, fis, operation == ATA_WRITE, bytes)) {
        return TDERR_NotSpecified;
    }

    return submit(port, bytes, operation == ATA_WRITE, operation == ATA_FLUSH, FALSE);
}

static LONG packet(void* context, const UBYTE* cdb, UBYTE* data, ULONG length, ULONG* actual)
{
    struct AhciPort* port = context;
    struct AhciController* controller = port->controller;
    struct ExecBase* SysBase = controller->exec_base;
    *actual = 0;
    ULONG bytes = (length + 1) & ~1UL;

    if (!port->running || port->failed || length > AHCI_PACKET_BYTES || FindTask(NULL) != controller->task ||
        readRegister(controller, port->registers, PORT_CI) || readRegister(controller, port->registers, PORT_SACT) ||
        !prepareAhciPacket(&port->dma, cdb, bytes)) {
        return TDERR_NotSpecified;
    }

    LONG error = submit(port, bytes, FALSE, FALSE, TRUE);
    if (error) {
        return error;
    }

    ULONG count = ahciTransferred(&port->dma);
    if (count > bytes) {
        return TDERR_NotSpecified;
    }

    *actual = count < length ? count : length;
    if (*actual) {
        CopyMem(port->dma.buffer, data, *actual);
    }
    return 0;
}
