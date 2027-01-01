/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include <exec/execbase.h>
#include <exec/interrupts.h>
#include <devices/timer.h>
#include <libraries/openpci.h>
#include "ahci_dma.h"
#include "ahci_irq.h"
#include "optical.h"

struct AhciController;
struct AhciPort {
    struct AhciController* controller;
    UBYTE* registers;
    UBYTE* allocation;
    struct AhciDma dma;
    ULONG allocation_size;
    ULONG number;
    BOOL running, failed;
    struct AtaIdentity identity;
    struct OpticalDrive media;
};

struct AhciController {
    struct ExecBase* exec_base;
    struct Library* pci_base;
    struct pci_dev* board;
    struct Node owner;
    struct Task* task;
    struct MsgPort* timer_port;
    struct timerequest* timer_request;
    struct Interrupt interrupt;
    struct AhciInterrupts interrupts;
    BYTE signal;
    const char* error;
    UBYTE* registers;
    ULONG register_size, implemented, capabilities;
    UWORD saved_command;
    BOOL claimed, configured, vectors, server, master_pending;
    struct AhciPort ports[32];
};

// A controller is owned by one device worker task. Commands sleep on real
// completion interrupts or timer.device deadlines; there is no polling I/O loop.
// Prepare retains the PCI claim with engines and bus mastering off. The
// same worker must then start or close the controller.
BOOL prepareAhci(struct AhciController* controller, struct ExecBase* exec_base,
    struct Library* pci_base, struct pci_dev* board);
BOOL startAhci(struct AhciController* controller);
BOOL closeAhci(struct AhciController* controller);
BOOL openAhciPort(struct AhciPort* port);
BOOL closeAhciPort(struct AhciPort* port);
LONG commandAhci(struct AhciPort* port, enum AtaOperation operation, uint64_t lba, ULONG sectors);
