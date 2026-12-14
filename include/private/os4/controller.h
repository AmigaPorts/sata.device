/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "os4/port.h"
#include <exec/nodes.h>

struct PCIEIFace;
struct pci_dev;

struct AhciPolledUnit {
    struct AhciPolledPort port;
    struct AhciDma dma;
    uint8_t* allocation;
};

// One worker owns the controller and serializes access to its timer request.
// Keep the PCI interface open and this zero-initialized storage at a stable
// address until close succeeds, including after a partially failed open.
struct AhciPolledController {
    struct ExecIFace* exec;
    struct PCIEIFace* pci;
    struct pci_dev* board;
    struct Node owner;
    struct MsgPort* reply;
    struct TimeRequest* delay;
    struct TimerIFace* timer;
    struct AhciInterrupts io;
    uint8_t* registers;
    uint32_t size;
    uint32_t implemented;
    uint16_t command;
    int claimed;
    int timer_open;
    int ready;
    struct AhciPolledUnit units[32];
};

int openPolledAhciController(struct AhciPolledController* controller, struct ExecIFace* exec,
    struct PCIEIFace* pci, struct pci_dev* board);
int closePolledAhciController(struct AhciPolledController* controller);
int openPolledAhciUnit(struct AhciPolledController* controller, unsigned number, struct AhciTimeout* links);
int closePolledAhciUnit(struct AhciPolledController* controller, unsigned number);
