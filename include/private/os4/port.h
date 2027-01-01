/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "ahci_irq.h"
#include "optical.h"
#include "os4/transfer.h"

struct TimerIFace;
struct TimeRequest;

// Zero-initialize once per controller scan. Keep a sleep bound even if
// the timer stops advancing during link detection.
struct AhciTimeout {
    uint64_t start;
    uint32_t frequency;
    unsigned sleeps;
};

// One worker owns the port, the timer request and its pinned PCI allocation.
// During early boot the port can issue DMA commands with PxIE disabled.
struct AhciPolledPort {
    struct AhciInterrupts* registers;
    struct TimerIFace* timer;
    struct TimeRequest* delay;
    struct AhciTransfer transfer;
    struct AtaIdentity identity;
    struct OpticalDrive media;
    unsigned number;
    int running;
};

// Quiesce a firmware-owned port after handoff, before enabling bus mastering.
int stopPolledAhciEngines(struct AhciPolledPort* port, struct ExecIFace* exec);

// The caller owns an AHCI-mode HBA after firmware handoff. The register
// callbacks use its acquired BAR5. Supply a timer.device UNIT_MICROHZ request.
// Wait for a link before reserving any DMA memory.
int preparePolledAhciPort(struct AhciPolledPort* port, struct ExecIFace* exec,
    unsigned number, uint32_t bar_bytes, struct AhciTimeout* links);

// Start a prepared port. Retry close before releasing DMA if transfer.dma is set.
int startPolledAhciPort(struct AhciPolledPort* port, struct ExecIFace* exec, struct AhciDma* dma);
int commandPolledAhci(struct AhciPolledPort* port, enum AtaOperation operation, uint64_t lba, uint32_t sectors);
int closePolledAhciPort(struct AhciPolledPort* port);
