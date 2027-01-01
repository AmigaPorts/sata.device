/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#include "ahci_dma.h"

struct ExecIFace;

// One zero-initialized transfer per port. Keep the PCI allocation pinned
// until both engines are stopped and all DMA ranges have been returned.
struct AhciTransfer {
    struct ExecIFace* exec;
    struct AhciDma* dma;
    uint32_t bytes;
    int active;
    int write;
};

int beginAhciReception(struct AhciTransfer* transfer, struct ExecIFace* exec, struct AhciDma* dma);
int endAhciReception(struct AhciTransfer* transfer);

// Start only on an idle command slot. After submission wait for completion
// or stop the engine before ending the transfer, even on a timeout.
int beginAhciTransfer(struct AhciTransfer* transfer, const struct AtaIdentity* disk,
    enum AtaOperation operation, uint64_t lba, uint32_t sectors);
int endAhciTransfer(struct AhciTransfer* transfer, int succeeded);

int beginAhciPacket(struct AhciTransfer* transfer, const uint8_t* packet, uint32_t bytes);
