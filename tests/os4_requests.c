/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/device.h"

#include <exec/exec.h>
#include <interfaces/exec.h>
#include <devices/newstyle.h>
#include <devices/trackdisk.h>
#include <devices/scsidisk.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { printf("Failed at line %d\n", __LINE__); exit(1); } } while (0)

static struct DeviceManagerInterface manager;
static struct SataDevice base;
static struct MsgPort queue;
static struct Message* last_reply;
static unsigned disabled, replies, busy;

static void enter(struct ExecIFace* self)
{
    (void)self;
    CHECK(!disabled);
    disabled = 1;
}

static void leave(struct ExecIFace* self)
{
    (void)self;
    CHECK(disabled);
    disabled = 0;
}

static void enqueue(struct ExecIFace* self, struct MsgPort* port, struct Message* message)
{
    (void)self;
    CHECK(port == &queue && !disabled);

    struct Node* node = &message->mn_Node;
    struct List* list = &port->mp_MsgList;
    node->ln_Succ = (struct Node*)&list->lh_Tail;
    node->ln_Pred = list->lh_TailPred;
    list->lh_TailPred->ln_Succ = node;
    list->lh_TailPred = node;
}

static void unlinkNode(struct ExecIFace* self, struct Node* node)
{
    (void)self;
    CHECK(disabled);
    node->ln_Pred->ln_Succ = node->ln_Succ;
    node->ln_Succ->ln_Pred = node->ln_Pred;
}

static struct Message* dequeue(struct ExecIFace* self, struct MsgPort* port)
{
    CHECK(disabled && port == &queue);
    struct Node* node = port->mp_MsgList.lh_Head;
    if (!node->ln_Succ) {
        return NULL;
    }

    unlinkNode(self, node);
    return (struct Message*)node;
}

static void reply(struct ExecIFace* self, struct Message* message)
{
    (void)self;
    CHECK(disabled && !busy && (APTR)base.active != message);
    last_reply = message;
    ++replies;
}

static void copyBytes(struct ExecIFace* self, CONST_APTR from, APTR to, ULONG bytes)
{
    (void)self;
    CHECK(!disabled && !busy);
    memcpy(to, from, bytes);
}

static void initQueue(struct ExecIFace* exec)
{
    exec->Forbid = enter;
    exec->Permit = leave;
    exec->Disable = enter;
    exec->Enable = leave;
    exec->PutMsg = enqueue;
    exec->GetMsg = dequeue;
    exec->Remove = unlinkNode;
    exec->ReplyMsg = reply;
    exec->CopyMem = copyBytes;
    queue.mp_MsgList.lh_Head = (struct Node*)&queue.mp_MsgList.lh_Tail;
    queue.mp_MsgList.lh_TailPred = (struct Node*)&queue.mp_MsgList.lh_Head;

    base.exec = exec;
    base.queue = &queue;
    manager.Data.LibBase = &base.device.dd_Library;
    CHECK(sataManagerMethods[10] == (APTR)-1);
    memcpy(&manager.Obtain, sataManagerMethods, 10 * sizeof(APTR));
}

static void runRequest(struct IOStdReq* io, UWORD command, APTR data, ULONG size, ULONG low, ULONG high)
{
    unsigned before = replies;
    io->io_Flags = IOF_QUICK;
    io->io_Command = command;
    io->io_Data = data;
    io->io_Length = size;
    io->io_Offset = low;
    io->io_Actual = high;
    manager.BeginIO((struct IORequest*)io);
    CHECK(!io->io_Flags && !io->io_Error && replies == before);
    CHECK(serviceSataRequest(&base) && !base.active && !disabled);
    CHECK(last_reply == &io->io_Message && replies == before + 1);
}

static UBYTE buffer[AHCI_BUFFER_BYTES], data[AHCI_BUFFER_BYTES + 512];
static unsigned calls, cancel_at, fail_at;
static uint64_t last_block;
static enum AtaOperation last_operation;

// Only the transport is replaced. The dispatch, SCSI and volume checks are
// the production objects linked from the PowerPC archive.
int commandPolledAhci(struct AhciPolledPort* port, enum AtaOperation op, uint64_t block, uint32_t count)
{
    CHECK(!disabled && !busy && base.active && port->transfer.dma->buffer == buffer);
    CHECK(count <= sizeof(buffer) / 512);
    last_block = block;
    last_operation = op;
    busy = 1;
    if (++calls == cancel_at) {
        manager.AbortIO((struct IORequest*)base.active);
    }

    if (op == ATA_READ) {
        memset(buffer, calls, count * 512);
    }

    busy = 0;
    return calls != fail_at;
}

static void checkBootProbe(struct IOStdReq* io, const struct AhciDiskUnit* unit)
{
    // OS4 diskboot probes a unit with a short INQUIRY before reading its RDB.
    UBYTE inquiry[] = { 0x12, 0, 0, 0, 8, 0 };
    UBYTE reply[9];
    memset(reply, 0xff, sizeof(reply));
    struct SCSICmd scsi = {
        .scsi_Command = inquiry, .scsi_CmdLength = sizeof(inquiry),
        .scsi_Flags = SCSIF_READ, .scsi_Data = (void*)reply, .scsi_Length = 8
    };

    runRequest(io, HD_SCSICMD, &scsi, sizeof(scsi), 0, 0);
    CHECK(!io->io_Error && !scsi.scsi_Status && scsi.scsi_Actual == 8);
    CHECK(reply[0] == DG_DIRECT_ACCESS && reply[1] == 0 && reply[8] == 0xff);

    struct DriveGeometry geometry;
    runRequest(io, TD_GETGEOMETRY, &geometry, sizeof(geometry), 0, 0);
    CHECK(!io->io_Error && io->io_Actual == sizeof(geometry));
    CHECK(geometry.dg_SectorSize == 512 && geometry.dg_DeviceType == DG_DIRECT_ACCESS);

    runRequest(io, CMD_READ, data, geometry.dg_SectorSize, 0, 0);
    CHECK(!io->io_Error && io->io_Actual == geometry.dg_SectorSize);
    CHECK(last_operation == ATA_READ && last_block == unit->volume.first);
}

int main(void)
{
    struct ExecIFace exec = {0};
    initQueue(&exec);
    struct AhciDma dma = { .buffer = buffer };
    struct AhciPolledPort port = {
        .running = 1, .transfer = { .exec = &exec, .dma = &dma },
        .identity = { .sectors = UINT64_C(1) << 34, .sector_bytes = 512, .lba48 = 1, .flush_command = 0xea }
    };
    struct AhciDiskUnit unit = { .number = 1, .volume = { &port, 2048, UINT64_C(1) << 33 } };
    base.disks.units = &unit;
    struct IOStdReq io = {0};
    struct IORequest* req = (void*)&io;
    manager.Open(req, 1, 0);
    CHECK(io.io_Error == IOERR_OPENFAIL);
    io.io_Message.mn_Length = sizeof(io);
    manager.Open(req, 0, 0);
    CHECK(io.io_Error == IOERR_OPENFAIL);
    io.io_Device = &base.device;
    manager.Open(req, 1, 0);
    CHECK(!io.io_Error && io.io_Unit == &unit.unit && unit.unit.unit_OpenCnt == 1);

    struct NSDeviceQueryResult result = {0};
    runRequest(&io, NSCMD_DEVICEQUERY, &result, sizeof(result), 0, 0);
    CHECK(!io.io_Error && io.io_Actual == sizeof(result) && result.DeviceType == NSDEVTYPE_TRACKDISK);
    CHECK(result.SupportedCommands[0] == CMD_READ);
    struct DriveGeometry geometry;
    runRequest(&io, TD_GETGEOMETRY, &geometry, sizeof(geometry), 0, 0);
    CHECK(!io.io_Error && geometry.dg_TotalSectors == UINT32_MAX && geometry.dg_SectorSize == 512);
    runRequest(&io, CMD_READ, data, 511, 0, 0);
    CHECK(io.io_Error == IOERR_BADLENGTH);
    runRequest(&io, CMD_READ, (APTR)0xffffff80UL, 512, 0, 0);
    CHECK(io.io_Error == IOERR_BADADDRESS);
    runRequest(&io, NSCMD_TD_WRITE64, data, 1024, 0xfffffe00UL, 1023);
    CHECK(io.io_Error == TDERR_SeekError && !io.io_Actual && !calls);

    runRequest(&io, NSCMD_TD_READ64, data, sizeof(data), 512, 1);
    CHECK(!io.io_Error && io.io_Actual == sizeof(data) && data[0] == 1 && data[sizeof(data)-1] == 2);
    CHECK(last_block == 2048 + 8388608 + 129 && calls == 2);
    runRequest(&io, TD_WRITE64, data, sizeof(data), 0, 1);
    CHECK(!io.io_Error && io.io_Actual == sizeof(data) && buffer[0] == 2 && last_operation == ATA_WRITE);
    CHECK(last_block == 2048 + 8388608 + 128 && calls == 4);

    fail_at = calls + 2;
    runRequest(&io, CMD_READ, data, sizeof(data), 0, 0);
    CHECK(io.io_Error == TDERR_NotSpecified && io.io_Actual == sizeof(buffer) && data[sizeof(buffer)] == 2);
    cancel_at = calls + 1;
    runRequest(&io, CMD_READ, data, sizeof(data), 0, 0);
    CHECK(io.io_Error == IOERR_ABORTED && io.io_Actual == sizeof(buffer) && calls == cancel_at);
    CHECK(last_block == 2048);

    struct IOStdReq second = io, third = io;
    io.io_Command = second.io_Command = third.io_Command = CMD_CLEAR;
    unsigned before = replies;
    manager.BeginIO(req);
    manager.BeginIO((struct IORequest*)&second);
    manager.BeginIO((struct IORequest*)&third);
    manager.AbortIO((struct IORequest*)&second);
    CHECK(last_reply == &second.io_Message && second.io_Error == IOERR_ABORTED && !second.io_Actual);
    CHECK(serviceSataRequest(&base) && last_reply == &io.io_Message && !io.io_Error);
    CHECK(serviceSataRequest(&base) && last_reply == &third.io_Message);
    manager.AbortIO(req);
    CHECK(!serviceSataRequest(&base) && replies == before + 3);

    UBYTE cdb[16] = {0x9e, 0x10};
    cdb[13] = 32;
    UBYTE sense[18];
    struct SCSICmd scsi = {
        .scsi_Command = cdb, .scsi_CmdLength = 16, .scsi_Flags = SCSIF_READ | SCSIF_AUTOSENSE,
        .scsi_Data = (void*)data, .scsi_Length = sizeof(data),
        .scsi_SenseData = sense, .scsi_SenseLength = sizeof(sense)
    };
    runRequest(&io, HD_SCSICMD, &scsi, sizeof(scsi), 0, 0);
    CHECK(!io.io_Error && scsi.scsi_Actual == 32 && data[3] == 1 && data[7] == 255 && data[10] == 2);
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = 0x88;
    cdb[5] = 2;
    cdb[13] = 1;
    runRequest(&io, HD_SCSICMD, &scsi, sizeof(scsi), 0, 0);
    CHECK(io.io_Error == HFERR_BadStatus && scsi.scsi_Status == 2 && sense[2] == 5 && sense[12] == 0x21);
    cdb[0] = 0x8a;
    cdb[1] = 8;
    cdb[5] = 0;
    scsi.scsi_Flags = 0;
    before = calls;
    runRequest(&io, HD_SCSICMD, &scsi, sizeof(scsi), 0, 0);
    CHECK(!io.io_Error && scsi.scsi_Actual == 512 && calls == before + 2 && last_operation == ATA_FLUSH);

    checkBootProbe(&io, &unit);

    port.running = 0;
    port.transfer.dma = NULL;
    runRequest(&io, CMD_WRITE, data, 512, 0, 0);
    CHECK(io.io_Error == TDERR_NotSpecified && !io.io_Actual);
    runRequest(&io, TD_CHANGESTATE, NULL, 0, 0, 0);
    CHECK(io.io_Actual && !io.io_Error);
    manager.Close(req);
    CHECK(!unit.unit.unit_OpenCnt && !base.device.dd_Library.lib_OpenCnt);
    return 0;
}
