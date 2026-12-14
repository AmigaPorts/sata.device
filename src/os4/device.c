/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/device.h"
#include "disk_io.h"

static ULONG obtain(struct DeviceManagerInterface* self)
{
    return __atomic_fetch_add(&self->Data.RefCount, 1, __ATOMIC_RELAXED);
}

static ULONG release(struct DeviceManagerInterface* self)
{
    return __atomic_fetch_sub(&self->Data.RefCount, 1, __ATOMIC_RELAXED);
}

static void deviceOpen(struct DeviceManagerInterface* self, struct IORequest* request, ULONG number, ULONG flags)
{
    (void)flags;
    struct SataDevice* base = (struct SataDevice*)self->Data.LibBase;
    struct ExecIFace* exec = base->exec;

    exec->Forbid();
    struct AhciDiskUnit* unit = base->disks.units;
    while (unit && unit->number != number) {
        unit = unit->next;
    }

    if (unit && request->io_Message.mn_Length >= sizeof(struct IOStdReq)) {
        request->io_Unit = &unit->unit;
        request->io_Error = 0;
        ++unit->unit.unit_OpenCnt;
        ++base->device.dd_Library.lib_OpenCnt;
    } else {
        request->io_Device = (void*)-1;
        request->io_Unit = (void*)-1;
        request->io_Error = IOERR_OPENFAIL;
    }

    exec->Permit();
}

static APTR deviceClose(struct DeviceManagerInterface* self, struct IORequest* request)
{
    struct SataDevice* base = (struct SataDevice*)self->Data.LibBase;
    struct ExecIFace* exec = base->exec;

    exec->Forbid();
    --request->io_Unit->unit_OpenCnt;
    --base->device.dd_Library.lib_OpenCnt;
    request->io_Unit = (void*)-1;
    request->io_Device = (void*)-1;
    exec->Permit();
    return NULL;
}

static APTR deviceExpunge(struct DeviceManagerInterface* self)
{
    // Like the 68k boot device, the controller task persists until reset.
    (void)self;
    return NULL;
}

static void beginIO(struct DeviceManagerInterface* self, struct IORequest* request)
{
    struct SataDevice* base = (struct SataDevice*)self->Data.LibBase;
    request->io_Error = 0;
    request->io_Flags &= ~IOF_QUICK;
    base->exec->PutMsg(base->queue, &request->io_Message);
}

static void abortIO(struct DeviceManagerInterface* self, struct IORequest* request)
{
    struct SataDevice* base = (struct SataDevice*)self->Data.LibBase;
    struct ExecIFace* exec = base->exec;

    exec->Disable();
    if (base->active == (struct IOStdReq*)request) {
        // Only the worker may finish an in-flight command and return its buffer.
        struct AhciDiskUnit* unit = (void*)request->io_Unit;
        unit->abort = TRUE;
    } else {
        for (struct Node* node = base->queue->mp_MsgList.lh_Head; node->ln_Succ; node = node->ln_Succ) {
            if (node == &request->io_Message.mn_Node) {
                exec->Remove(node);
                request->io_Error = IOERR_ABORTED;
                ((struct IOStdReq*)request)->io_Actual = 0;
                exec->ReplyMsg(&request->io_Message);
                break;
            }
        }
    }

    exec->Enable();
}

BOOL serviceSataRequest(struct SataDevice* base)
{
    struct ExecIFace* exec = base->exec;

    // Pair dequeue and publication with AbortIO's critical section. Keep
    // interrupts enabled while waiting for the controller and copying data.
    exec->Disable();
    struct IOStdReq* request = (struct IOStdReq*)exec->GetMsg(base->queue);
    if (!request) {
        exec->Enable();
        return FALSE;
    }

    struct AhciDiskUnit* unit = (void*)request->io_Unit;
    unit->abort = FALSE;
    base->active = request;
    exec->Enable();

    performIO(request);

    exec->Disable();
    if (unit->abort) {
        request->io_Error = IOERR_ABORTED;
    }

    base->active = NULL;
    exec->ReplyMsg(&request->io_Message);
    exec->Enable();
    return TRUE;
}

const APTR sataManagerMethods[] = {
    obtain, release, NULL, NULL,
    deviceOpen, deviceClose, deviceExpunge, NULL,
    beginIO, abortIO, (APTR)-1
};
