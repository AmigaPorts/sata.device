/* SPDX-License-Identifier: MPL-2.0 */
#include "os4/controller.h"
#include "os4/discovery.h"

#include <exec/exec.h>
#include <interfaces/exec.h>
#include <interfaces/pcie.h>
#include <interfaces/timer.h>
#include <libraries/pcitags.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { printf("Failed at line %d\n", __LINE__); exit(1); } } while (0)

enum {
    NO_FAULT, NO_PORT, NO_REQUEST, OPEN_ERROR, NO_TIMER, BUSY, NO_REGION, BIOS_TIMEOUT,
    NO_MASTER, BAD_DMA, STUCK, RESTORE_ERROR, RELEASE_ERROR, IGNORE_DISABLE, RESTART_FIS,
    LATE_COMMAND, LATE_TAG, LOST_OWNERSHIP, BIOS_RETURN, BIOS_DURING_STOP,
    EARLIER_COMMAND, EARLIER_TAG, EARLIER_FIS, PORTS_CHANGED,
    SHORT_MAP, MAP_CHANGE, RESET_DURING_SCAN, BIOS_ON_DISABLE,
    MASTER_BIOS, MASTER_BUSY, MASTER_LOST, MASTER_COMMAND, MASTER_TAG, MASTER_RESTART, MASTER_STUCK,
    MASTER_MAP_CHANGE, MASTER_RESET
};

static struct MsgPort reply;
static struct TimeRequest delay;
static struct Device device;
static struct TimerIFace timer;
static struct pci_dev board = {.devclass = 0x010601};
static ULONG registers[0x280 / 4];
static ULONG* const port = registers + 0x200 / 4;
static UBYTE data[AHCI_ALLOCATION_BYTES] __attribute__((aligned(1024)));
static unsigned fault, stage, mapped, master, pinned, depth, waits, engines;
static unsigned dma_requests;
static UWORD command, expected_command;
static struct Library library;
static struct PCIEIFace* interface;
static unsigned opened, acquired, allocated, fail_at, requests, commands;

static struct Library* openLibrary(struct ExecIFace* self, CONST_STRPTR name, ULONG version)
{
    (void)self;
    CHECK(!opened && !strcmp(name, "pcie.library") && version == 2);
    opened = 1;
    return &library;
}

static APTR closeLibrary(struct ExecIFace* self, struct Library* base)
{
    (void)self;
    CHECK(opened && !acquired && base == &library && !allocated);
    opened = 0;
    return NULL;
}

static struct pci_dev* findBoard(struct PCIEIFace* self, ULONG devclass, struct pci_dev* previous)
{
    CHECK(self == interface && acquired && devclass == 0x010601 && (!previous || previous == &board));
    return previous ? NULL : &board;
}

static APTR allocVec(struct ExecIFace* self, ULONG bytes, const struct TagItem* tags)
{
    (void)self;
    CHECK(acquired && tags[1].ti_Tag == AVT_ClearWithValue && !tags[1].ti_Data);
    if (++requests == fail_at) {
        return NULL;
    }

    ++allocated;
    return calloc(1, bytes);
}

static void freeVec(struct ExecIFace* self, APTR ptr)
{
    (void)self;
    CHECK(acquired && allocated && ptr);
    --allocated;
    free(ptr);
}

static APTR allocate(struct ExecIFace* self, ULONG type, const struct TagItem* tags)
{
    (void)self;
    if (type == ASOT_PORT) {
        CHECK(!stage && !tags);
        stage = fault == NO_PORT ? 0 : 1;
        return stage ? &reply : NULL;
    }

    CHECK(type == ASOT_IOREQUEST && stage == 1 && tags[0].ti_Tag == ASOIOR_Size &&
        tags[0].ti_Data == sizeof(delay) && tags[1].ti_Tag == ASOIOR_ReplyPort &&
        tags[1].ti_Data == (ULONG)&reply);
    if (fault == NO_REQUEST) {
        return NULL;
    }

    stage = 2;
    return &delay;
}

static void release(struct ExecIFace* self, ULONG type, APTR object)
{
    (void)self;
    CHECK(!board.owner && !pinned && !mapped);
    CHECK((stage == 2 && type == ASOT_IOREQUEST && object == &delay) ||
        (stage == 1 && type == ASOT_PORT && object == &reply));
    --stage;
}

static LONG openTimer(struct ExecIFace* self, CONST_STRPTR name, ULONG unit, struct IORequest* req, ULONG flags)
{
    (void)self;
    CHECK(stage == 2 && !strcmp(name, TIMERNAME) && unit == UNIT_MICROHZ && req == &delay.Request && !flags);
    if (fault == OPEN_ERROR) {
        return -1;
    }

    stage = 3;
    req->io_Device = &device;
    return 0;
}

static APTR closeTimer(struct ExecIFace* self, struct IORequest* req)
{
    (void)self;
    CHECK(stage == 3 && req == &delay.Request);
    stage = 2;
    return NULL;
}

static struct Interface* obtain(struct ExecIFace* self, struct Library* base, CONST_STRPTR name, ULONG version,
    const struct TagItem* tags)
{
    (void)self;
    if (base == &library) {
        CHECK(opened && !acquired && !strcmp(name, "main") && version == 1 && !tags);
        acquired = 1;
        return (struct Interface*)interface;
    }

    CHECK(stage == 3 && base == (struct Library*)&device && !strcmp(name, "main") && version == 1 && !tags);
    if (fault == NO_TIMER) {
        return NULL;
    }

    stage = 4;
    return (struct Interface*)&timer;
}

static void drop(struct ExecIFace* self, struct Interface* iface)
{
    (void)self;
    if (iface == (struct Interface*)interface) {
        CHECK(acquired && !stage && !mapped && !pinned && !board.owner);
        acquired = 0;
        return;
    }

    CHECK(stage == 4 && iface == (struct Interface*)&timer);
    stage = 3;
}

static ULONG clockRead(struct TimerIFace* self, struct EClockVal* value)
{
    CHECK(self == &timer && stage == 4);
    value->ev_hi = 0;
    value->ev_lo = waits;
    return 1000;
}

static BYTE waitTimer(struct ExecIFace* self, struct IORequest* req)
{
    (void)self;
    CHECK(stage == 4 && req == &delay.Request && req->io_Command == TR_ADDREQUEST);
    CHECK(!delay.Time.Seconds && delay.Time.Microseconds == 1000);
    if (++waits == 3 && fault != BIOS_TIMEOUT) {
        registers[HBA_BOHC / 4] = 2;
    }
    return 0;
}

static BOOL owner(struct PCIEIFace* self, struct pci_dev* dev, struct TagItem* tags)
{
    (void)self;
    CHECK(stage == 4 && dev == &board && tags[0].ti_Tag == PRM_BoardOwner && !tags[1].ti_Tag);
    if (tags[0].ti_Data) {
        CHECK(!board.owner);
        if (fault == BUSY) {
            return FALSE;
        }
    } else {
        CHECK(board.owner && command == expected_command && !mapped && !pinned);
        if (fault == RELEASE_ERROR) {
            return FALSE;
        }
    }
    board.owner = (struct Node*)tags[0].ti_Data;
    return TRUE;
}

static ULONG attributes(struct PCIEIFace* self, struct pci_dev* dev, struct TagItem* tags)
{
    (void)self;
    CHECK(dev == &board && dev->owner && tags[0].ti_Tag == PRM_MemoryAddr5 &&
        tags[1].ti_Tag == PRM_MemorySize5 && tags[2].ti_Tag == PRM_MemoryFlags5);
    *(ULONG*)tags[0].ti_Data = (ULONG)registers;
    *(ULONG*)tags[1].ti_Data = sizeof(registers);
    *(ULONG*)tags[2].ti_Data = 0;
    return 3;
}

static APTR translate(struct PCIEIFace* self, APTR ptr, struct pci_dev* dev)
{
    (void)self;
    CHECK(dev == &board && dev->owner);
    if (ptr == registers) {
        return (APTR)0x4000;
    }

    CHECK(pinned && (UBYTE*)ptr >= data && (UBYTE*)ptr < data + sizeof(data));
    return (APTR)(0x10000 + ((UBYTE*)ptr - data) + (fault == BAD_DMA && ptr != data));
}

static APTR region(struct PCIEIFace* self, struct pci_dev* dev, ULONG address, ULONG size)
{
    (void)self;
    CHECK(dev == &board && address == 0x4000 && size == sizeof(registers) && !mapped);
    mapped = fault != NO_REGION;
    return mapped ? registers : NULL;
}

static void unmap(struct PCIEIFace* self, struct pci_dev* dev, APTR ptr)
{
    (void)self;
    CHECK(dev == &board && ptr == registers && mapped && command == expected_command && !depth);
    mapped = 0;
}

static UWORD readWord(struct PCIEIFace* self, UBYTE reg, struct pci_dev* dev)
{
    (void)self;
    CHECK(dev == &board && reg == 4);
    return command;
}

static void writeWord(struct PCIEIFace* self, UBYTE reg, UWORD value, struct pci_dev* dev)
{
    (void)self;
    CHECK(dev == &board && reg == 4 && mapped && !depth && !(value & 4));
    if (command & PCI_MASTER) {
        CHECK(fault < EARLIER_COMMAND || fault > PORTS_CHANGED);
        if (fault == MASTER_RESTART) {
            CHECK(port[PORT_CMD / 4] == CMD_FIS_ENABLE);
        } else {
            CHECK(!((port[PORT_CMD / 4] | registers[(0x100 + PORT_CMD) / 4]) & 0xc011));
        }

        if (fault == IGNORE_DISABLE || fault == MASTER_STUCK) {
            return;
        }

        if (fault == RESTART_FIS) {
            registers[(0x100 + PORT_CMD) / 4] |= CMD_FIS_ENABLE;
        }

        if (fault == BIOS_RETURN) {
            registers[HBA_BOHC / 4] |= BIOS_OWNED;
        }
    }

    if (value || fault != RESTORE_ERROR) {
        command = value;
    }
}

static BOOL enableMaster(struct PCIEIFace* self, struct pci_dev* dev)
{
    (void)self;
    CHECK(dev == &board && command == 2);
    CHECK(!((port[PORT_CMD / 4] | registers[(0x100 + PORT_CMD) / 4]) & 0xc011));
    ++master;
    if (fault != NO_MASTER) {
        command |= 4;
    }

    switch (fault) {
        case MASTER_BIOS:
        case MASTER_STUCK:
            registers[HBA_BOHC / 4] |= BIOS_OWNED;
            break;
        case MASTER_BUSY:
            registers[HBA_BOHC / 4] |= BIOS_BUSY;
            break;
        case MASTER_LOST:
            registers[HBA_BOHC / 4] = 0;
            break;
        case MASTER_COMMAND:
            port[PORT_CI / 4] = 1;
            break;
        case MASTER_TAG:
            port[PORT_SACT / 4] = 1;
            break;
        case MASTER_RESTART:
            port[PORT_CMD / 4] = CMD_FIS_ENABLE;
            break;
    }

    return TRUE;
}

static ULONG readLong(struct PCIEIFace* self, APTR address)
{
    (void)self;
    ULONG offset = (ULONG)address - (ULONG)registers;
    CHECK(mapped && (command & 2) && offset < sizeof(registers) && !(offset & 3));
    CHECK(offset < 0x180 || offset >= 0x200);
    CHECK(offset != HBA_CAP2 || registers[HBA_VS / 4] >= 0x10200);
    CHECK(offset != HBA_BOHC || (registers[HBA_VS / 4] >= 0x10200 && (registers[HBA_CAP2 / 4] & 1)));
    CHECK(fault != SHORT_MAP || offset < 0x100);

    if (offset == 0x200 + PORT_SACT) {
        if (fault == MAP_CHANGE) {
            registers[HBA_PI / 4] = 4;
        } else if (fault == RESET_DURING_SCAN) {
            registers[HBA_GHC / 4] |= HBA_RESET;
        } else if (command & PCI_MASTER) {
            if (fault == MASTER_MAP_CHANGE) {
                registers[HBA_PI / 4] = 4;
            } else if (fault == MASTER_RESET) {
                registers[HBA_GHC / 4] |= HBA_RESET;
            }
        }
    }

    return registers[offset / 4];
}

static void writeLong(struct PCIEIFace* self, ULONG value, APTR address)
{
    CHECK(fault < MASTER_BIOS || !(command & PCI_MASTER));
    ULONG old = readLong(self, address);
    ULONG offset = (ULONG)address - (ULONG)registers;
    if (fault >= EARLIER_COMMAND && fault <= PORTS_CHANGED) {
        CHECK(offset != HBA_IS);
    }

    if (offset == HBA_BOHC) {
        CHECK((value & 2) && !(value & 8));
    } else {
        CHECK(!(registers[HBA_BOHC / 4] & 0x11));
    }

    if (offset == 0x200 + PORT_CMD && !(value & CMD_FIS_ENABLE)) {
        if (fault == EARLIER_COMMAND) {
            registers[(0x100 + PORT_CI) / 4] = 1;
        } else if (fault == EARLIER_TAG) {
            registers[(0x100 + PORT_SACT) / 4] = 1;
        } else if (fault == EARLIER_FIS) {
            registers[(0x100 + PORT_CMD) / 4] = CMD_FIS_ENABLE;
        } else if (fault == PORTS_CHANGED) {
            registers[HBA_PI / 4] = 4;
        }
    }

    if (fault == LATE_COMMAND || fault == LATE_TAG) {
        CHECK(offset < 0x200);
        if (offset == 0x100 + PORT_IS) {
            unsigned active = fault == LATE_COMMAND ? PORT_CI : PORT_SACT;
            port[active / 4] = 1;
        }
    }

    if (fault == BIOS_DURING_STOP && offset == 0x100 + PORT_CMD) {
        registers[HBA_BOHC / 4] |= BIOS_BUSY;
    }

    if (fault == BIOS_ON_DISABLE && offset == HBA_GHC) {
        registers[HBA_BOHC / 4] |= BIOS_OWNED;
    }

    if (fault == LOST_OWNERSHIP) {
        CHECK(offset < 0x200);
        if (offset == 0x100 + PORT_IS) {
            registers[HBA_BOHC / 4] = 0;
        }
    }

    if (offset >= 0x100) {
        ++engines;
    }
    if (offset == 0x200 + PORT_CMD && fault == STUCK) {
        value |= old & 0x8000;
    }
    if (offset == 0x200 + PORT_IS || offset == HBA_IS) {
        value = old & ~value;
    }
    if (offset == 0x200 + PORT_CI) {
        UBYTE* fis = data + AHCI_TABLE_OFFSET;
        UBYTE* buffer = data + AHCI_DATA_OFFSET;
        CHECK(command == 6 && pinned && depth == (fis[2] == 0xe7 ? 3U : 4U));
        ++commands;
        data[5] = fis[2] == 0xe7 ? 0 : 2;
        if (fis[2] == 0xec) {
            memset(buffer, 0, 512);
            buffer[99] = 3;
            buffer[121] = 16;
            buffer[166] = 0;
            buffer[167] = 0x50;
        } else if (fis[2] == 0xc8 && !fis[4] && !fis[5]) {
            // MBR with one valid container and a second overlapping entry.
            memset(buffer, 0, 512);
            buffer[510] = 0x55;
            buffer[511] = 0xaa;
            for (unsigned i = 0; i < 2; ++i) {
                UBYTE* entry = buffer + 446 + 16 * i;
                entry[4] = 0x76;
                entry[8] = 64 + i;
                entry[12] = 32;
            }
        } else if (fis[2] == 0xe7) {
            CHECK(!fis[4] && !fis[5]);
        } else {
            CHECK((fis[2] == 0xc8 || fis[2] == 0xca) && fis[4] == 95 && !fis[5]);
        }

        value = 0;
    }
    registers[offset / 4] = value;
}

static APTR allocateDma(struct PCIEIFace* self, struct pci_dev* dev, ULONG size, ULONG flags)
{
    (void)self;
    CHECK(dev == &board && !pinned && command == 6 && size == sizeof(data) && !flags);
    ++dma_requests;
    pinned = 1;
    return data;
}

static void freeDma(struct PCIEIFace* self, struct pci_dev* dev, APTR ptr, ULONG size)
{
    (void)self;
    CHECK(dev == &board && ptr == data && pinned && !depth && size == sizeof(data));
    CHECK(!(port[PORT_CMD / 4] & 0xc011));
    pinned = 0;
}

static ULONG start(struct ExecIFace* self, CONST_APTR data_ptr, ULONG size, ULONG flags)
{
    (void)self;
    (void)data_ptr;
    (void)size;
    (void)flags;
    CHECK(pinned && depth < 4);
    ++depth;
    return 1;
}

static void end(struct ExecIFace* self, CONST_APTR data_ptr, ULONG size, ULONG flags)
{
    (void)self;
    (void)data_ptr;
    (void)size;
    (void)flags;
    CHECK(pinned && depth);
    --depth;
}

int main(void)
{
    static struct AhciPolledController controller;
    static struct ExecIFace exec = {
        .OpenLibrary = openLibrary, .CloseLibrary = closeLibrary, .AllocVecTagList = allocVec, .FreeVec = freeVec,
        .AllocSysObject = allocate, .FreeSysObject = release, .OpenDevice = openTimer, .CloseDevice = closeTimer,
        .GetInterface = obtain, .DropInterface = drop, .DoIO = waitTimer, .StartDMA = start, .EndDMA = end
    };
    static struct PCIEIFace pci = {
        .pci_find_class = findBoard,
        .GetBoardAttrsA = attributes, .SetBoardAttrsA = owner, .ObtainPCIRegion = region, .ReleasePCIRegion = unmap,
        .pci_logic_to_physic_addr = translate, .pci_read_config_word = readWord, .pci_write_config_word = writeWord,
        .pci_inl = readLong, .pci_outl = writeLong, .pci_set_master = enableMaster,
        .AllocateDMAMemoryForBoard = allocateDma, .ReleaseDMAMemoryForBoard = freeDma
    };

    timer.ReadEClock = clockRead;
    registers[HBA_VS / 4] = 0x10300;
    registers[HBA_CAP2 / 4] = 1;
    registers[HBA_PI / 4] = 5;
    registers[HBA_GHC / 4] = 0x80000002;
    port[PORT_CMD / 4] = 0x11;
    registers[(0x100 + PORT_CMD) / 4] = 0x11;
    port[PORT_SIG / 4] = 0x101;
    port[PORT_SSTS / 4] = 3;

    for (fault = NO_PORT; fault <= BIOS_TIMEOUT; ++fault) {
        registers[HBA_BOHC / 4] = 0x19;
        CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
        CHECK(!controller.exec && !stage && !mapped && !command && !board.owner && !master && !engines);
    }

    CHECK(waits == 2025);
    waits = 0;
    fault = NO_FAULT;
    port[PORT_SACT / 4] = 1;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(waits == 3 && !master && !engines && registers[HBA_GHC / 4] == 0x80000002);
    port[PORT_SACT / 4] = 0;
    fault = SHORT_MAP;
    registers[HBA_PI / 4] |= 8;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(!master && !engines);
    registers[HBA_PI / 4] = 5;

    // The final queue read or interrupt disable can invalidate the scan.
    for (fault = MAP_CHANGE; fault <= BIOS_ON_DISABLE; ++fault) {
        CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
        CHECK(!master && !engines && !mapped && !board.owner && !command);
        CHECK(registers[HBA_PI / 4] == (fault == MAP_CHANGE ? 4 : 5));
        CHECK(!!(registers[HBA_GHC / 4] & HBA_RESET) == (fault == RESET_DURING_SCAN));
        CHECK(!!(registers[HBA_GHC / 4] & HBA_INTERRUPTS) == (fault != BIOS_ON_DISABLE));
        CHECK(!!(registers[HBA_BOHC / 4] & BIOS_OWNED) == (fault == BIOS_ON_DISABLE));

        registers[HBA_PI / 4] = 5;
        registers[HBA_GHC / 4] = HBA_AHCI | HBA_INTERRUPTS;
        registers[HBA_BOHC / 4] = OS_OWNED;
    }

    // Firmware becomes busy between stopping commands and FIS reception.
    command = expected_command = PCI_MEMORY | PCI_MASTER;
    fault = BIOS_DURING_STOP;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == expected_command && !master && !mapped && !board.owner);
    CHECK(registers[(0x100 + PORT_CMD) / 4] == CMD_FIS_ENABLE);

    // Lose the semaphore between ports, then separately observe firmware
    // reasserting ownership after bus mastering has been turned off.
    registers[HBA_BOHC / 4] = OS_OWNED;
    fault = LOST_OWNERSHIP;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == expected_command && !master && !mapped && !board.owner);
    CHECK(port[PORT_CMD / 4] == 0x11 && !registers[HBA_BOHC / 4]);

    expected_command = PCI_MEMORY;
    fault = BIOS_RETURN;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == expected_command && !master && !mapped && !board.owner);
    CHECK(registers[HBA_BOHC / 4] & BIOS_OWNED);

    registers[HBA_BOHC / 4] = 0;
    command = expected_command = 0;
    registers[HBA_VS / 4] = 0x10100;
    fault = NO_MASTER;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(master == 1 && !command && !stage && !board.owner);

    // A busy firmware port must keep its original command. Once the
    // engines are ours, a failed disable must block the new DMA request.
    command = expected_command = PCI_MEMORY | PCI_MASTER;
    port[PORT_CI / 4] = 1;
    fault = NO_FAULT;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == expected_command && master == 1 && !board.owner);
    port[PORT_CI / 4] = 0;

    // Port 2 becomes busy after port 0 has stopped. No write to port 2
    // or change to the inherited command is safe at this point.
    for (fault = LATE_COMMAND; fault <= LATE_TAG; ++fault) {
        unsigned active = fault == LATE_COMMAND ? PORT_CI : PORT_SACT;

        port[PORT_CMD / 4] = CMD_LIST_ENABLE | CMD_FIS_ENABLE;
        CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
        CHECK(port[active / 4] == 1 && port[PORT_CMD / 4] == (CMD_LIST_ENABLE | CMD_FIS_ENABLE));
        CHECK(command == expected_command && master == 1 && !mapped && !board.owner);
        port[active / 4] = 0;
    }

    // Port 0 or the implemented mask changes while port 2 is stopping.
    // No PCI command write is safe until the entire scan is stable.
    for (fault = EARLIER_COMMAND; fault <= PORTS_CHANGED; ++fault) {
        port[PORT_CMD / 4] = CMD_LIST_ENABLE | CMD_FIS_ENABLE;
        CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
        CHECK(command == expected_command && master == 1 && !mapped && !board.owner);
        registers[(0x100 + PORT_CI) / 4] = 0;
        registers[(0x100 + PORT_SACT) / 4] = 0;
        registers[(0x100 + PORT_CMD) / 4] = 0;
        registers[HBA_PI / 4] = 5;
    }

    expected_command = PCI_MEMORY;
    port[PORT_CMD / 4] = CMD_LIST_ENABLE | CMD_FIS_ENABLE;
    fault = IGNORE_DISABLE;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == (PCI_MEMORY | PCI_MASTER) && master == 1 && mapped && board.owner);
    fault = NO_FAULT;
    CHECK(closePolledAhciController(&controller));
    CHECK(command == PCI_MEMORY && !board.owner);

    command |= PCI_MASTER;
    fault = RESTART_FIS;
    CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(command == PCI_MEMORY && master == 1 && !mapped && !board.owner);
    CHECK(registers[(0x100 + PORT_CMD) / 4] & CMD_FIS_ENABLE);

    fault = NO_FAULT;
    command |= PCI_MASTER;
    CHECK(openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(master == 2 && command == (PCI_MEMORY | PCI_MASTER));
    CHECK(closePolledAhciController(&controller));
    CHECK(command == PCI_MEMORY && !board.owner);

    // Change the handoff during the master request or its final port
    // check. No unit may start or write AHCI registers after the change.
    registers[HBA_VS / 4] = 0x10300;
    for (fault = MASTER_BIOS; fault <= MASTER_RESET; ++fault) {
        unsigned previous = master;
        registers[HBA_BOHC / 4] = OS_OWNED;
        CHECK(!openPolledAhciController(&controller, &exec, &pci, &board));
        CHECK(!controller.ready && master == previous + 1 && !pinned && !dma_requests);
        if (fault == MASTER_STUCK) {
            CHECK(board.owner && mapped && command == (PCI_MEMORY | PCI_MASTER));
            fault = MASTER_BIOS;
            CHECK(closePolledAhciController(&controller));
            fault = MASTER_STUCK;
        }

        CHECK(!mapped && !board.owner && !stage && command == PCI_MEMORY);
        CHECK(port[PORT_CI / 4] == (fault == MASTER_COMMAND));
        CHECK(port[PORT_SACT / 4] == (fault == MASTER_TAG));
        CHECK(port[PORT_CMD / 4] == (fault == MASTER_RESTART ? CMD_FIS_ENABLE : 0));
        CHECK(registers[HBA_PI / 4] == (fault == MASTER_MAP_CHANGE ? 4 : 5));
        CHECK(registers[HBA_GHC / 4] == (HBA_AHCI | (fault == MASTER_RESET ? HBA_RESET : 0)));
        registers[HBA_PI / 4] = 5;
        registers[HBA_GHC / 4] = HBA_AHCI;
        port[PORT_CI / 4] = 0;
        port[PORT_SACT / 4] = 0;
        port[PORT_CMD / 4] = 0;
    }

    registers[HBA_BOHC / 4] = 0;
    registers[HBA_VS / 4] = 0x10100;
    command = expected_command = 0;

    fault = BAD_DMA;
    CHECK(openPolledAhciController(&controller, &exec, &pci, &board));
    CHECK(!openPolledAhciUnit(&controller, 1, NULL));
    CHECK(!openPolledAhciUnit(&controller, 2, NULL) && !pinned && !depth);
    fault = NO_FAULT;
    CHECK(openPolledAhciUnit(&controller, 2, NULL));
    CHECK(controller.units[2].port.identity.sectors == 4096 && pinned && depth == 1);

    fault = STUCK;
    port[PORT_CMD / 4] |= 0x8000;
    CHECK(!closePolledAhciController(&controller) && pinned && depth && mapped && board.owner && stage == 4);
    port[PORT_CMD / 4] &= ~0x8000UL;
    fault = RESTORE_ERROR;
    CHECK(!closePolledAhciController(&controller) && !pinned && !depth && mapped && board.owner);
    fault = RELEASE_ERROR;
    CHECK(!closePolledAhciController(&controller) && !mapped && !command && board.owner);
    fault = NO_FAULT;
    CHECK(closePolledAhciController(&controller) && !stage && !board.owner);
    CHECK(closePolledAhciController(&controller));

    struct AhciInventory inventory = {0};
    interface = &pci;
    for (fail_at = 1; fail_at <= 3; ++fail_at) {
        requests = 0;
        CHECK(!discoverAhciDisks(&inventory, &exec));
        CHECK(!opened && !allocated && !inventory.exec && !inventory.units && !pinned);
    }

    fail_at = 0;
    fault = BUSY;
    CHECK(discoverAhciDisks(&inventory, &exec) && !inventory.count && !inventory.hosts);
    CHECK(releaseAhciDisks(&inventory));

    fault = NO_FAULT;
    dma_requests = 0;
    port[PORT_SSTS / 4] = 0;
    unsigned start = waits;
    CHECK(discoverAhciDisks(&inventory, &exec) && !inventory.count && !inventory.hosts);
    CHECK(waits - start == 1000 && !dma_requests);
    CHECK(releaseAhciDisks(&inventory));

    // Staggered spin-up and cold-presence ports start their own detection interval.
    registers[HBA_CAP / 4] = 1U << 27;
    start = waits;
    CHECK(discoverAhciDisks(&inventory, &exec) && !inventory.count && !inventory.hosts);
    CHECK(waits - start == 2000 && !dma_requests);
    CHECK((registers[(0x100 + PORT_CMD) / 4] & 2) && (port[PORT_CMD / 4] & 2));
    CHECK(releaseAhciDisks(&inventory));

    registers[HBA_CAP / 4] = 0;
    registers[(0x100 + PORT_CMD) / 4] = 0;
    port[PORT_CMD / 4] = 1U << 20;
    start = waits;
    CHECK(discoverAhciDisks(&inventory, &exec) && !inventory.count && !inventory.hosts);
    CHECK(waits - start == 2000 && !dma_requests);
    CHECK(port[PORT_CMD / 4] & 4);
    CHECK(releaseAhciDisks(&inventory));

    port[PORT_CMD / 4] = 0;
    port[PORT_SSTS / 4] = 3;
    CHECK(discoverAhciDisks(&inventory, &exec) && inventory.count == 2 && allocated == 3);
    // Both ports are implemented, but only port 2 has a link.
    CHECK(dma_requests == 1);
    CHECK(!discoverAhciDisks(&inventory, &exec));
    CHECK(!inventory.units->number && inventory.units->volume.count == 4096);
    CHECK(inventory.last == inventory.units->next && inventory.last->number == 1 && !inventory.last->next);

    struct AhciVolume* alias = &inventory.last->volume;
    CHECK(alias->port->number == 2 && alias->first == 64 && alias->count == 32);
    unsigned before = commands;
    CHECK(!commandAhciVolume(alias, ATA_READ, UINT64_MAX, 1));
    CHECK(!commandAhciVolume(alias, ATA_WRITE, 31, 2));
    CHECK(!commandAhciVolume(alias, ATA_READ, 32, 1));
    CHECK(!commandAhciVolume(alias, ATA_IDENTIFY, 0, 0));
    CHECK(!commandAhciVolume(alias, ATA_FLUSH, 1, 0));
    CHECK(commands == before);
    CHECK(commandAhciVolume(alias, ATA_READ, 31, 1));
    CHECK(commandAhciVolume(alias, ATA_WRITE, 31, 1));
    CHECK(commandAhciVolume(alias, ATA_FLUSH, 0, 0));
    CHECK(commands == before + 3);

    fault = STUCK;
    port[PORT_CMD / 4] |= 0x8000;
    CHECK(!releaseAhciDisks(&inventory) && acquired && pinned && allocated == 1);
    CHECK(!inventory.units && !inventory.last && !inventory.count && inventory.hosts);
    port[PORT_CMD / 4] &= ~0x8000UL;
    fault = NO_FAULT;
    CHECK(releaseAhciDisks(&inventory) && !allocated && !opened && !pinned);
    CHECK(releaseAhciDisks(&inventory));

    return 0;
}
