/* SPDX-License-Identifier: MPL-2.0 */
// Link with src/optical.c and the target SDK. Only the packet port is replaced.
#include "optical.h"

#include <devices/newstyle.h>
#include <devices/scsidisk.h>
#include <devices/trackdisk.h>
#include <exec/errors.h>

#include "trackdisk_compat.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

static ULONG packets;
static ULONG last_block;
static BOOL abort_after_read;
static BOOL short_read;
static UBYTE sense_key;
static UBYTE device_type;
static unsigned identifies;
static BOOL invalid_checksum;
static BOOL partial_inquiry;

static LONG identify(void* drive, UBYTE data[512])
{
    (void)drive;
    ++identifies;

    for (unsigned i = 0; i < 512; ++i) {
        data[i] = 0;
    }

    data[0] = 0x80;
    data[1] = device_type;
    data[54] = 'D';
    data[55] = 'C';
    data[46] = '2';
    data[47] = '1';
    if (invalid_checksum) {
        data[510] = 0xa5;
    }

    return 0;
}

static LONG packet(void* context, const UBYTE* command, UBYTE* data, ULONG length, ULONG* actual)
{
    struct OpticalDrive* drive = context;
    ++packets;
    *actual = 0;

    if (command[0] == 0x12) {
        if (partial_inquiry) {
            data[0] = 5;
            *actual = 1;
        }

        return HFERR_BadStatus;
    }

    if (command[0] == 3 && length == 16 && command[4] == 16) {
        for (unsigned i = 0; i < length; ++i) {
            data[i] = 0;
        }

        data[0] = 0x70;
        data[2] = sense_key;
        data[7] = 10;
        data[12] = 0x55;
        *actual = length;
        return 0;
    }

    if (command[0] == 0x25 && length == 8) {
        // Inclusive last LBA 0x200001, just above the TD64 boundary.
        const UBYTE capacity[] = {0, 0x20, 0, 1, 0, 0, 8, 0};
        for (unsigned i = 0; i < sizeof(capacity); ++i) {
            data[i] = capacity[i];
        }

        *actual = sizeof(capacity);
        return 0;
    }

    if (command[0] != 0x28 || command[7] || !command[8] || length != command[8] * CD_SECTOR ||
        command[8] > (drive->read_limit ? drive->read_limit : 1)) {
        return HFERR_Phase;
    }

    last_block = (ULONG)command[2] << 24 | (ULONG)command[3] << 16 | (ULONG)command[4] << 8 | command[5];
    *actual = short_read ? length - 1 : length;
    for (unsigned i = 0; i < command[8]; ++i) {
        data[i * CD_SECTOR] = last_block + i;
    }
    if (abort_after_read) {
        *drive->abort = TRUE;
    }

    return 0;
}

int main(void)
{
    volatile BOOL abort = FALSE;
    struct OpticalDrive drive = {.abort = &abort, .context = &drive, .packet = packet, .identify = identify};
    struct DriveGeometry geometry;
    struct IOStdReq io = {
        .io_Command = TD_GETGEOMETRY, .io_Length = sizeof(geometry), .io_Data = &geometry
    };

    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && io.io_Actual == sizeof(geometry) && packets == 1);
    CHECK(geometry.dg_SectorSize == CD_SECTOR && geometry.dg_TotalSectors == 0x200002);
    CHECK(geometry.dg_DeviceType == DG_CDROM && (geometry.dg_Flags & DGF_REMOVABLE));

    UBYTE buffer[2 * CD_SECTOR];
    io.io_Command = NSCMD_TD_READ64;
    io.io_Actual = 1;
    io.io_Length = sizeof(buffer);
    io.io_Data = buffer;
    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && io.io_Actual == sizeof(buffer) && packets == 3);
    CHECK(last_block == 0x200001 && buffer[0] == 0 && buffer[CD_SECTOR] == 1);

    io.io_Command = TD_READ64;
    io.io_Actual = 1;
    io.io_Offset = CD_SECTOR;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == TDERR_SeekError && !io.io_Actual && packets == 3);

    io.io_Command = CMD_READ;
    abort_after_read = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == IOERR_ABORTED && io.io_Actual == CD_SECTOR && packets == 4);

    abort_after_read = FALSE;
    abort = FALSE;
    short_read = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == TDERR_TooFewSecs && !io.io_Actual && packets == 5);

    io.io_Command = CMD_WRITE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == TDERR_WriteProt && !io.io_Actual && packets == 5);

    UBYTE command[10] = {0x2a};
    struct SCSICmd scsi = {.scsi_Command = command, .scsi_CmdLength = sizeof(command)};
    io.io_Command = HD_SCSICMD;
    io.io_Data = &scsi;
    io.io_Length = sizeof(scsi);
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == IOERR_NOCMD && !scsi.scsi_CmdActual && !scsi.scsi_Actual && packets == 5);

    UBYTE inquiry[6] = {0x12, 0, 0, 0, 8};
    UBYTE reply[36] = {0};
    reply[8] = 0xaa;
    scsi.scsi_Command = inquiry;
    scsi.scsi_CmdLength = sizeof(inquiry);
    scsi.scsi_Flags = SCSIF_READ;
    scsi.scsi_Data = (UWORD*)reply;
    scsi.scsi_Length = sizeof(reply);
    sense_key = 5;
    device_type = 0x85;
    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && scsi.scsi_Actual == 8 && packets == 7 && identifies == 1);
    CHECK(reply[0] == 5 && reply[1] == 0x80 && reply[4] == 31 && reply[8] == 0xaa);

    inquiry[4] = sizeof(reply);
    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && scsi.scsi_Actual == 36 && identifies == 2);
    CHECK(reply[16] == 'C' && reply[17] == 'D' && reply[32] == '1' && reply[33] == '2');

    device_type = 0;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == HFERR_BadStatus && !scsi.scsi_Actual && identifies == 3);

    sense_key = 6;
    packets = 0;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == HFERR_BadStatus && packets == 4 && identifies == 3);

    inquiry[1] = 1;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == HFERR_BadStatus && packets == 5 && identifies == 3);

    inquiry[1] = 0;
    device_type = 0x85;
    sense_key = 5;
    invalid_checksum = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == HFERR_BadStatus && !scsi.scsi_Actual && identifies == 4);

    partial_inquiry = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == HFERR_BadStatus && scsi.scsi_Actual == 1 && packets == 8 && identifies == 4);

    // Two full packets and a tail. Never read beyond the caller's request.
    static UBYTE sectors[63 * CD_SECTOR];
    drive.read_limit = 31;
    short_read = FALSE;
    packets = 0;
    io.io_Command = CMD_READ;
    io.io_Data = sectors;
    io.io_Offset = 250 * CD_SECTOR;
    io.io_Length = sizeof(sectors);
    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && io.io_Actual == sizeof(sectors) && packets == 3 && last_block == 312);
    for (unsigned i = 0; i < 63; ++i) {
        CHECK(sectors[i * CD_SECTOR] == (UBYTE)(250 + i));
    }

    abort_after_read = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == IOERR_ABORTED && io.io_Actual == 31 * CD_SECTOR && packets == 4);
    abort_after_read = FALSE;
    abort = FALSE;
    short_read = TRUE;
    performOpticalIO(&drive, &io);
    CHECK(io.io_Error == TDERR_TooFewSecs && io.io_Actual == 30 * CD_SECTOR && packets == 5);
    short_read = FALSE;

    UBYTE read12[12] = {0xa8, 0, 0, 0, 0, 7, 0, 0, 0, 32};
    scsi.scsi_Command = read12;
    scsi.scsi_CmdLength = sizeof(read12);
    scsi.scsi_Data = (UWORD*)sectors;
    scsi.scsi_Length = sizeof(sectors);
    io.io_Command = HD_SCSICMD;
    io.io_Length = sizeof(scsi);
    io.io_Data = &scsi;
    performOpticalIO(&drive, &io);
    CHECK(!io.io_Error && scsi.scsi_Actual == 32 * CD_SECTOR && packets == 7 && last_block == 38);
    return 0;
}
