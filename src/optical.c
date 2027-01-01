/* SPDX-License-Identifier: MPL-2.0 */
// Based on Emu68BootOS4/xenon/optical/io.c (MPL-2.0).
// Trackdisk and SCSI-direct request conventions follow the MPL-2.0
// tools/sata.device/src/io.c and scsi.c. No ATA disk emulation.
#include "optical.h"
#include <exec/errors.h>
#include <devices/newstyle.h>
#include <devices/scsidisk.h>
#include <devices/trackdisk.h>

#include "trackdisk_compat.h"

static const UWORD commands[] = {
    CMD_READ, TD_READ64, NSCMD_TD_READ64, TD_GETGEOMETRY, TD_GETDRIVETYPE,
    TD_CHANGENUM, TD_CHANGESTATE, TD_PROTSTATUS, HD_SCSICMD, NSCMD_DEVICEQUERY, 0
};

static bool validBuffer(const void* ptr, ULONG bytes)
{
    return !bytes || (ptr && bytes - 1 <= UINT32_MAX - (ULONG)ptr);
}

static ULONG big(const UBYTE* bytes)
{
    return (ULONG)bytes[0] << 24 | (ULONG)bytes[1] << 16 | (ULONG)bytes[2] << 8 | bytes[3];
}

static LONG capacity(struct OpticalDrive* base)
{
    const UBYTE command[12] = {0x25};
    UBYTE result[8];
    ULONG actual;
    LONG error = base->packet(base->context, command, result, sizeof(result), &actual);

    if (error) {
        return error;
    }
    if (actual != sizeof(result) || big(result + 4) != CD_SECTOR || big(result) == UINT32_MAX) {
        return TDERR_BadDriveType;
    }

    base->blocks = big(result) + 1;
    return 0;
}

static LONG readBlocks(struct OpticalDrive* base, ULONG lba, ULONG blocks, UBYTE* data, ULONG* actual)
{
    if (!base->blocks) {
        LONG error = capacity(base);
        if (error) {
            return error;
        }
    }

    if (lba > base->blocks || blocks > base->blocks - lba) {
        return TDERR_SeekError;
    }

    ULONG limit = base->read_limit ? base->read_limit : 1;
    while (blocks) {
        if (*base->abort) {
            return IOERR_ABORTED;
        }

        ULONG count = blocks < limit ? blocks : limit;
        ULONG length = count * CD_SECTOR;
        UBYTE command[12] = {0x28, 0, lba >> 24, lba >> 16, lba >> 8, lba, 0, 0, count};
        ULONG bytes;
        LONG error = base->packet(base->context, command, data + *actual, length, &bytes);
        if (error) {
            return error;
        }

        if (bytes != length) {
            if (bytes < length) {
                *actual += bytes & ~(CD_SECTOR - 1);
            }
            return TDERR_TooFewSecs;
        }

        *actual += bytes;
        lba += count;
        blocks -= count;
    }
    return 0;
}

static LONG identifyInquiry(struct OpticalDrive* base, UBYTE* data, ULONG length, ULONG* actual)
{
    UBYTE identify[512];
    LONG error = base->identify(base->context, identify);
    if (error) {
        return error;
    }

    // Word zero must describe a removable CD/DVD packet device with
    // a 12-byte command packet. Do not infer this from the PCI class.
    if (identify[1] != 0x85 || (identify[0] & 0x83) != 0x80) {
        return HFERR_BadStatus;
    }

    if (identify[510] == 0xa5) {
        UBYTE sum = 0;
        for (unsigned i = 0; i < sizeof(identify); ++i) {
            sum += identify[i];
        }

        if (sum) {
            return HFERR_BadStatus;
        }
    }

    // Standard SCSI inquiry from ATA model and firmware words.
    // The string bytes within each little-endian word are reversed.
    UBYTE reply[36] = {5, 0x80, 0, 2, 31, 0, 0, 0, 'A', 'T', 'A', ' ', ' ', ' ', ' ', ' '};
    for (unsigned i = 0; i < 16; ++i) {
        reply[16 + i] = identify[54 + (i ^ 1)];
    }
    for (unsigned i = 0; i < 4; ++i) {
        reply[32 + i] = identify[46 + (i ^ 1)];
    }

    *actual = length < sizeof(reply) ? length : sizeof(reply);
    for (ULONG i = 0; i < *actual; ++i) {
        data[i] = reply[i];
    }
    return 0;
}

static LONG standardInquiry(struct OpticalDrive* base, const UBYTE* command, UBYTE* data,
                            ULONG length, ULONG* actual)
{
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        LONG error = base->packet(base->context, command, data, length, actual);
        if (error != HFERR_BadStatus || *actual) {
            return error;
        }

        const UBYTE request[12] = {3, 0, 0, 0, 16};
        UBYTE sense[16];
        ULONG bytes;
        error = base->packet(base->context, request, sense, sizeof(sense), &bytes);
        if (error) {
            return error;
        }
        if (bytes < 14 || (sense[0] & 0x7f) != 0x70 || sense[7] < 6) {
            return HFERR_BadStatus;
        }

        // The Slim returns 05/55/00 on standard INQUIRY. Only that
        // rejection permits ATA translation. Retry UNIT ATTENTION once.
        unsigned key = sense[2] & 15;
        if (base->identify && key == 5 && sense[12] == 0x55 && !sense[13]) {
            return identifyInquiry(base, data, length, actual);
        }
        if (key != 6) {
            break;
        }
    }
    return HFERR_BadStatus;
}

static LONG scsiRequest(struct OpticalDrive* base, struct IOStdReq* io)
{
    struct SCSICmd* scsi = io->io_Data;
    if (io->io_Length != sizeof(*scsi)) {
        return IOERR_BADLENGTH;
    }

    scsi->scsi_Actual = 0;
    scsi->scsi_CmdActual = 0;
    scsi->scsi_SenseActual = 0;
    scsi->scsi_Status = 0;
    if (!scsi->scsi_CmdLength || !validBuffer(scsi->scsi_Command, scsi->scsi_CmdLength) ||
        !validBuffer(scsi->scsi_Data, scsi->scsi_Length)) {
        return IOERR_BADADDRESS;
    }

    UBYTE command[12] = {0};
    ULONG size = scsi->scsi_CmdLength;
    if (size != 6 && size != 10 && size != 12) {
        return IOERR_BADLENGTH;
    }
    for (unsigned i = 0; i < size; ++i) {
        command[i] = scsi->scsi_Command[i];
    }

    // Only named read operations reach the packet port. In particular
    // never send a caller-supplied data-out command through this device.
    ULONG length;
    switch (command[0]) {
        case 0x00: // TEST UNIT READY
            length = 0;
            break;
        case 0x12: // INQUIRY
            length = command[4];
            break;
        case 0x25: // READ CAPACITY(10)
            length = 8;
            break;
        case 0x43: // READ TOC
            length = command[7] << 8 | command[8];
            break;
        case 0x28: // READ(10)
        case 0xa8: { // READ(12)
            ULONG blocks = command[0] == 0x28 ? (ULONG)(command[7] << 8 | command[8]) : big(command + 6);
            if (blocks > UINT32_MAX / CD_SECTOR) {
                return IOERR_BADLENGTH;
            }
            length = blocks * CD_SECTOR;
            break;
        }
        default:
            return IOERR_NOCMD;
    }

    if (size != (command[0] < 0x20 ? 6 : command[0] == 0xa8 ? 12 : 10) || length > scsi->scsi_Length) {
        return IOERR_BADLENGTH;
    }
    if (length && !(scsi->scsi_Flags & SCSIF_READ)) {
        return HFERR_Phase;
    }

    scsi->scsi_CmdActual = size;
    UBYTE* data = (UBYTE*)scsi->scsi_Data;
    ULONG actual = 0;
    LONG error;
    if (command[0] == 0x28 || command[0] == 0xa8) {
        error = readBlocks(base, big(command + 2), length / CD_SECTOR, data, &actual);
    } else if (command[0] == 0x12 && !command[1] && !command[2] && !command[3] && length && !command[5]) {
        error = standardInquiry(base, command, data, length, &actual);
    } else {
        error = base->packet(base->context, command, data, length, &actual);
    }

    scsi->scsi_Actual = actual;
    if (error == HFERR_BadStatus) {
        scsi->scsi_Status = 2;
    }
    return error;
}

static LONG dispatch(struct OpticalDrive* base, struct IOStdReq* io, ULONG high)
{
    switch (io->io_Command) {
        case CMD_READ:
        case TD_READ64:
        case NSCMD_TD_READ64: {
            if ((io->io_Offset | io->io_Length) & (CD_SECTOR - 1)) {
                return IOERR_BADLENGTH;
            }
            if (!validBuffer(io->io_Data, io->io_Length)) {
                return IOERR_BADADDRESS;
            }

            ULONG lba = io->io_Offset / CD_SECTOR;
            if (io->io_Command != CMD_READ) {
                if (high >= CD_SECTOR) {
                    return TDERR_SeekError;
                }
                lba |= high << 21;
            }
            return readBlocks(base, lba, io->io_Length / CD_SECTOR, io->io_Data, &io->io_Actual);
        }
        case CMD_WRITE:
        case TD_WRITE64:
        case TD_FORMAT:
        case TD_FORMAT64:
        case NSCMD_TD_WRITE64:
        case NSCMD_TD_FORMAT64:
            return TDERR_WriteProt;
        case TD_GETDRIVETYPE:
            io->io_Actual = DG_CDROM;
            return 0;
        case TD_PROTSTATUS:
            io->io_Actual = UINT32_MAX;
            return 0;
        case TD_CHANGENUM:
            io->io_Actual = base->changes;
            return 0;
        case TD_CHANGESTATE: {
            const UBYTE command[12] = {0};
            ULONG actual;
            LONG error = base->packet(base->context, command, NULL, 0, &actual);
            io->io_Actual = error != 0;
            if (error && base->blocks) {
                base->blocks = 0;
                ++base->changes;
            }
            return error == HFERR_BadStatus ? 0 : error;
        }
        case TD_GETGEOMETRY: {
            struct DriveGeometry* geometry = io->io_Data;
            if (io->io_Length < sizeof(*geometry) || !validBuffer(geometry, sizeof(*geometry))) {
                return IOERR_BADLENGTH;
            }

            LONG error = capacity(base);
            if (error) {
                return error;
            }

            *geometry = (struct DriveGeometry){
                .dg_SectorSize = CD_SECTOR, .dg_TotalSectors = base->blocks,
                .dg_Cylinders = base->blocks, .dg_CylSectors = 1, .dg_Heads = 1, .dg_TrackSectors = 1,
                .dg_DeviceType = DG_CDROM, .dg_Flags = DGF_REMOVABLE
            };
            io->io_Actual = sizeof(*geometry);
            return 0;
        }
        case HD_SCSICMD:
            if (!validBuffer(io->io_Data, sizeof(struct SCSICmd))) {
                return IOERR_BADADDRESS;
            }
            return scsiRequest(base, io);
        case NSCMD_DEVICEQUERY: {
            struct NSDeviceQueryResult* query = io->io_Data;
            if (io->io_Length < sizeof(*query) || !validBuffer(query, sizeof(*query)) || query->nsdqr_DevQueryFormat) {
                return IOERR_NOCMD;
            }

            query->nsdqr_SizeAvailable = sizeof(*query);
            query->nsdqr_DeviceType = NSDEVTYPE_TRACKDISK;
            query->nsdqr_DeviceSubType = 0;
            query->nsdqr_SupportedCommands = (UWORD*)commands;
            io->io_Actual = sizeof(*query);
            return 0;
        }
        default:
            return IOERR_NOCMD;
    }
}

void performOpticalIO(struct OpticalDrive* base, struct IOStdReq* request)
{
    ULONG high = request->io_Actual;
    request->io_Actual = 0;
    request->io_Error = dispatch(base, request, high);
}
