/* SPDX-License-Identifier: MPL-2.0 */
#pragma once

#ifdef __amigaos4__
// OS4 uses unprefixed field names for the same query layout.
#define nsdqr_DevQueryFormat DevQueryFormat
#define nsdqr_SizeAvailable SizeAvailable
#define nsdqr_DeviceType DeviceType
#define nsdqr_DeviceSubType DeviceSubType
#define nsdqr_SupportedCommands SupportedCommands
#endif

#ifndef TD_READ64
#define TD_READ64 24
#define TD_WRITE64 25
#define TD_FORMAT64 27
#endif
