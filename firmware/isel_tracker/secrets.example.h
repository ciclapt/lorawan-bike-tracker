// Author: Eduardo S. Ferreira (ISEL), 2026
// Copy this file to secrets.h (same folder) and fill in the values from your
// The Things Network application. secrets.h is listed in .gitignore and must
// never be committed.
#pragma once

// DevEUI, MSB first, as shown in the TTN console
#define SECRET_DEV_EUI  { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
// JoinEUI (AppEUI), MSB first
#define SECRET_JOIN_EUI { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
// AppKey, MSB first
#define SECRET_APP_KEY  { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, \
                          0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
