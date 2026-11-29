/**
 * @file sd_disk.h
 * @brief FatFs disk driver for the sd card
 */
#pragma once

#include "diskio.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 0 once the card is attached, otherwise STA_NOINIT
DSTATUS sd_disk_initialize(BYTE pdrv);

DSTATUS sd_disk_status(BYTE pdrv);

/// Blocking, waiting out a busy card first
DRESULT sd_disk_read(BYTE pdrv, BYTE* buff, DWORD sector, UINT count);

/// Blocking, waiting out a busy card first. The card will still be busy when returned
DRESULT sd_disk_write(BYTE pdrv, const BYTE* buff, DWORD sector, UINT count);

DRESULT sd_disk_ioctl(BYTE pdrv, BYTE cmd, void* buff);

#ifdef __cplusplus
}
#endif
