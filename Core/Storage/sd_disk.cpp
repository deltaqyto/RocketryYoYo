/**
 * @file sd_disk.cpp
 * @brief FatFs disk driver for the sd card
 */
#include "sd_disk.h"

#include "clock.h"
#include "hardware.h"
#include "sd_card.h"

namespace {

    // Spec allowance for a card to finish a program
    constexpr uint32_t kReadyTimeoutUs = 500000;

    // Bounds one driver call, which takes a 16 bit count
    constexpr UINT kMaxBlocksPerCall = 128;

    bool waitReady() {
        SdCard& card = hardware::sdCard();
        const uint64_t deadline_us = clock::micros64() + kReadyTimeoutUs;

        while (card.busy()) {
            if (clock::micros64() >= deadline_us) {
                return false;
            }
        }

        return true;
    }

    bool present(BYTE pdrv) {
        return pdrv == 0 && hardware::sdCard().status() != DeviceStatus::kNotAttached;
    }

} // namespace

DSTATUS sd_disk_initialize(BYTE pdrv) {
    // The card is brought up with the rest of the hardware, so just needs a check here
    return present(pdrv) ? 0 : STA_NOINIT;
}

DSTATUS sd_disk_status(BYTE pdrv) {
    return present(pdrv) ? 0 : STA_NOINIT;
}

DRESULT sd_disk_read(BYTE pdrv, BYTE* buff, DWORD sector, UINT count) {
    if (!present(pdrv)) {
        return RES_NOTRDY;
    }

    SdCard& card = hardware::sdCard();

    while (count > 0) {
        const UINT blocks = count < kMaxBlocksPerCall ? count : kMaxBlocksPerCall;

        // The driver refuses a busy card rather than waiting on it
        if (!waitReady() || !card.read(sector, buff, static_cast<uint16_t>(blocks))) {
            return RES_ERROR;
        }

        buff += blocks * SdCard::kBlockBytes;
        sector += blocks;
        count -= blocks;
    }

    return RES_OK;
}

DRESULT sd_disk_write(BYTE pdrv, const BYTE* buff, DWORD sector, UINT count) {
    if (!present(pdrv)) {
        return RES_NOTRDY;
    }

    SdCard& card = hardware::sdCard();

    while (count > 0) {
        const UINT blocks = count < kMaxBlocksPerCall ? count : kMaxBlocksPerCall;

        if (!waitReady() || !card.write(sector, buff, static_cast<uint16_t>(blocks))) {
            return RES_ERROR;
        }

        buff += blocks * SdCard::kBlockBytes;
        sector += blocks;
        count -= blocks;
    }

    return RES_OK;
}

DRESULT sd_disk_ioctl(BYTE pdrv, BYTE cmd, void* buff) {
    if (!present(pdrv)) {
        return RES_NOTRDY;
    }

    switch (cmd) {
        case CTRL_SYNC:
            // write() returns with the card still committing its last block
            return waitReady() ? RES_OK : RES_ERROR;
        case GET_SECTOR_COUNT:
            *static_cast<DWORD*>(buff) = hardware::sdCard().blockCount();
            return RES_OK;
        case GET_SECTOR_SIZE:
            *static_cast<WORD*>(buff) = SdCard::kBlockBytes;
            return RES_OK;
        case GET_BLOCK_SIZE:
            // 1 tells FatFs the erase block size is unknown
            *static_cast<DWORD*>(buff) = 1;
            return RES_OK;
        default:
            return RES_PARERR;
    }
}
