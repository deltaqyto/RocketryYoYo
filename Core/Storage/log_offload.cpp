/**
 * @file log_offload.cpp
 * @brief Dump flight log onto sd card and redirect all future logs to the card
 */
#include "log_offload.h"

#include <string.h>

#include "ff.h"
#include "flash.h"
#include "flash_map.h"
#include "hardware.h"
#include "logging.h"
#include "sd_card.h"
#include "stm32f4xx_hal.h"

/*
 * Each start writes two new files under one random stem, and never opens an existing file.
 * <stem>.DMP holds the flash log as it stood at start(). <stem>.LIV holds every page after it.
 * Both are raw log pages, so the two concatenated in that order are the whole log.
 */

namespace {

    using log_offload::State;

    constexpr uint32_t kPageBytes = flightlog::Store::kPageBytes;
    constexpr uint32_t kLogBytes = flashmap::kLogEnd - flashmap::kLogBase;

    // Room for the copy, live file, aux board data dump
    constexpr uint64_t kRequiredFreeBytes = 4ull * kLogBytes;

    // Flash copied per pass. TODO: Retune to make sure no issues
    constexpr uint32_t kCopyBytes = 1024;

    // Live pages held for one card write
    constexpr uint16_t kLivePages = 16;

    // How often to sync the live file. On power loss, at most this much data is lost off the end
    constexpr uint64_t kSyncTicks = clock::kTicksPerSecond;

    // Consecutive flash read failures before giving up
    constexpr uint8_t kMaxReadFailures = 16;

    // Try n times to find a valid random name.
    // The card would have to be exceptionally crowded to fail this.
    constexpr uint8_t kNameTries = 16;

    constexpr uint8_t kStemDigits = 8;

    /// Takes the live log's pages for update() to write out
    class LiveSink : public flightlog::PageSink {
    public:
        bool ready() override {
            return held_ < kLivePages;
        }

        bool take(const uint8_t* page) override {
            if (!ready()) {
                return false;
            }

            memcpy(buffer_ + held_ * kPageBytes, page, kPageBytes);
            held_++;

            return true;
        }

        uint32_t remaining() const override;

        uint16_t held() const {
            return held_;
        }

        const uint8_t* data() const {
            return buffer_;
        }

        void clear() {
            held_ = 0;
        }

    private:
        uint8_t buffer_[kLivePages * kPageBytes] = {};
        uint16_t held_ = 0;
    };

    FATFS g_fs;
    FIL g_dump;
    FIL g_live;
    LiveSink g_sink;

    uint8_t g_copy[kCopyBytes] = {};

    State g_state = State::kDetached;

    uint64_t g_free_bytes = 0;

    uint32_t g_copy_address = flashmap::kLogBase;
    uint32_t g_copy_end = flashmap::kLogBase;
    uint32_t g_copied = 0;
    uint32_t g_live_bytes = 0;

    uint64_t g_last_write_ticks = 0;
    uint64_t g_last_sync_ticks = 0;
    bool g_unsynced = false;

    uint8_t g_read_failures = 0;

    uint32_t LiveSink::remaining() const {
        // Preallocate space for the log dump to avoid running out of space
        const uint64_t spoken_for = static_cast<uint64_t>(kLogBytes) + g_live_bytes + held_ * kPageBytes;

        if (g_free_bytes <= spoken_for) {
            return 0;
        }

        const uint64_t room = g_free_bytes - spoken_for;

        return room > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(room);
    }

    /// splitmix64
    uint64_t mix(uint64_t value) {
        value += 0x9E3779B97F4A7C15ull;
        value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ull;
        value = (value ^ (value >> 27)) * 0x94D049BB133111EBull;

        return value ^ (value >> 31);
    }

    void makeName(char* name, uint32_t stem, const char* extension) {
        constexpr char kHex[] = "0123456789ABCDEF";

        for (uint8_t digit = 0; digit < kStemDigits; digit++) {
            name[digit] = kHex[(stem >> ((kStemDigits - 1 - digit) * 4)) & 0x0F];
        }

        name[kStemDigits] = '.';
        memcpy(name + kStemDigits + 1, extension, 4);
    }

    /// Create both files. False if no stem could be found
    bool createFiles() {
        // Mix unique chip id and current tick to get a seed value
        uint64_t seed = (static_cast<uint64_t>(HAL_GetUIDw0() ^ HAL_GetUIDw2()) << 32) ^ HAL_GetUIDw1() ^ clock::ticks64();

        for (uint8_t attempt = 0; attempt < kNameTries; attempt++) {
            seed = mix(seed);

            const uint32_t stem = static_cast<uint32_t>(seed);
            char dump_name[kStemDigits + 5] = {};
            char live_name[kStemDigits + 5] = {};

            makeName(dump_name, stem, "DMP");
            makeName(live_name, stem, "LIV");

            // FA_CREATE_NEW refuses a name already on the card
            const FRESULT dump = f_open(&g_dump, dump_name, FA_CREATE_NEW | FA_WRITE);

            if (dump == FR_EXIST) {
                continue;
            }

            if (dump != FR_OK) {
                return false;
            }

            const FRESULT live = f_open(&g_live, live_name, FA_CREATE_NEW | FA_WRITE);

            if (live == FR_OK) {
                return true;
            }

            f_close(&g_dump);
            f_unlink(dump_name);

            if (live != FR_EXIST) {
                return false;
            }
        }

        return false;
    }

    /// Write out every held live page. False on card failure
    bool writeLive() {
        const UINT length = g_sink.held() * kPageBytes;
        UINT written = 0;

        if (f_write(&g_live, g_sink.data(), length, &written) != FR_OK || written != length) {
            return false;
        }

        g_live_bytes += length;
        g_sink.clear();
        g_unsynced = true;

        return true;
    }

    /// Copy a flash chunk. False on card failure
    bool copyChunk() {
        Flash& flash = hardware::flash();

        if (flash.busy()) {
            return true;
        }

        const uint32_t left = g_copy_end - g_copy_address;
        const uint16_t length = static_cast<uint16_t>(left < kCopyBytes ? left : kCopyBytes);

        if (!flash.read(g_copy_address, g_copy, length)) {
            g_read_failures++;

            if (g_read_failures >= kMaxReadFailures) {
                f_close(&g_dump);
                g_state = State::kLive;
            }

            return true;
        }

        g_read_failures = 0;

        UINT written = 0;

        if (f_write(&g_dump, g_copy, length, &written) != FR_OK || written != length) {
            return false;
        }

        g_copy_address += length;
        g_copied += length;

        return true;
    }

} // namespace

bool log_offload::attach() {
    g_state = State::kDetached;

    // Mount immediately to ensure it loads fine
    if (f_mount(&g_fs, "", 1) != FR_OK) {
        return false;
    }

    DWORD free_clusters = 0;
    FATFS* fs = nullptr;

    if (f_getfree("", &free_clusters, &fs) != FR_OK) {
        return false;
    }

    g_free_bytes = static_cast<uint64_t>(free_clusters) * fs->csize * SdCard::kBlockBytes;

    if (g_free_bytes < kRequiredFreeBytes) {
        return false;
    }

    g_state = State::kReady;

    return true;
}

void log_offload::start() {
    if (g_state != State::kReady) {
        return;
    }

    if (!createFiles()) {
        g_state = State::kFailed;
        return;
    }

    if (!logging::redirect(g_sink)) {
        f_close(&g_dump);
        f_close(&g_live);
        g_state = State::kFailed;
        return;
    }

    // It is safe to copy the flash size at this point, since the redirect stops it growing
    g_copy_address = flashmap::kLogBase;
    g_copy_end = logging::store().end();
    g_copied = 0;
    g_live_bytes = 0;
    g_read_failures = 0;
    g_last_write_ticks = clock::ticks64();
    g_last_sync_ticks = g_last_write_ticks;
    g_unsynced = false;

    g_state = State::kCopying;
}

void log_offload::update(const clock::Tick& tick) {
    if (g_state != State::kCopying && g_state != State::kLive) {
        return;
    }

    // FatFs waits out a busy card inside the call, so it is only entered once the card is free
    if (hardware::sdCard().busy()) {
        return;
    }

    const bool live_full = !g_sink.ready();
    const bool live_aged = g_sink.held() > 0 && tick.now_ticks - g_last_write_ticks >= kSyncTicks;

    // The live log goes first, since the store drops records once it backs up
    if (live_full || live_aged) {
        // FatFs refuses a file for good after any disk error, so no card failure is retried
        if (!writeLive()) {
            g_state = State::kFailed;
            return;
        }

        g_last_write_ticks = tick.now_ticks;
        return;
    }

    if (g_unsynced && tick.now_ticks - g_last_sync_ticks >= kSyncTicks) {
        if (f_sync(&g_live) != FR_OK) {
            g_state = State::kFailed;
            return;
        }

        g_last_sync_ticks = tick.now_ticks;
        g_unsynced = false;
        return;
    }

    if (g_state != State::kCopying) {
        return;
    }

    if (g_copy_address < g_copy_end) {
        if (!copyChunk()) {
            g_state = State::kFailed;
        }

        return;
    }

    g_state = f_close(&g_dump) == FR_OK ? State::kLive : State::kFailed;
}

log_offload::State log_offload::state() {
    return g_state;
}

uint32_t log_offload::copied() {
    return g_copied;
}

uint32_t log_offload::live() {
    return g_live_bytes;
}
