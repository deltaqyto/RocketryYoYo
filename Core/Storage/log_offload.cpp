/**
 * @file log_offload.cpp
 * @brief Copy the flight log onto sd card, and redirect all future logs to the card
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
 * Every file from one attach shares a single random stem, and no existing file is ever opened.
 * <stem>.DMP holds the flash log as it was at start(). <stem>.LIV holds every page after it.
 * Both are raw log pages, so the two concatenated in that order are the whole log.
 * <stem>.SNP holds the flash log as it was when the snapshot began.
 */

namespace {

    using log_offload::Snapshot;
    using log_offload::State;

    constexpr uint32_t kPageBytes = flightlog::Store::kPageBytes;
    constexpr uint32_t kLogBytes = flashmap::kLogEnd - flashmap::kLogBase;

    // Room for the snapshot, copy, live file, aux board data dump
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

    /// One flash range being copied into a file
    struct Copy {
        FIL file;
        uint32_t address = flashmap::kLogBase;
        uint32_t end = flashmap::kLogBase;
        uint32_t copied = 0;
        uint8_t read_failures = 0;
    };

    enum class ChunkResult : uint8_t {
        kOk,
        kCardFailed,
        kReadFailed, ///< kMaxReadFailures in a row
    };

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
    Copy g_dump;
    Copy g_snapshot;
    FIL g_live;
    LiveSink g_sink;

    uint8_t g_copy[kCopyBytes] = {};

    State g_state = State::kDetached;
    Snapshot g_snapshot_state = Snapshot::kIdle;

    uint64_t g_free_bytes = 0;

    uint32_t g_stem = 0;
    bool g_stem_chosen = false;

    uint32_t g_live_bytes = 0;

    uint64_t g_snapshot_ticks = 0;
    uint64_t g_last_write_ticks = 0;
    uint64_t g_last_sync_ticks = 0;
    bool g_unsynced = false;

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

    /// Mix unique chip id and current tick to get a seed value
    uint64_t nameSeed() {
        return (static_cast<uint64_t>(HAL_GetUIDw0() ^ HAL_GetUIDw2()) << 32) ^ HAL_GetUIDw1() ^ clock::ticks64();
    }

    void makeName(char* name, uint32_t stem, const char* extension) {
        constexpr char kHex[] = "0123456789ABCDEF";

        for (uint8_t digit = 0; digit < kStemDigits; digit++) {
            name[digit] = kHex[(stem >> ((kStemDigits - 1 - digit) * 4)) & 0x0F];
        }

        name[kStemDigits] = '.';
        memcpy(name + kStemDigits + 1, extension, 4);
    }

    /// Pick a stem that no file on the card uses with any extension, once per attach. False if none was found
    bool chooseStem() {
        constexpr const char* kExtensions[] = {"SNP", "DMP", "LIV"};

        if (g_stem_chosen) {
            return true;
        }

        uint64_t seed = nameSeed();

        for (uint8_t attempt = 0; attempt < kNameTries; attempt++) {
            seed = mix(seed);

            const uint32_t stem = static_cast<uint32_t>(seed);
            bool taken = false;

            for (const char* extension : kExtensions) {
                char name[kStemDigits + 5] = {};

                makeName(name, stem, extension);

                const FRESULT result = f_stat(name, nullptr);

                if (result == FR_OK) {
                    taken = true;
                    break;
                }

                if (result != FR_NO_FILE) {
                    return false;
                }
            }

            if (!taken) {
                g_stem = stem;
                g_stem_chosen = true;
                return true;
            }
        }

        return false;
    }

    /// Create one file under the chosen stem
    bool createFile(FIL& file, const char* extension) {
        char name[kStemDigits + 5] = {};

        makeName(name, g_stem, extension);

        // FA_CREATE_NEW refuses a name already on the card
        return f_open(&file, name, FA_CREATE_NEW | FA_WRITE) == FR_OK;
    }

    /// Create the dump and live files. False if no stem was found or the card failed
    bool createFiles() {
        if (!chooseStem() || !createFile(g_dump.file, "DMP")) {
            return false;
        }

        if (createFile(g_live, "LIV")) {
            return true;
        }

        char dump_name[kStemDigits + 5] = {};

        makeName(dump_name, g_stem, "DMP");
        f_close(&g_dump.file);
        f_unlink(dump_name);

        return false;
    }

    /// Point copy at the flash log as it is now
    void resetCopy(Copy& copy) {
        copy.address = flashmap::kLogBase;
        copy.end = logging::store().end();
        copy.copied = 0;
        copy.read_failures = 0;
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

    /// Copy a flash chunk into copy.file
    ChunkResult copyChunk(Copy& copy) {
        Flash& flash = hardware::flash();

        if (flash.busy()) {
            return ChunkResult::kOk;
        }

        const uint32_t left = copy.end - copy.address;
        const uint16_t length = static_cast<uint16_t>(left < kCopyBytes ? left : kCopyBytes);

        if (!flash.read(copy.address, g_copy, length)) {
            copy.read_failures++;

            return copy.read_failures >= kMaxReadFailures ? ChunkResult::kReadFailed : ChunkResult::kOk;
        }

        copy.read_failures = 0;

        UINT written = 0;

        if (f_write(&copy.file, g_copy, length, &written) != FR_OK || written != length) {
            return ChunkResult::kCardFailed;
        }

        copy.address += length;
        copy.copied += length;

        return ChunkResult::kOk;
    }

    /// Step the dump and the live file by at most one card write
    void stepOffload(const clock::Tick& tick) {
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

        if (g_dump.address < g_dump.end) {
            switch (copyChunk(g_dump)) {
                case ChunkResult::kOk:
                    break;
                case ChunkResult::kCardFailed:
                    g_state = State::kFailed;
                    break;
                case ChunkResult::kReadFailed:
                    // Abandon the dump, but keep the live log going
                    f_close(&g_dump.file);
                    g_state = State::kLive;
                    break;
            }

            return;
        }

        g_state = f_close(&g_dump.file) == FR_OK ? State::kLive : State::kFailed;
    }

    /// Step the snapshot by at most one card write
    void stepSnapshot(const clock::Tick& tick) {
        if (g_snapshot_state == Snapshot::kPending) {
            if (tick.now_ticks < g_snapshot_ticks) {
                return;
            }

            if (!chooseStem() || !createFile(g_snapshot.file, "SNP")) {
                g_snapshot_state = Snapshot::kFailed;
                return;
            }

            // Fix the length now, since the log keeps growing on the flash during the copy
            resetCopy(g_snapshot);

            // Free space was checked at 4x the log, so this cannot underflow
            g_free_bytes -= g_snapshot.end - g_snapshot.address;

            g_snapshot_state = Snapshot::kCopying;
            return;
        }

        if (g_snapshot.address < g_snapshot.end) {
            switch (copyChunk(g_snapshot)) {
                case ChunkResult::kOk:
                    break;
                case ChunkResult::kCardFailed:
                    g_snapshot_state = Snapshot::kFailed;
                    break;
                case ChunkResult::kReadFailed:
                    f_close(&g_snapshot.file);
                    g_snapshot_state = Snapshot::kFailed;
                    break;
            }

            return;
        }

        g_snapshot_state = f_close(&g_snapshot.file) == FR_OK ? Snapshot::kDone : Snapshot::kFailed;
    }

} // namespace

bool log_offload::attach() {
    g_state = State::kDetached;
    g_snapshot_state = Snapshot::kIdle;
    g_stem_chosen = false;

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

void log_offload::snapshot(uint64_t start_ticks) {
    if (g_state != State::kReady || g_snapshot_state != Snapshot::kIdle) {
        return;
    }

    g_snapshot_ticks = start_ticks;
    g_snapshot_state = Snapshot::kPending;
}

void log_offload::stopSnapshot() {
    if (g_snapshot_state == Snapshot::kCopying) {
        // Closing keeps the part already copied
        f_close(&g_snapshot.file);
        g_snapshot_state = Snapshot::kStopped;
    } else if (g_snapshot_state == Snapshot::kPending) {
        g_snapshot_state = Snapshot::kStopped;
    }
}

void log_offload::start() {
    if (g_state != State::kReady) {
        return;
    }

    // The dump covers everything the snapshot would, so it takes the card over
    stopSnapshot();

    if (!createFiles()) {
        g_state = State::kFailed;
        return;
    }

    if (!logging::redirect(g_sink)) {
        f_close(&g_dump.file);
        f_close(&g_live);
        g_state = State::kFailed;
        return;
    }

    // It is safe to copy the flash size at this point, since the redirect stops it growing
    resetCopy(g_dump);
    g_live_bytes = 0;
    g_last_write_ticks = clock::ticks64();
    g_last_sync_ticks = g_last_write_ticks;
    g_unsynced = false;

    g_state = State::kCopying;
}

void log_offload::update(const clock::Tick& tick) {
    const bool offloading = g_state == State::kCopying || g_state == State::kLive;
    const bool snapshotting = g_snapshot_state == Snapshot::kPending || g_snapshot_state == Snapshot::kCopying;

    if (!offloading && !snapshotting) {
        return;
    }

    // FatFs waits out a busy card inside the call, so it is only entered once the card is free
    if (hardware::sdCard().busy()) {
        return;
    }

    // start() ends any snapshot, so at most one of these is running
    if (offloading) {
        stepOffload(tick);
    } else {
        stepSnapshot(tick);
    }
}

log_offload::State log_offload::state() {
    return g_state;
}

log_offload::Snapshot log_offload::snapshotState() {
    return g_snapshot_state;
}

uint32_t log_offload::copied() {
    return g_dump.copied;
}

uint32_t log_offload::snapshotted() {
    return g_snapshot.copied;
}

uint32_t log_offload::live() {
    return g_live_bytes;
}
