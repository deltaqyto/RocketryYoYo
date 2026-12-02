/**
 * @file log_offload.h
 * @brief Copy the flight log onto sd card, and redirect all future logs to the card
 */
#pragma once

#include <stdint.h>

#include "clock.h"

// Concatenate <stem>.DMP, then <stem>.LIV to get a whole log file. <stem>.SNP is self-contained, holding the log up to the snapshot. All three share one stem

namespace log_offload {

    enum class State : uint8_t {
        kDetached,
        kReady, ///< Mounted, waiting for start()
        kCopying, ///< Live log on the card, flash still being copied out
        kLive, ///< Flash copy closed, live log on the card
        kFailed, ///< Gave up. The log stays on the flash if this happened before the redirect
    };

    enum class Snapshot : uint8_t {
        kIdle,
        kPending, ///< Waiting for its start time
        kCopying,
        kDone,
        kStopped, ///< Cut short by stopSnapshot() or start(). The part copied so far is kept
        kFailed,
    };

    /// Mount the card and check capacity > 4x flash size. Blocking. False if it cannot
    bool attach();

    /// Copy the flash log, as it is at start_ticks, into its own file. The log stays on the flash. Does nothing unless kReady, and only once
    void snapshot(uint64_t start_ticks);

    /// Close the snapshot file now, keeping the part copied so far. Blocking. Does nothing unless pending or copying
    void stopSnapshot();

    /// Create the files and move the live log onto the card. Stops any snapshot. Does nothing unless kReady
    void start();

    /// Step the snapshot, or the copy and the live file, by at most one card write. Call once per loop
    void update(const clock::Tick& tick);

    State state();

    Snapshot snapshotState();

    /// Bytes of flash copied so far
    uint32_t copied();

    /// Bytes of flash copied into the snapshot so far
    uint32_t snapshotted();

    /// Bytes written to the live file so far
    uint32_t live();

} // namespace log_offload
