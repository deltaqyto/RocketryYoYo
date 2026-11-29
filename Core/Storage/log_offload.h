/**
 * @file log_offload.h
 * @brief Dump flight log onto sd card and redirect all future logs to the card
 */
#pragma once

#include <stdint.h>

#include "clock.h"

// Concatnate <stem>.DMP, then <stem>.LIV to get a whole log file

namespace log_offload {

    enum class State : uint8_t {
        kDetached,
        kReady, ///< Mounted, waiting for start()
        kCopying, ///< Live log on the card, flash still being copied out
        kLive, ///< Flash copy closed, live log on the card
        kFailed, ///< Gave up. The log stays on the flash if this happened before the redirect
    };

    /// Mount the card and check capacity > 4x flash size. Blocking. False if it cannot
    bool attach();

    /// Create the files and move the live log onto the card. Does nothing unless kReady
    void start();

    /// Step the copy and the live file by at most one card write. Call once per loop
    void update(const clock::Tick& tick);

    State state();

    /// Bytes of flash copied so far
    uint32_t copied();

    /// Bytes written to the live file so far
    uint32_t live();

} // namespace log_offload
