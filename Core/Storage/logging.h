/**
 * @file logging.h
 * @brief Flight log, with its session record
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "flash.h"
#include "log_head.h"
#include "log_store.h"

namespace logging {

    /// Attach the log and register loggers. False if the flash could not be read
    bool attach(Flash& flash);

    /// Register a logger with static lifetime. False before attach() or once the head is full
    bool add(flightlog::Logger& logger);

    /// Start or stop live logging
    void setEnable(bool enabled);

    bool enabled();

    /// Service loggers until deadline or exhaustion
    void update(const clock::Tick& tick, uint64_t deadline_ticks);

    const flightlog::Store& store();

    /// Count of overwritten packets on the feed (or refused by the storage)
    uint32_t lost();

} // namespace logging
