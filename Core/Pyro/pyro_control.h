/**
 * @file pyro_control.h
 * @brief Pyro command layer
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "feed.h"

/* Manage pyro activation commands from upstream */

namespace pyro_control {

    enum class Charge : uint8_t {
        // Parachutes
        kDrogue,
        kMain,

        // Despin weights
        kYoYo1a,
        kYoYo1b,

        kCount,
    };

    /// A charge firing, or all charges being reset
    struct Event {
        enum class Type : uint8_t {
            kFired,
            kReset,
        };

        uint64_t time_ticks;
        Type type;
        Charge charge; ///< kFired only
    };

    using EventFeed = Feed<Event, 8>;

    /// Fire a charge. Single activation until the board is reset/reset() is called
    void fire(const clock::Tick& tick, Charge charge);

    /// True from a charge firing until reset()
    bool fired(Charge charge);

    /// Reset all charges to the not-fired state
    void reset();

    const EventFeed& events();

} // namespace pyro_control
