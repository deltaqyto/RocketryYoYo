/**
 * @file timebase.h
 * @brief Global vehicle timeline
 */
#pragma once

#include <stdint.h>

#include "clock.h"

/// Vehicle time is clock ticks since the vehicle clock started, held in 64 bits
namespace timebase {

    /// A point on the vehicle timeline, in clock ticks
    using Time = uint64_t;

    /// A signed interval on the vehicle timeline, in clock ticks
    using Duration = int64_t;

    /// A measurement paired with the vehicle time it represents
    template <typename T>
    struct Stamped {
        Time time;
        T value;
    };

    /// to - from, negative if to came first. Subtract Times through this function instead of directly, since Time is unsigned
    inline Duration elapsed(Time from, Time to) {
        return static_cast<Duration>(to - from);
    }

    /// Where t falls between a and b, 0 at a and 1 at b, clamped to that range. Feed it to a blend to resample two readings onto one instant. Returns 0 when a and b coincide
    float fraction(Time a, Time b, Time t);

    /// One sensor's clock domain
    class Domain {
    public:
        /* The tick is the raw counter's period, given as a ratio of clock ticks so that the conversion stays exact for the whole flight.
         * counter_bits is the width of the raw stamp, past which it wraps.
         * offset_ticks is added to the stamp to reach the instant the measurement represents. It is negative for a filter group delay and positive for a stamp taken at the start of an integrating conversion.
         */
        Domain(uint32_t tick_numerator = 1, uint32_t tick_denominator = 1, uint8_t counter_bits = 32, int32_t offset_ticks = 0);

        /// A domain stamped in whole microseconds
        static Domain micros(int32_t offset_ticks = 0, uint8_t counter_bits = 32);

        /// A domain stamped in whole milliseconds
        static Domain millis(int32_t offset_ticks = 0, uint8_t counter_bits = 32);

        /// A domain already stamped in clock ticks, which needs only the wrap tracking and the offset
        static Domain ticks(int32_t offset_ticks = 0, uint8_t counter_bits = 32);

        /// Vehicle time of the measurement carrying this stamp. Stamps must be handed over in the order they were taken, and at least once per wrap of the counter, for the wrap tracking to hold
        Time convert(uint32_t raw);

        void setOffset(int32_t offset_ticks);

        /// Forget the wrap count so the next stamp starts a fresh one. Call whenever stamps may step backwards, such as after a device is re-attached
        void reset();

    private:
        uint64_t wrapped_ticks_ = 0; // Total raw counter ticks shed by wraps detected so far
        uint32_t tick_numerator_;
        uint32_t tick_denominator_;
        uint32_t mask_;
        uint32_t last_raw_ = 0;
        int32_t offset_ticks_;
        bool primed_ = false;
    };

} // namespace timebase
