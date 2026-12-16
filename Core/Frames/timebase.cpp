/**
 * @file timebase.cpp
 * @brief Global vehicle timeline
 */
#include "timebase.h"

namespace {

    uint32_t counterMask(uint8_t bits) {
        if (bits == 0 || bits >= 32) {
            return 0xFFFFFFFFu;
        }
        return (1u << bits) - 1u;
    }

} // namespace

float timebase::fraction(Time a, Time b, Time t) {
    const Duration span = elapsed(a, b);
    if (span == 0) {
        return 0.0f;
    }
    const float position = static_cast<float>(elapsed(a, t)) / static_cast<float>(span);
    if (position < 0.0f) {
        return 0.0f;
    }
    if (position > 1.0f) {
        return 1.0f;
    }
    return position;
}

timebase::Domain::Domain(uint32_t tick_numerator, uint32_t tick_denominator, uint8_t counter_bits, int32_t offset_ticks)
    : tick_numerator_(tick_numerator),
      tick_denominator_(tick_denominator == 0 ? 1 : tick_denominator),
      mask_(counterMask(counter_bits)),
      offset_ticks_(offset_ticks) {
}

timebase::Domain timebase::Domain::micros(int32_t offset_ticks, uint8_t counter_bits) {
    return Domain(clock::kTicksPerUs, 1, counter_bits, offset_ticks);
}

timebase::Domain timebase::Domain::millis(int32_t offset_ticks, uint8_t counter_bits) {
    return Domain(clock::kTicksPerUs * 1000u, 1, counter_bits, offset_ticks);
}

timebase::Domain timebase::Domain::ticks(int32_t offset_ticks, uint8_t counter_bits) {
    return Domain(1, 1, counter_bits, offset_ticks);
}

timebase::Time timebase::Domain::convert(uint32_t raw) {
    raw &= mask_;

    if (!primed_) {
        primed_ = true;
    } else if (raw < last_raw_) {
        wrapped_ticks_ += static_cast<uint64_t>(mask_) + 1u;
    }
    last_raw_ = raw;

    const uint64_t raw_ticks = wrapped_ticks_ + raw;
    const int64_t vehicle_ticks = static_cast<int64_t>(raw_ticks * tick_numerator_ / tick_denominator_) + offset_ticks_;
    if (vehicle_ticks < 0) {
        return 0;
    }
    return static_cast<Time>(vehicle_ticks);
}

void timebase::Domain::setOffset(int32_t offset_ticks) {
    offset_ticks_ = offset_ticks;
}

void timebase::Domain::reset() {
    wrapped_ticks_ = 0;
    last_raw_ = 0;
    primed_ = false;
}
