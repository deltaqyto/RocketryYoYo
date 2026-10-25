/**
 * @file clock.h
 * @brief 64 bit hardware clock on timer 5
 */
#pragma once

#include <stdint.h>

/*
 * 12 MHz 32 bit counter on TIM5. 1 tick is 83.3 ns.
 * ticks() wraps on ~ 6 min intervals, and ticks64() uses an interrupt to provide 64 bit time.
 * micros() and micros64() are derived from the tick count
 */

namespace clock {

    /// Counter rate
    inline constexpr uint32_t kTicksPerSecond = 12000000;
    inline constexpr uint32_t kTicksPerUs = kTicksPerSecond / 1000000;

    /// Represents one pass of the main loop
    struct Tick {
        uint64_t now_ticks; ///< ticks64() at the start of the pass
        uint32_t elapsed_ticks; ///< Since the previous pass
    };

    /// Start the counter. Returns false if unable to start (invalid configuration)
    bool init();

    /// True if counter is running
    bool ready();

    /// Ticks since init(). 0 until init() is run. Wraps every ~ 5.96 min
    uint32_t ticks();

    /// Ticks since init(). 0 until init() is run
    uint64_t ticks64();

    /// Microseconds since init(). 0 until init() is run. Wraps every ~ 71.6 min
    uint32_t micros();

    /// Microseconds since init(). 0 until init() is run
    uint64_t micros64();

    /// Start a main loop pass. Call once per pass
    Tick nextTick();

    /// Busy wait. Skips if clock is not init(). Waits longer than ~ 357 s overflow the tick count and return at once
    void delayUs(uint32_t us);

} // namespace clock
