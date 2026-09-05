/**
 * @file led.h
 * @brief RGB status LED on PC13/PC14/PC15 for blink codes
 */
#pragma once

#include <stdint.h>

namespace rgbled {

    /// Calibrated LED colours
    enum class Colour : uint8_t {
        red,
        green,
        blue,
        yellow,
        cyan,
        magenta,
        white,
    };

    /// A 24 bit colour
    struct Rgb {
        uint8_t r;
        uint8_t g;
        uint8_t b;
    };

    /// A flash program for the LED
    struct Program {
        uint16_t on_ms; ///< lit time per flash
        uint16_t gap_ms; ///< dark time between flashes of one cycle
        uint16_t tail_ms; ///< dark time after the last flash, before the cycle repeats
        uint8_t count; ///< flashes per cycle, 0 for dark
        uint8_t repeat; ///< cycles to play, 0 for forever
    };

    /// Lit until told otherwise
    inline constexpr Program kSolid{1000, 0, 0, 1, 0};

    /// Dark until told otherwise
    inline constexpr Program kOff{0, 0, 0, 0, 0};

    constexpr bool operator==(const Rgb& a, const Rgb& b) {
        return a.r == b.r && a.g == b.g && a.b == b.b;
    }

    constexpr bool operator==(const Program& a, const Program& b) {
        return a.on_ms == b.on_ms && a.gap_ms == b.gap_ms && a.tail_ms == b.tail_ms && a.count == b.count && a.repeat == b.repeat;
    }

    /// Activate the LED to be used
    void attach();

    /// Deactivate the LED and all associated hardware
    void detach();

    /// Show a colour and blink code from the named palette
    void play(Colour colour, const Program& program);

    /// Show a colour and blink code, colour given directly
    void play(Rgb colour, const Program& program);

    /// True once a finite program has played its last cycle, from which point the LED stays dark
    bool done();

    /// Blank the LED without losing the colour or program
    void setEnable(bool enabled);

    /// Set per channel gain, as 8 bit per channel multiplier
    void setCalibration(Rgb gains);

} // namespace rgbled
