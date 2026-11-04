/**
 * @file device_modes.h
 * @brief Named modes for how loggers behave
 */
#pragma once

#include <stdint.h>

#include "clock.h"

namespace device_modes {

    enum class Mode : uint8_t {
        kStartup,
        kCalibration,
        kPad,
        kAscent,
        kDescent,
        kLanded,
        kFault,
    };

    /// Put the devices into a mode
    void set(Mode mode);

    /// Run whatever the active mode times for itself. Call once per pass
    void update(const clock::Tick& tick);

} // namespace device_modes
