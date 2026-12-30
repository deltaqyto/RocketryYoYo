/**
 * @file calibration_bench.h
 * @brief Calibration wrapper for bench operations
 */
#pragma once

namespace calibration::bench {

    /// Command: move the FSM into the diagnostics state. False (refused) unless in kPadCalibration, kArmed or kError
    bool enter();

    /// Disarm the pyros. Call on entry to the diagnostics state
    void attach();

    /// Call once per loop in the diagnostics state
    void update();

} // namespace calibration::bench
