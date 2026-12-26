/**
 * @file calibration_bench.h
 * @brief Calibration wrapper for bench operations
 */
#pragma once

namespace calibration::bench {

    /// Command: move the FSM into the bench state. False (refused) unless in kCalibration or kError
    bool enter();

    /// Release the pyros. Call on entry to the bench state
    void attach();

    /// Take the pyros back. Call on leaving the bench state
    void detach();

    /// Call once per loop in the bench state
    void update();

} // namespace calibration::bench
