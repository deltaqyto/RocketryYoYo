/**
 * @file calibration_bench.h
 * @brief Calibration wrapper for bench operations
 */
#pragma once

#include "clock.h"

// Build with CALIBRATION_BENCH_START=<ProcedureId enumerator> to start one procedure as soon as its devices are ready.

namespace calibration::bench {

    /// Command: move the FSM into the bench state. False (refused) unless in kCalibration or kError
    bool enter();

    /// Release the pyros and open the console. Call on entry to the bench state
    void attach();

    /// Close the console and take the pyros back. Call on leaving the bench state
    void detach();

    /// Call once per loop in the bench state
    void update(const clock::Tick& tick);

    /// The console has asked to leave the bench state
    bool exitRequested();

} // namespace calibration::bench
