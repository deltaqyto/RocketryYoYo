/**
 * @file pad_calibration.h
 * @brief Pad calibration state
 */
#pragma once

#include "flight.h"
#include "state_base.h"

namespace fsm::states {

    class PadCalibration : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kNavigating,
            kEstimatorFailed,
            kDeviceFault,
            kNavigateTimedOut, ///< The estimator was reset but never reached kNavigating
            kUncalibrated, ///< A stored calibration record is missing
            kStartupFailed, ///< A startup procedure rejected its figures
            kPadFailed, ///< The pad procedure rejected its figures
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        /// Check that batteries are above safe level for flight
        bool batteryGood();

        /// A startup procedure has rejected its figures
        bool startupFailed();

        flight::Hold fault_{flight::kDeviceFaultHoldTicks};

        bool pad_failed_ = false;

        // The estimator has been reset() from this state's pad run
        bool reset_ = false;
        uint64_t reset_ticks_ = 0;
    };

} // namespace fsm::states