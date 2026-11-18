/**
 * @file calibration.h
 * @brief Calibration state
 */
#pragma once

#include "flight.h"
#include "pad_survey.h"
#include "state_base.h"

namespace fsm::states {

    class Calibration : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kNavigating,
            kEstimatorFailed,
            kDeviceFault,
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        /// Check that batteries are above safe level for flight
        bool batteryGood();

        flight::PadSurvey survey_;
        flight::Hold fault_{flight::kDeviceFaultHoldTicks};

        // The estimator has been reset() from this state's survey
        bool reset_ = false;
    };

} // namespace fsm::states
