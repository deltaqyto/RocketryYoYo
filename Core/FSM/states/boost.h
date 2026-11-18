/**
 * @file boost.h
 * @brief Boost state
 */
#pragma once

#include "detectors/burnout_detector.h"
#include "flight.h"
#include "state_base.h"

namespace fsm::states {

    class Boost : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kThrustEnded,
            kBurnTimedOut,
            kApogeeOverdue,
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        flight::StepReader steps_;
        detectors::Burnout burnout_;
    };

} // namespace fsm::states
