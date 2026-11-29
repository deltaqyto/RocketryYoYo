/**
 * @file main_descent.h
 * @brief Descent under main
 */
#pragma once

#include "detectors/landing_detector.h"
#include "flight.h"
#include "state_base.h"

namespace fsm::states {

    // TODO start sd data transfer
    class MainDescent : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kSettled,
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        flight::StepReader steps_;
        detectors::Landing landed_;
    };

} // namespace fsm::states
