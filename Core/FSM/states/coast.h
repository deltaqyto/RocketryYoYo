/**
 * @file coast.h
 * @brief Coast state
 */
#pragma once

#include "coning_detector.h"
#include "detectors/apogee_detector.h"
#include "flight.h"
#include "state_base.h"

namespace fsm::states {

    /// Coast until apogee detection or timeout
    class Coast : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kPastApogee,
            kApogeeOverdue,
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        flight::StepReader steps_;
        detectors::Apogee apogee_;
        science::coning::Coning coning_;
    };

} // namespace fsm::states
