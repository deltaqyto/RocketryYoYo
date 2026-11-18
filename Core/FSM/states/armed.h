/**
 * @file armed.h
 * @brief Armed state
 */
#pragma once

#include "detectors/launch_detector.h"
#include "flight.h"
#include "pad_survey.h"
#include "state_base.h"

namespace fsm::states {

    /// Stay in armed until launch detection
    class Armed : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        flight::PadSurvey survey_;
        detectors::Launch launch_;
    };

} // namespace fsm::states
