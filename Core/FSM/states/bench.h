/**
 * @file bench.h
 * @brief Bench calibration state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    /// State for running calibrations. Do not enter in flight
    class Bench : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;
    };

} // namespace fsm::states
