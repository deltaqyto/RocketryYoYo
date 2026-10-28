/**
 * @file calibration.h
 * @brief Calibration state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Calibration : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool failed(const clock::Tick& tick);
        bool complete(const clock::Tick& tick);
    };

} // namespace fsm::states
