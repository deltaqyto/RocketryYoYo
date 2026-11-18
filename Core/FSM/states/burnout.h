/**
 * @file burnout.h
 * @brief Burnout state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    /// Mark burnout, arm pyros, activate science package
    class Burnout : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;
    };

} // namespace fsm::states
