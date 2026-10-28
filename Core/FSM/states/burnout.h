/**
 * @file burnout.h
 * @brief Burnout state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Burnout : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool coasting(const clock::Tick& tick);
    };

} // namespace fsm::states
