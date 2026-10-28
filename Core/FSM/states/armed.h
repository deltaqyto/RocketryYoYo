/**
 * @file armed.h
 * @brief Armed state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Armed : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool launched(const clock::Tick& tick);
    };

} // namespace fsm::states
