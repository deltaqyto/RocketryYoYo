/**
 * @file coast.h
 * @brief Coast state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Coast : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool pastApogee(const clock::Tick& tick);
    };

} // namespace fsm::states
