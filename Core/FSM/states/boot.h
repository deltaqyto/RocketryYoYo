/**
 * @file boot.h
 * @brief Boot state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Boot : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool complete(const clock::Tick& tick);
    };

} // namespace fsm::states
