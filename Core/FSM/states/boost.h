/**
 * @file boost.h
 * @brief Boost state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Boost : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool burnedOut(const clock::Tick& tick);
    };

} // namespace fsm::states
