/**
 * @file self_test.h
 * @brief Self test state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class SelfTest : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool failed(const clock::Tick& tick);
        bool passed(const clock::Tick& tick);
    };

} // namespace fsm::states
