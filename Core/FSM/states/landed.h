/**
 * @file landed.h
 * @brief Landed state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    // Terminal
    // TODO confirm data transfer completion
    class Landed : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;
    };

} // namespace fsm::states
