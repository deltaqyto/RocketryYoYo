/**
 * @file pyro_test.h
 * @brief One-shot pyro test state
 */
#pragma once

#include <stdint.h>

#include "state_base.h"

namespace fsm::states {

    /// Arm to fire one pyro within a timeout, then exits to diagnostics
    class PyroTest : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

        bool tryFire(uint16_t chargeId);

    private:
        bool fired_ = false;

        uint64_t entered_ticks_ = 0; ///< Start of this entry
    };

} // namespace fsm::states
