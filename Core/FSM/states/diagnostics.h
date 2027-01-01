/**
 * @file diagnostics.h
 * @brief Diagnostics state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    /// State for running calibrations. Do not enter in flight
    class Diagnostics : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;
    };

} // namespace fsm::states