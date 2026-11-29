/**
 * @file apogee.h
 * @brief Apogee state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    /// Fire drogue and mark apogee event
    // TODO should fit data around a small window to determine exact apogee
    // TODO perform an additional log dump immediately after apogee
    class Apogee : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;
    };

} // namespace fsm::states
