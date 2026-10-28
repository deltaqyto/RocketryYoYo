/**
 * @file apogee.h
 * @brief Apogee state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class Apogee : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool drogueDeployed(const clock::Tick& tick);
    };

} // namespace fsm::states
