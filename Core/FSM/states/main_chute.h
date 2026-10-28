/**
 * @file main_chute.h
 * @brief Descent under main
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class MainChute : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool landed(const clock::Tick& tick);
    };

} // namespace fsm::states
