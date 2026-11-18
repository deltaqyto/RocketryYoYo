/**
 * @file main_deployment.h
 * @brief Main deployment state
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    /// Fire main
    class MainDeployment : public StateBase {
    public:
        void entry(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;
    };

} // namespace fsm::states
