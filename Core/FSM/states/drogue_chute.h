/**
 * @file drogue_chute.h
 * @brief Descent under drogue
 */
#pragma once

#include "state_base.h"

namespace fsm::states {

    class DrogueChute : public StateBase {
    public:
        std::optional<StateId> next(const clock::Tick& tick) override;

    private:
        bool mainDeployed(const clock::Tick& tick);
    };

} // namespace fsm::states
