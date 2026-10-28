/**
 * @file drogue_chute.cpp
 * @brief Descent under drogue
 */
#include "drogue_chute.h"

std::optional<fsm::StateId> fsm::states::DrogueChute::next(const clock::Tick& tick) {
    if (mainDeployed(tick)) {
        return StateId::kMain;
    }

    return std::nullopt;
}

bool fsm::states::DrogueChute::mainDeployed(const clock::Tick&) {
    return false;  // TODO: main charge fired at deployment altitude
}
