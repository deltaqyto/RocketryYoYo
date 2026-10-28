/**
 * @file apogee.cpp
 * @brief Apogee state
 */
#include "apogee.h"

std::optional<fsm::StateId> fsm::states::Apogee::next(const clock::Tick& tick) {
    if (drogueDeployed(tick)) {
        return StateId::kDrogue;
    }

    return std::nullopt;
}

bool fsm::states::Apogee::drogueDeployed(const clock::Tick&) {
    return false;  // TODO: drogue charge fired
}
