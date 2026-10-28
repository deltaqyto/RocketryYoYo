/**
 * @file armed.cpp
 * @brief Armed state
 */
#include "armed.h"

std::optional<fsm::StateId> fsm::states::Armed::next(const clock::Tick& tick) {
    if (launched(tick)) {
        return StateId::kBoost;
    }

    return std::nullopt;
}

bool fsm::states::Armed::launched(const clock::Tick&) {
    return false;  // TODO: sustained acceleration along the body axis
}
