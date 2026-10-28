/**
 * @file main_chute.cpp
 * @brief Descent under main
 */
#include "main_chute.h"

std::optional<fsm::StateId> fsm::states::MainChute::next(const clock::Tick& tick) {
    if (landed(tick)) {
        return StateId::kLanded;
    }

    return std::nullopt;
}

bool fsm::states::MainChute::landed(const clock::Tick&) {
    return false;  // TODO: altitude and acceleration steady
}
