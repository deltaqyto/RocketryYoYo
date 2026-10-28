/**
 * @file coast.cpp
 * @brief Coast state
 */
#include "coast.h"

std::optional<fsm::StateId> fsm::states::Coast::next(const clock::Tick& tick) {
    if (pastApogee(tick)) {
        return StateId::kApogee;
    }

    return std::nullopt;
}

bool fsm::states::Coast::pastApogee(const clock::Tick&) {
    return false;  // TODO: vertical velocity crossed zero
}
