/**
 * @file burnout.cpp
 * @brief Burnout state
 */
#include "burnout.h"

std::optional<fsm::StateId> fsm::states::Burnout::next(const clock::Tick& tick) {
    if (coasting(tick)) {
        return StateId::kCoast;
    }

    return std::nullopt;
}

bool fsm::states::Burnout::coasting(const clock::Tick&) {
    return false;  // TODO: thrust has not resumed
}
