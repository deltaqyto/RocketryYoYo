/**
 * @file boost.cpp
 * @brief Boost state
 */
#include "boost.h"

std::optional<fsm::StateId> fsm::states::Boost::next(const clock::Tick& tick) {
    if (burnedOut(tick)) {
        return StateId::kBurnout;
    }

    return std::nullopt;
}

bool fsm::states::Boost::burnedOut(const clock::Tick&) {
    return false;  // TODO: thrust ended
}
