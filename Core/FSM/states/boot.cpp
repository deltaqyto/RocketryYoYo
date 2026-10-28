/**
 * @file boot.cpp
 * @brief Boot state
 */
#include "boot.h"

std::optional<fsm::StateId> fsm::states::Boot::next(const clock::Tick& tick) {
    if (complete(tick)) {
        return StateId::kSelfTest;
    }

    return std::nullopt;
}

bool fsm::states::Boot::complete(const clock::Tick&) {
    return true;  // TODO: hardware::startDevices() and logging::attach() results
}
