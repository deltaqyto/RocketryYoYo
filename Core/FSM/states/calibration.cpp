/**
 * @file calibration.cpp
 * @brief Calibration state
 */
#include "calibration.h"

std::optional<fsm::StateId> fsm::states::Calibration::next(const clock::Tick& tick) {
    // A failure overrides completion
    if (failed(tick)) {
        return StateId::kError;
    }

    if (complete(tick)) {
        return StateId::kArmed;
    }

    return std::nullopt;
}

bool fsm::states::Calibration::failed(const clock::Tick&) {
    return false;  // TODO: ground references did not settle
}

bool fsm::states::Calibration::complete(const clock::Tick&) {
    return true;  // TODO: ground references settled
}
