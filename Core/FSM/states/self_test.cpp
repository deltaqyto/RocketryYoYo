/**
 * @file self_test.cpp
 * @brief Self test state
 */
#include "self_test.h"

std::optional<fsm::StateId> fsm::states::SelfTest::next(const clock::Tick& tick) {
    // A failure overrides a pass
    if (failed(tick)) {
        return StateId::kError;
    }

    if (passed(tick)) {
        return StateId::kCalibration;
    }

    return std::nullopt;
}

bool fsm::states::SelfTest::failed(const clock::Tick&) {
    return false;  // TODO: a required driver reports a fault
}

bool fsm::states::SelfTest::passed(const clock::Tick&) {
    return true;  // TODO: every required driver reports kOk
}
