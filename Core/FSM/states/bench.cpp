/**
 * @file bench.cpp
 * @brief Bench calibration state
 */
#include "bench.h"

#include "calibration_bench.h"

void fsm::states::Bench::entry(const clock::Tick&) {
    calibration::bench::attach();
}

void fsm::states::Bench::loop(const clock::Tick& tick) {
    calibration::bench::update(tick);
}

std::optional<fsm::Exit> fsm::states::Bench::next(const clock::Tick&) {
    if (!calibration::bench::exitRequested()) {
        return std::nullopt;
    }

    // States have no exit hook, so pyros are re-enabled on the exit pass
    calibration::bench::detach();

    return Exit{fsm::startState()};
}
