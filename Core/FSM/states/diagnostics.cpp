/**
 * @file diagnostics.cpp
 * @brief Diagnostics state
 */
#include "diagnostics.h"

#include "calibration_bench.h"

void fsm::states::Diagnostics::entry(const clock::Tick&) {
    calibration::bench::attach();
}

void fsm::states::Diagnostics::loop(const clock::Tick&) {
    calibration::bench::update();
}