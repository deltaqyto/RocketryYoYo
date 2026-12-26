/**
 * @file bench.cpp
 * @brief Bench calibration state
 */
#include "bench.h"

#include "calibration_bench.h"

void fsm::states::Bench::entry(const clock::Tick&) {
    calibration::bench::attach();
}

void fsm::states::Bench::loop(const clock::Tick&) {
    calibration::bench::update();
}
