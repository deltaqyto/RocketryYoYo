/**
 * @file main_altitude_detector.cpp
 * @brief Detect descent below main altitude
 */
#include "main_altitude_detector.h"

namespace {

    constexpr uint64_t kHoldTicks = clock::kTicksPerSecond / 2;

} // namespace

fsm::detectors::MainAltitude::MainAltitude()
    : StepDetector(kHoldTicks) {
}

bool fsm::detectors::MainAltitude::condition(const estimation::Step&) {
    return false; // TODO: step.altitude_m below the main deployment height
}
