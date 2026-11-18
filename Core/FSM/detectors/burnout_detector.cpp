/**
 * @file burnout_detector.cpp
 * @brief Detect motor burnout
 */
#include "burnout_detector.h"

namespace {

    constexpr uint64_t kHoldTicks = clock::kTicksPerSecond / 10;

} // namespace

fsm::detectors::Burnout::Burnout()
    : StepDetector(kHoldTicks) {
}

bool fsm::detectors::Burnout::condition(const estimation::Step&) {
    return false; // TODO: step.accel_mps2 plus gravity, rotated into rocket X by step.attitude, below 0
}
