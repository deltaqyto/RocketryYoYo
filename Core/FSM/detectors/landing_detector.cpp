/**
 * @file landing_detector.cpp
 * @brief Detect landing on ground
 */
#include "landing_detector.h"

namespace {

    constexpr uint64_t kHoldTicks = 5ull * clock::kTicksPerSecond;

} // namespace

fsm::detectors::Landing::Landing()
    : StepDetector(kHoldTicks) {
}

bool fsm::detectors::Landing::condition(const estimation::Step&) {
    // Velocity is included because a steady descent can also show no rotation or acceleration
    return false; // TODO: |rate_rps|, |accel_mps2| and |velocity_mps.z| all near 0
}
