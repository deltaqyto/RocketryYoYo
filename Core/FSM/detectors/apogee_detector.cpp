/**
 * @file apogee_detector.cpp
 * @brief Detect apogee
 */
#include "apogee_detector.h"

#include "navigation.h"

namespace {

    // Todo retune hold ticks
    // Todo expand to a 2-phase approach. Arm with tilt > threshold, speed < threshold, then rely on barometry - wait for barometer to be in decline
    constexpr uint64_t kHoldTicks = clock::kTicksPerSecond / 10;

} // namespace

fsm::detectors::Apogee::Apogee()
    : StepDetector(kHoldTicks) {
}

void fsm::detectors::Apogee::reset() {
    StepDetector::reset();
    max_altitude_m_ = navigation::estimator().latest().altitude_m;
}

bool fsm::detectors::Apogee::condition(const estimation::Step& step) {
    if (step.altitude_m > max_altitude_m_) {
        max_altitude_m_ = step.altitude_m;
    }

    return false; // TODO: step.velocity_mps.z >= 0 (Z is down), step.altitude_m below max_altitude_m_ by the margin, navigation::estimator().airData(step).mach below the lockout
}
