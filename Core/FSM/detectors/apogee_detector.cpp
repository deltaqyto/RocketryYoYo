/**
 * @file apogee_detector.cpp
 * @brief Detect apogee
 */
#include "apogee_detector.h"

#include "navigation.h"

fsm::detectors::Apogee::Apogee()
    : StepDetector(flight::kApogeeHoldTicks) {
}

void fsm::detectors::Apogee::reset() {
    StepDetector::reset();
    max_altitude_m_ = navigation::estimator().latest().altitude_m;
}

bool fsm::detectors::Apogee::condition(const estimation::Step& step) {
    if (step.altitude_m > max_altitude_m_) {
        max_altitude_m_ = step.altitude_m;
    }

    // TODO: expand to a 2-phase approach. Arm with tilt > threshold, speed < threshold, then rely on barometry - wait for barometer to be in decline
    // Pad Z is down
    const bool descending = step.velocity_mps.z >= 0.0f;
    const bool below_peak = step.altitude_m < max_altitude_m_ - flight::kApogeeMarginM;

    return descending && below_peak && navigation::estimator().airData(step).mach < flight::kApogeeMachLockout;
}
