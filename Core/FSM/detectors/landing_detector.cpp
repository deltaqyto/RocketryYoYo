/**
 * @file landing_detector.cpp
 * @brief Detect landing on ground
 */
#include "landing_detector.h"

#include <math.h>

#include "math_utils.h"

fsm::detectors::Landing::Landing()
    : StepDetector(flight::kLandingHoldTicks) {
}

bool fsm::detectors::Landing::condition(const estimation::Step& step) {
    // Velocity is included because a steady descent can also show no rotation or acceleration
    return vec3::length(step.rate_rps) < flight::kLandingRateRps && vec3::length(step.accel_mps2) < flight::kLandingAccelMps2 && fabsf(step.velocity_mps.z) < flight::kLandingVerticalSpeedMps;
}
