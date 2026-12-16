/**
 * @file burnout_detector.cpp
 * @brief Detect motor burnout
 */
#include "burnout_detector.h"

#include "math_utils.h"
#include "site_parameters.h"

namespace {

    // Pad Z is down
    constexpr Vec3 kGravityPadMps2{0.0f, 0.0f, site::g};

} // namespace

fsm::detectors::Burnout::Burnout()
    : StepDetector(flight::kBurnoutHoldTicks) {
}

bool fsm::detectors::Burnout::condition(const estimation::Step& step) {
    // Detect burnout when drag > thrust in flight axis
    const Vec3 force_pad = step.accel_mps2 - kGravityPadMps2;
    const Vec3 force_rocket = mat3::transpose(quat::toMat3(step.attitude)) * force_pad;

    return force_rocket.x < 0.0f;
}
