/**
 * @file coning_detector.cpp
 * @brief Coning science package
 */
#include "coning_detector.h"

#include <math.h>

#include "math_utils.h"

bool science::coning::RateStub::isConing(const estimation::Step& step) const {
    // TODO: Replace with a real cone metric - body-rate magnitude only, fires during commanded roll
    return vec3::length(step.rate_rps) >= fsm::flight::kConingRateRps;
}

void science::coning::Coning::update(const estimation::Step& step) {
    // The climb bleeds away approaching apogee, so a low vertical speed ends the cone watch for good
    const bool late = fabsf(step.velocity_mps.z) < fsm::flight::kConingLateVerticalSpeedMps;
    if (late_hold_.update(late, step.time)) {
        latched_ = true;
    }

    // Locked out below the floor to keep clear of Science Package 2 roll activity. Coast entry is anchored at burnout
    const bool high_enough = step.altitude_m >= fsm::flight::kConingAltitudeM;
    const bool past_backstop = step.time - fsm::flight::timeline().burnout_ticks >= fsm::flight::kConingBackstopTicks;

    hold_.update(!latched_ && high_enough && past_backstop && detector_.isConing(step), step.time);
}

bool science::coning::Coning::detected() const {
    return hold_.held();
}

void science::coning::Coning::reset() {
    hold_.reset();
}

void science::coning::Coning::shutdown() {
    latched_ = true;
    reset();
}
