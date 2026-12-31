/**
 * @file fin_control.cpp
 * @brief Fin actuation and feedback through the servo
 */
#include "fin_control.h"

#include <math.h>

#include "hardware.h"

namespace {

    using fincontrol::Direction;

    calibration::ServoMap g_map = {};

    // Rising until travel has moved through one band in the other direction
    Direction g_direction = Direction::kRising;

    // Fraction travel was last confirmed at
    float g_anchor = 0.0f;

    uint32_t g_sample_id = 0;
    bool g_tracked = false;

    float g_fraction = 0.0f;
    float g_servo_deg = 0.0f;
    float g_fin_deg = 0.0f;
    float g_hysteresis_deg = 0.0f;

    float g_servo_cmd_deg = 0.0f;
    float g_fin_cmd_deg = 0.0f;

    bool g_release_pending = false;
    uint64_t g_release_ticks = 0;

    float finDegOf(float servo_deg) {
        return g_map.fin_per_servo_deg * servo_deg + g_map.fin_offset_deg;
    }

    float servoDegOf(float fin_deg) {
        const float gain = g_map.fin_per_servo_deg;

        // No servo angle moves the fin when the gain is zero, so hold the current command
        if (gain == 0.0f) {
            return g_servo_cmd_deg;
        }

        return (fin_deg - g_map.fin_offset_deg) / gain;
    }

} // namespace

void fincontrol::setMap(const calibration::ServoMap& map) {
    g_map = map;
}

void fincontrol::applyCurrentZero(float amps) {
    hardware::servo().setCurrentZero(amps);
}

void fincontrol::setServoDeg(float deg) {
    // A NaN command would leave both readbacks ahead of what the hardware is still holding
    if (isnan(deg)) {
        return;
    }

    // A pending release would stop the fin before it reached the commanded angle
    g_release_pending = false;

    g_servo_cmd_deg = deg;

    // Both readbacks describe the same command
    g_fin_cmd_deg = finDegOf(deg);

    hardware::servo().setPosition(deg);
}

void fincontrol::setFinNeutral() {
    setFinDeg(kNeutralFinDeg);
}

void fincontrol::setFinDeg(float deg) {
    // setServoDeg() drops a NaN command, so recording one here would leave the readbacks disagreeing
    if (isnan(deg)) {
        return;
    }

    setServoDeg(servoDegOf(deg));

    // Converting the command back out of servo degrees can shift it away from what was asked for
    g_fin_cmd_deg = deg;
}

void fincontrol::setEnabled(bool enabled) {
    // The output is back under command, so a pending release must not fire
    if (enabled) {
        g_release_pending = false;
    }

    hardware::servo().setEnable(enabled);
}

bool fincontrol::enabled() {
    return hardware::servo().enabled();
}

float fincontrol::servoCommandDeg() {
    return g_servo_cmd_deg;
}

float fincontrol::finCommandDeg() {
    return g_fin_cmd_deg;
}

float fincontrol::servoDeg() {
    return g_servo_deg;
}

float fincontrol::finDeg() {
    return g_fin_deg;
}

float fincontrol::fraction() {
    return g_fraction;
}

fincontrol::Direction fincontrol::direction() {
    return g_direction;
}

float fincontrol::hysteresisDeg() {
    return g_hysteresis_deg;
}

void fincontrol::setNeutralThenDisable(const clock::Tick& tick) {
    // A second call keeps the wait from restarting here
    if (g_release_pending) {
        return;
    }

    setFinNeutral();

    g_release_ticks = tick.now_ticks + kDisableDelayTicks;
    g_release_pending = true;
}

void fincontrol::update(const clock::Tick& tick) {
    // Checked before fresh data is required, since the release must not wait on a sample
    if (g_release_pending && tick.now_ticks >= g_release_ticks) {
        g_release_pending = false;

        hardware::servo().setEnable(false);
    }

    const Servo::Reading reading = hardware::servo().reading();

    // A repeat carries no new travel, so folding it in again would redo the tracking unchanged
    if (reading.id == g_sample_id) {
        return;
    }

    g_sample_id = reading.id;

    if (!g_tracked) {
        g_tracked = true;
        g_anchor = reading.feedback;
    }

    const float deadband = g_map.direction_deadband;
    const float movement = reading.feedback - g_anchor;

    if (movement >= deadband) {
        g_direction = Direction::kRising;
        g_anchor = reading.feedback;
    } else if (movement <= -deadband) {
        g_direction = Direction::kFalling;
        g_anchor = reading.feedback;
    }

    g_fraction = reading.feedback;

    const bool rising = g_direction == Direction::kRising;

    // Map interpolation is in servo degrees
    g_servo_deg = calibration::servoAngle(g_map, g_fraction, rising);
    g_fin_deg = finDegOf(g_servo_deg);
    g_hysteresis_deg = calibration::servoHysteresis(g_map, g_fraction);
}

const Servo::SampleFeed& fincontrol::samples() {
    return hardware::servo().samples();
}