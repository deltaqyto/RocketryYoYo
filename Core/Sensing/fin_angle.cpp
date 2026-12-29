/**
 * @file fin_angle.cpp
 * @brief Fin angle tracked from the servo feedback
 */
#include "fin_angle.h"

#include "hardware.h"
#include "servo.h"

namespace {

    calibration::ServoMap g_map = {};

    // Rising until travel has moved through one band in the other direction
    finangle::Direction g_direction = finangle::Direction::kRising;
    float g_angle_deg = 0.0f;

    // Fraction travel was last confirmed at
    float g_anchor = 0.0f;

    uint32_t g_sample_id = 0;
    bool g_tracked = false;

} // namespace

void finangle::setMap(const calibration::ServoMap& map) {
    g_map = map;
}

void finangle::update(const clock::Tick&) {
    const Servo::Reading reading = hardware::servo().reading();

    // Wait for fresh data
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
        g_direction = finangle::Direction::kRising;
        g_anchor = reading.feedback;
    } else if (movement <= -deadband) {
        g_direction = finangle::Direction::kFalling;
        g_anchor = reading.feedback;
    }

    const bool rising = g_direction == finangle::Direction::kRising;

    // Map interpolation is in servo degrees
    g_angle_deg = calibration::servoAngle(g_map, reading.feedback, rising) * g_map.fin_per_servo_deg;
}

float finangle::angleDeg() {
    return g_angle_deg;
}

finangle::Direction finangle::direction() {
    return g_direction;
}
