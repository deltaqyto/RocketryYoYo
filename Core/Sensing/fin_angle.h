/**
 * @file fin_angle.h
 * @brief Fin angle tracked from the servo feedback
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "sensor_calibration.h"

namespace finangle {

    /// Travel direction for hysteresis handling
    enum class Direction : uint8_t {
        kRising, ///< Servo angle is increasing
        kFalling,
    };

    /// Store the map that carries feedback fractions to fin angles
    void setMap(const calibration::ServoMap& map);

    /// Fold in fresh servo feedback. Call once per loop, after hardware::update()
    void update(const clock::Tick& tick);

    /// Fin angle at the newest feedback, in degrees
    float angleDeg();

    /// Tracked travel direction
    Direction direction();

} // namespace finangle
