/**
 * @file fin_control.h
 * @brief Fin actuation and feedback through the servo
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "sensor_calibration.h"
#include "servo.h"

namespace fincontrol {

    // TODO: Tune this value
    /// Fin angle used when returning to neutral
    inline constexpr float kNeutralFinDeg = 0.0f;

    /// Travel direction, selecting which side of the feedback hysteresis to follow
    enum class Direction : uint8_t {
        kRising, ///< Servo angle is increasing
        kFalling,
    };

    /// Install a new feedback fraction to angle map
    void setMap(const calibration::ServoMap& map);

    /// Amplifier output offset at no current
    void applyCurrentZero(float amps);

    /// Set servo between 0 - 180 degrees. Bypass all conversions/maps
    void setServoDeg(float deg);

    /// Command the neutral fin angle
    void setFinNeutral();

    /// Command a fin angle
    void setFinDeg(float deg);

    /// Enable or disable the servo output
    void setEnabled(bool enabled);

    /*
     * The new pulse is only applied at the next PWM update event, so the wait has to outlast one frame
     * or the fin still coasts from wherever it was when the output is cut
     */
    // TODO: Tune this value
    /// Wait after neutral is commanded before the servo output is cut (1.5 * 20ms -> 30ms wait)
    inline constexpr uint64_t kDisableDelayTicks = static_cast<uint64_t>(Servo::kPeriodUs) * 3 / 2 * clock::kTicksPerUs;

    /// True while the servo output is driven
    bool enabled();

    /// Last value commanded in servo degrees
    float servoCommandDeg();

    /// Last value commanded in fin degrees
    float finCommandDeg();

    /// Servo angle measured from the newest feedback, in servo degrees
    float servoDeg();

    /// Servo angle measured from the newest feedback, in fin degrees
    float finDeg();

    /// Raw feedback fraction, 0 - 1
    float fraction();

    /// Tracked travel direction
    Direction direction();

    /// Width of the hysteresis band at the newest fraction, in servo degrees
    float hysteresisDeg();

    /// Command the neutral fin angle and cut the servo output after a delay. A second call does not extend the wait
    void setNeutralThenDisable(const clock::Tick& tick);

    /// Fold in fresh feedback and follow the travel direction. Call once per loop
    void update(const clock::Tick& tick);

    /// Servo samples, carrying raw counts
    const Servo::SampleFeed& samples();

} // namespace fincontrol
