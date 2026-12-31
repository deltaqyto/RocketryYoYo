/**
 * @file sensor_calibration.h
 * @brief Measured sensor correction records and application functions
 */
#pragma once

#include <stdint.h>

#include <type_traits>

#include "config_types.h"
#include "math_types.h"
#include "math_utils.h"

namespace calibration {

    /// A bias and a scale matrix for cross axis terms
    struct Axes {
        Vec3 bias = {};
        Mat3 scale = mat3::kIdentity;
    };

    /// scale * (raw - bias)
    Vec3 correct(const Axes& axes, Vec3 raw);

    /// Bias vs temperature, linear fit
    struct Drift {
        float reference_c = 25.0f;
        Vec3 slope_per_c = {};
    };

    /// Calculate drift at
    Vec3 driftAt(const Drift& drift, float temperature_c);

    /// Accelerometer
    struct Accel {
        static constexpr config::RecordId kId = config::RecordId::kAccel;
        static constexpr uint8_t kVersion = 1;

        Axes axes = {};
    };

    /// Gyroscope bias at a reference temperature and associated drift
    struct GyroThermal {
        static constexpr config::RecordId kId = config::RecordId::kGyroThermal;
        static constexpr uint8_t kVersion = 1;

        Vec3 bias = {};
        Drift drift = {};
    };

    /// Gyroscope scale and cross axis, applied post-bias
    struct GyroScale {
        static constexpr config::RecordId kId = config::RecordId::kGyroScale;
        static constexpr uint8_t kVersion = 1;

        Mat3 scale = mat3::kIdentity;
    };

    /// Magnetometer hard and soft iron
    struct Field {
        static constexpr config::RecordId kId = config::RecordId::kField;
        static constexpr uint8_t kVersion = 1;

        Axes axes = {};
    };

    /// Vbat = gain * pin volts + offset_v
    struct Battery {
        static constexpr config::RecordId kId = config::RecordId::kBattery;
        static constexpr uint8_t kVersion = 1;

        float gain = 1.0f;
        float offset_v = 0.0f;
    };

    /// Potentiometer fraction vs servo angle in degrees, bidirectional. Includes the gain and offset converting servo degrees into fin degrees
    struct ServoMap {
        static constexpr config::RecordId kId = config::RecordId::kServoMap;
        static constexpr uint8_t kVersion = 2;

        static constexpr uint8_t kPoints = 17;

        /// Servo angles
        float angle_deg[kPoints] = {};

        /// Midway between the two sweeps
        float midline[kPoints] = {};

        /// (falling sweep - rising sweep) / 2. Signed
        float half_width[kPoints] = {};

        // TODO: Tune this value
        /// Movement of the feedback fraction that flips the tracked travel direction
        float direction_deadband = 0.02f;

        // TODO: Tune this value
        /// Fin degrees per servo degree through the linkage and gearing
        float fin_per_servo_deg = 1.0f;

        /// Fin degrees at zero servo degrees
        float fin_offset_deg = 0.0f;
    };

    /// Rotation carrying the IMU's corrected axes onto its nominal mounting. Applied to the accelerometer and gyroscope alike
    struct ImuAlignment {
        static constexpr config::RecordId kId = config::RecordId::kImuAlignment;
        static constexpr uint8_t kVersion = 1;

        Mat3 rotation = mat3::kIdentity;
    };

    /// Rotation carrying the magnetometer's corrected axes onto its nominal mounting
    struct FieldAlignment {
        static constexpr config::RecordId kId = config::RecordId::kFieldAlignment;
        static constexpr uint8_t kVersion = 1;

        Mat3 rotation = mat3::kIdentity;
    };

    /// Servo shunt current read with the motor disabled
    struct ServoCurrentZero {
        static constexpr config::RecordId kId = config::RecordId::kServoCurrentZero;
        static constexpr uint8_t kVersion = 1;

        float zero_a = 0.0f;
    };

    /// Servo commanded position applied when armed.
    struct ServoDefault {
        static constexpr config::RecordId kId = config::RecordId::kServoDefault;
        static constexpr uint8_t kVersion = 1;

        float angle_deg = 90.0f;
    };

    /// Angle for a potentiometer fraction. Rising -> angle is increasing
    float servoAngle(const ServoMap& map, float fraction, bool rising);

    /// Get hysteresis at given potentiometer fraction
    float servoHysteresis(const ServoMap& map, float fraction);

    /// Pad measured run for run-level calibration constants
    struct Run {
        static constexpr config::RecordId kId = config::RecordId::kPadRun;
        static constexpr uint8_t kVersion = 1;

        uint64_t time_ticks; ///< When the set was taken

        /// Mean corrected rate while still, in IMU axes
        Vec3 gyro_zero;

        /// Die temperature during gyro_zero
        float gyro_zero_c;

        float pad_pressure_pa;

        float pad_temperature_c;

        /// pad_temperature_c was supplied from outside rather than read from the barometer
        bool temperature_supplied;
    };

    static_assert(std::is_trivially_copyable<Accel>::value && std::is_trivially_copyable<GyroThermal>::value && std::is_trivially_copyable<GyroScale>::value && std::is_trivially_copyable<Field>::value && std::is_trivially_copyable<Battery>::value && std::is_trivially_copyable<ServoMap>::value && std::is_trivially_copyable<ImuAlignment>::value && std::is_trivially_copyable<FieldAlignment>::value && std::is_trivially_copyable<ServoCurrentZero>::value && std::is_trivially_copyable<ServoDefault>::value && std::is_trivially_copyable<Run>::value, "Records are stored as their bytes");

} // namespace calibration
