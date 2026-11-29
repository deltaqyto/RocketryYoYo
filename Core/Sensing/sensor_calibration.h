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

    /// Potentiometer fraction vs servo travel, bidirectional
    struct ServoMap {
        static constexpr config::RecordId kId = config::RecordId::kServoMap;
        static constexpr uint8_t kVersion = 1;

        static constexpr uint8_t kPoints = 17;

        float angle_deg[kPoints] = {};

        /// Midway between the two sweeps
        float midline[kPoints] = {};

        /// falling sweep/2 - rising sweep. Signed
        float half_width[kPoints] = {};
    };

    static_assert(std::is_trivially_copyable<Accel>::value && std::is_trivially_copyable<GyroThermal>::value && std::is_trivially_copyable<GyroScale>::value && std::is_trivially_copyable<Field>::value && std::is_trivially_copyable<Battery>::value && std::is_trivially_copyable<ServoMap>::value, "Records are stored as their bytes");

    /// Angle for a potentiometer fraction. Rising -> angle is increasing
    float servoAngle(const ServoMap& map, float fraction, bool rising);

    /// Get hysteresis at given potentiometer fraction
    float servoHysteresis(const ServoMap& map, float fraction);

    /// Pad measured run for run-level calibration constants
    struct Run {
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

} // namespace calibration
