/**
 * @file config_types.h
 * @brief Configuration record identities
 */
#pragma once

#include <stdint.h>

namespace config {

    enum class RecordId : uint16_t {
        kAccel = 1, ///< Accelerometer bias and scale
        kGyroThermal = 2, ///< Gyro bias against die temperature
        kGyroScale = 3, ///< Gyro scale and cross axis
        kField = 4, ///< Magnetometer hard and soft iron
        kBattery = 5, ///< Battery divider gain and offset
        kServoMap = 6, ///< Servo - potentiometer map over angle
        kImuAlignment = 7, ///< IMU rotation onto its nominal mounting
        kFieldAlignment = 8, ///< Magnetometer rotation onto its nominal mounting
        kServoCurrentZero = 9, ///< Servo shunt reading with the motor off
        kPadRun = 10, ///< Pad means from a still window
        kServoDefault = 11, ///< Servo commanded position applied when armed
    };

    /// Where a record's figures came from
    enum class Source : uint8_t {
        kMissing = 0, ///< Never saved, or the stored record had an error: failed to read, failed crc, wrong version, wrong size
        kMeasured = 1,
        kUnity = 2, ///< Filled with no-op values
        kStale = 3, ///< Measured on an earlier power-up, by a procedure that runs on every one
    };

} // namespace config
