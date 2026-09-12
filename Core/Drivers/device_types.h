/**
 * @file device_types.h
 * @brief Shared status type for the device drivers
 */
#pragma once

#include <stdint.h>

/// General device status codes
enum class DeviceStatus : uint8_t {
    kOk,
    kNotAttached, ///< used before attach() succeeded, or after detach()
    kBadConfiguration, ///< the settings asked of the driver cannot be implemented on the device
    kClockStopped, ///< the tick source is not running, so the driver cannot time anything
    kNoResponse, ///< the device did not acknowledge its address
    kWrongDevice, ///< something answered, but it did not identify as the expected part
    kBusError, ///< the transfer was acknowledged but did not complete
    kSelfTestFailed, ///< the device answered but did not pass startup tests
};
