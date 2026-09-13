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
    kSelfTestFailed, ///< the device answered but did not pass startup tests
    kBusError, ///< a transfer to an attached device did not complete
    kStalled, ///< the device is answering, but has stopped producing results
    kTimingLost, ///< a result arrived without a matched timing interrupt
    kOverrun, ///< the device discarded results before the driver collected them
};
