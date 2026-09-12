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
    kNoResponse, ///< the device did not acknowledge its address
    kBusError, ///< the transfer was acknowledged but did not complete
    kSelfTestFailed, ///< the device answered but did not pass startup tests
};
