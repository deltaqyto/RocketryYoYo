/**
 * @file sensing.h
 * @brief Sensor feeds derived from the driver feeds
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "feed.h"

namespace sensing {

    /// Consecutive IMU samples summed into one increment
    inline constexpr uint8_t kImuIncrementSamples = 4;

    /// kImuIncrementSamples consecutive IMU samples summed, in counts
    struct ImuIncrement {
        uint64_t time_ticks; ///< Newest sample
        uint32_t id; ///< Newest sample
        int32_t accel[3];
        int32_t gyro[3];
        int32_t temperature;
    };

    /// 20 ms
    using ImuIncrementFeed = Feed<ImuIncrement, 16>;

    /// Fold in driver feeds. Call once per loop, after hardware::update()
    void update(const clock::Tick& tick);

    const ImuIncrementFeed& imuIncrements();

} // namespace sensing
