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

    /// The GPS tick fit, sampled when an accepted PPS edge changes it
    struct TimeFit {
        uint64_t time_ticks; ///< Newest edge
        bool valid; ///< Enough edges to fit
        uint8_t edges; ///< Held in the window
        float rate_ppm; ///< Local tick vs GPS time, positive when the local tick runs fast
        float residual_ns; ///< RMS of the edges about the line
    };

    /// One snapshot per accepted PPS edge, about 1 Hz
    using TimeFitFeed = Feed<TimeFit, 2>;

    /// Fold in driver feeds. Call once per loop, after hardware::update()
    void update(const clock::Tick& tick);

    const ImuIncrementFeed& imuIncrements();

    const TimeFitFeed& timeFit();

} // namespace sensing
