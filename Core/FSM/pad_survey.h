/**
 * @file pad_survey.h
 * @brief Pad conditions averaged while the vehicle is stationary
 */
#pragma once

#include <stdint.h>

#include <optional>

#include "barometer.h"
#include "clock.h"
#include "feed.h"
#include "imu.h"
#include "sensor_calibration.h"

namespace fsm::flight {

    class PadSurvey {
    public:
        void restart(const clock::Tick& tick);

        /// Gather IMU + baro readings, restart if not stationary
        void update(const clock::Tick& tick);

        /// Has a whole window has been gathered?
        bool complete() const;

        /// Survey window means. Only usable once complete()
        calibration::Run run() const;

    private:
        bool still(const Imu::Reading& reading) const;

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        std::optional<Cursor<Barometer::SampleFeed>> barometer_;

        uint64_t start_ticks_ = 0;
        uint64_t latest_ticks_ = 0;

        Vec3 gyro_sum_ = {};
        float imu_temperature_sum_ = 0.0f;
        uint32_t imu_count_ = 0;

        double pressure_sum_ = 0.0;
        float baro_temperature_sum_ = 0.0f;
        uint32_t baro_count_ = 0;
    };

} // namespace fsm::flight
