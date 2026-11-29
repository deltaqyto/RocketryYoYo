/**
 * @file pad_survey.cpp
 * @brief Pad conditions averaged over a window the vehicle stays still through
 */
#include "pad_survey.h"

#include <math.h>

#include "calibration_session.h"
#include "flight.h"
#include "hardware.h"
#include "math_utils.h"

void fsm::flight::PadSurvey::restart(const clock::Tick& tick) {
    imu_.emplace(hardware::imu().samples());
    barometer_.emplace(hardware::barometer().samples());

    start_ticks_ = tick.now_ticks;
    latest_ticks_ = tick.now_ticks;

    gyro_sum_ = {};
    imu_temperature_sum_ = 0.0f;
    imu_count_ = 0;

    pressure_sum_ = 0.0;
    baro_temperature_sum_ = 0.0f;
    baro_count_ = 0;
}

void fsm::flight::PadSurvey::update(const clock::Tick& tick) {
    if (!imu_.has_value()) {
        restart(tick);
    }

    Imu::Sample imu_sample = {};

    while (imu_->next(imu_sample)) {
        const Imu::Reading reading = hardware::imu().reading(imu_sample);

        if (!still(reading)) {
            restart(tick);
            return;
        }

        gyro_sum_.x += reading.gyro.x;
        gyro_sum_.y += reading.gyro.y;
        gyro_sum_.z += reading.gyro.z;
        imu_temperature_sum_ += reading.temperature;
        imu_count_++;
        latest_ticks_ = reading.time_ticks;
    }

    // A window that dropped samples no longer averages the whole of it
    if (imu_->takeMissed() > 0) {
        restart(tick);
        return;
    }

    Barometer::Sample baro_sample = {};

    while (barometer_->next(baro_sample)) {
        const Barometer::Reading reading = hardware::barometer().reading(baro_sample);

        pressure_sum_ += reading.pressure;
        baro_temperature_sum_ += reading.temperature;
        baro_count_++;
    }
}

bool fsm::flight::PadSurvey::complete() const {
    return imu_count_ > 0 && baro_count_ > 0 && latest_ticks_ - start_ticks_ >= kPadWindowTicks;
}

calibration::Run fsm::flight::PadSurvey::run() const {
    const float imu_count = static_cast<float>(imu_count_);
    const float baro_count = static_cast<float>(baro_count_);

    // This is a sum of corrected readings
    return calibration::session::makeRun(latest_ticks_,
        gyro_sum_ / imu_count, imu_temperature_sum_ / imu_count,
        static_cast<float>(pressure_sum_ / static_cast<double>(baro_count_)),
        baro_temperature_sum_ / baro_count);
}

bool fsm::flight::PadSurvey::still(const Imu::Reading& reading) const {
    // TODO: set stillness limits. This is set too wide
    // TODO: Measure power on variations to see if it can be calibrated nearby
    return fabsf(vec3::length(reading.accel) - 9.80665f) < 1.0f && vec3::length(reading.gyro) < 0.2f;
}
