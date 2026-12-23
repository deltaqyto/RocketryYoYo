/**
 * @file launch_detector.cpp
 * @brief Detect launch
 */
#include "launch_detector.h"

#include "flight.h"
#include "hardware.h"
#include "navigation.h"

fsm::detectors::Launch::Launch()
    : thrust_(flight::kThrustHoldTicks) {
}

void fsm::detectors::Launch::reset() {
    imu_.emplace(hardware::imu().samples());
    barometer_.emplace(hardware::barometer().samples());

    accel_x_sum_ = 0.0f;
    accel_count_ = 0;

    pressure_sum_ = 0.0;
    pressure_count_ = 0;

    thrust_.reset();
    latched_ = false;
    confirmed_ = false;
}

void fsm::detectors::Launch::update() {
    // Bypass estimator since it could be inactive during launch
    updateThrust();
    updateClimb();

    // If a launch was not confirmed in the time limit, reset
    if (latched_ && !confirmed_ && latest_ticks_ - latched_since_ticks_ >= flight::kLaunchConfirmTicks) {
        latched_ = false;
        thrust_.reset();
    }

    flight::setLaunchLatched(latched_);
}

bool fsm::detectors::Launch::detected() const {
    return confirmed_;
}

uint64_t fsm::detectors::Launch::since() const {
    return latched_since_ticks_;
}

void fsm::detectors::Launch::updateThrust() {
    Imu::Sample sample = {};

    while (imu_->next(sample)) {
        const Imu::Reading reading = hardware::imu().reading(sample);

        if (accel_count_ == 0) {
            accel_start_ticks_ = reading.time_ticks;
        }

        accel_x_sum_ += navigation::rocketFromImu(reading.accel).x;
        accel_count_++;
        latest_ticks_ = reading.time_ticks;

        if (reading.time_ticks - accel_start_ticks_ < flight::kThrustBlockTicks) {
            continue;
        }

        const float mean = accel_x_sum_ / static_cast<float>(accel_count_);
        thrust_.update(thrusting(mean), accel_start_ticks_);
        accel_x_sum_ = 0.0f;
        accel_count_ = 0;

        if (!latched_ && thrust_.held()) {
            latched_ = true;
            latched_since_ticks_ = thrust_.since();
        }
    }

    // Holding over missed samples is not representative
    if (imu_->takeMissed() > 0) {
        accel_x_sum_ = 0.0f;
        accel_count_ = 0;
        thrust_.reset();
    }
}

void fsm::detectors::Launch::updateClimb() {
    Barometer::Sample sample = {};

    while (barometer_->next(sample)) {
        const Barometer::Reading reading = hardware::barometer().reading(sample);

        if (pressure_count_ == 0) {
            pressure_start_ticks_ = reading.time_ticks;
        }

        pressure_sum_ += reading.pressure;
        pressure_count_++;

        if (reading.time_ticks - pressure_start_ticks_ < flight::kLaunchPressureBlockTicks) {
            continue;
        }

        const float mean = static_cast<float>(pressure_sum_ / static_cast<double>(pressure_count_));
        pressure_sum_ = 0.0;
        pressure_count_ = 0;

        // Only blocks completed after the latch are counted
        if (latched_ && climbing(mean)) {
            confirmed_ = true;
        }
    }

    if (barometer_->takeMissed() > 0) {
        pressure_sum_ = 0.0;
        pressure_count_ = 0;
    }
}

bool fsm::detectors::Launch::thrusting(float accel_x_mps2) const {
    return accel_x_mps2 > flight::kThrustMps2;
}

bool fsm::detectors::Launch::climbing(float pressure_pa) const {
    return flight::hasPadRun() && pressure_pa < flight::padRun().pad_pressure_pa - flight::kLaunchMarginPa;
}
