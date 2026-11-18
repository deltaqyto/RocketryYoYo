/**
 * @file launch_detector.cpp
 * @brief Detect launch
 */
#include "launch_detector.h"

#include "hardware.h"

void fsm::detectors::Launch::reset() {
    imu_.emplace(hardware::imu().samples());
    thrust_.reset();
}

void fsm::detectors::Launch::update() {
    // Bypass estimator since it could be inactive during launch
    Imu::Sample sample = {};

    while (imu_->next(sample)) {
        const Imu::Reading reading = hardware::imu().reading(sample);
        thrust_.update(thrusting(reading), reading.time_ticks);
    }
}

bool fsm::detectors::Launch::detected() const {
    return thrust_.held() && climbing(hardware::barometer().reading());
}

uint64_t fsm::detectors::Launch::since() const {
    return thrust_.since();
}

bool fsm::detectors::Launch::thrusting(const Imu::Reading&) const {
    return false; // TODO: reading.accel along rocket X above the launch threshold
}

bool fsm::detectors::Launch::climbing(const Barometer::Reading&) const {
    return false; // TODO: the calibration run data is required here and should be used. reading.pressure below its pad pressure by the launch margin
}
