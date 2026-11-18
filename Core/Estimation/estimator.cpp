/**
 * @file estimator.cpp
 * @brief State estimator for orientation, velocity and altitude
 */
#include "estimator.h"

bool estimation::Estimator::reset() {
    return false;
}

void estimation::Estimator::discardPartialSolution() {
}

void estimation::Estimator::addIncrement(const Increment&) {
}

void estimation::Estimator::addField(timebase::Time, Vec3) {
}

void estimation::Estimator::addPressure(timebase::Time, float) {
}

void estimation::Estimator::setStationary(bool stationary) {
    stationary_ = stationary;
}

void estimation::Estimator::notePyro(timebase::Time) {
}

void estimation::Estimator::noteServo(timebase::Time) {
}

estimation::Mode estimation::Estimator::mode() const {
    return mode_;
}

const estimation::Step& estimation::Estimator::latest() const {
    return steps_[0];
}

uint32_t estimation::Estimator::oldestId() const {
    return 0;
}

uint32_t estimation::Estimator::newestId() const {
    return 0;
}

bool estimation::Estimator::step(uint32_t, Step&) const {
    return false;
}

estimation::AirData estimation::Estimator::airData() const {
    return {};
}

estimation::AirData estimation::Estimator::airData(const Step&) const {
    return {};
}

const estimation::Uncertainty& estimation::Estimator::uncertainty() const {
    return uncertainty_;
}

const estimation::Estimates& estimation::Estimator::estimates() const {
    return estimates_;
}

const estimation::SourceHealth& estimation::Estimator::health(Source source) const {
    return health_[static_cast<uint8_t>(source)];
}
