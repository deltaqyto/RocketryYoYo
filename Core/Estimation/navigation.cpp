/**
 * @file navigation.cpp
 * @brief State estimator harness
 */
#include "navigation.h"

#include "math_utils.h"

namespace {

    estimation::Estimator g_estimator;

    // TODO: validate on the assembled vehicle
    // Flight along the IMU's -X, with its +Z taken as radially out
    constexpr Mat3 kRocketFromImu{{{-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};

} // namespace

void navigation::update(const clock::Tick&) {
}

estimation::Estimator& navigation::estimator() {
    return g_estimator;
}

Vec3 navigation::rocketFromImu(Vec3 imu) {
    return kRocketFromImu * imu;
}
