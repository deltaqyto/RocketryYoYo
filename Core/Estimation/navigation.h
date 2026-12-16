/**
 * @file navigation.h
 * @brief State estimator harness
 */
#pragma once

#include "clock.h"
#include "estimator.h"

namespace navigation {

    /// Call after sensing update()
    void update(const clock::Tick& tick);

    estimation::Estimator& estimator();

    Vec3 rocketFromImu(Vec3 imu);

    Vec3 rocketFromMag(Vec3 mag);

} // namespace navigation
