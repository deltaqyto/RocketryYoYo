/**
 * @file sensing.cpp
 * @brief Sensor feeds derived from the driver feeds
 */
#include "sensing.h"

#include "hardware.h"
#include "imu.h"

namespace {

    sensing::ImuIncrementFeed g_imu_increments;

    sensing::ImuIncrement g_increment = {};
    uint8_t g_increment_samples = 0;

    /// Fold a sample into the increment
    void sumIncrement(const Imu::Sample& sample) {
        // Discard if ids are not adjacent, since that indicates dropped records
        if (g_increment_samples != 0 && sample.id != g_increment.id + 1) {
            g_increment_samples = 0;
        }

        if (g_increment_samples == 0) {
            g_increment = {};
        }

        for (uint8_t axis = 0; axis < 3; axis++) {
            g_increment.accel[axis] += sample.accel[axis];
            g_increment.gyro[axis] += sample.gyro[axis];
        }

        g_increment.temperature += sample.temperature;
        g_increment.time_ticks = sample.time_ticks;
        g_increment.id = sample.id;
        g_increment_samples++;

        if (g_increment_samples == sensing::kImuIncrementSamples) {
            g_imu_increments.push(g_increment);
            g_increment_samples = 0;
        }
    }

} // namespace

void sensing::update(const clock::Tick&) {
    // Built on the first call to avoid undefined behaviour with uninitialised drivers
    static Cursor<Imu::SampleFeed> imu(hardware::imu().samples());

    Imu::Sample sample = {};

    while (imu.next(sample)) {
        sumIncrement(sample);
    }
}

const sensing::ImuIncrementFeed& sensing::imuIncrements() {
    return g_imu_increments;
}
