/**
 * @file navigation.cpp
 * @brief Operate the state estimator
 */
#include "navigation.h"

#include "barometer.h"
#include "feed.h"
#include "hardware.h"
#include "imu.h"
#include "magnetometer.h"
#include "math_utils.h"
#include "pyro_control.h"
#include "sensing.h"

namespace {

    estimation::Estimator g_estimator;

    // TODO: validate both on the assembled vehicle
    // Flight along the IMU's -X, with its +Z taken as radially out
    constexpr Mat3 kRocketFromImu{{{-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};

    // Flight along the magnetometer's +X. This part is left-handed
    constexpr Mat3 kRocketFromMag{{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}}};

    // Increment > 1.5x normal means a missing sample
    constexpr float kGappedS = 1.5f * static_cast<float>(sensing::kImuIncrementSamples) / static_cast<float>(Imu::kSampleRateHz);

    constexpr float kSecondsPerTick = 1.0f / static_cast<float>(clock::kTicksPerSecond);

    /// Mean of a summed axis triple, in units of the given full scale
    Vec3 meanOf(const int32_t* sum, float range) {
        const float scale = range / static_cast<float>(Imu::kCountsPerRange * sensing::kImuIncrementSamples);

        return {static_cast<float>(sum[0]) * scale, static_cast<float>(sum[1]) * scale, static_cast<float>(sum[2]) * scale};
    }

    /// Hand one increment over, spread across all the time since the last valid one so that a discarded span still reaches the integral
    void feedIncrement(const sensing::ImuIncrement& item, float dt_s) {
        const Imu& imu = hardware::imu();

        // Counts are summed like the axes, so the mean die temperature drives the gyroscope drift
        const float temperature_c = Imu::temperatureC(static_cast<float>(item.temperature) / static_cast<float>(sensing::kImuIncrementSamples));

        estimation::Increment increment = {};

        increment.time = item.time_ticks;
        increment.id = item.id;
        increment.delta_angle_rad = navigation::rocketFromImu(imu.correctGyro(meanOf(item.gyro, Imu::kGyroRangeRps), temperature_c)) * dt_s;
        increment.delta_velocity_mps = navigation::rocketFromImu(imu.correctAccel(meanOf(item.accel, Imu::kAccelRangeMps2))) * dt_s;
        increment.dt_s = dt_s;
        increment.gapped = dt_s > kGappedS;

        g_estimator.addIncrement(increment);
    }

} // namespace

void navigation::update(const clock::Tick&) {
    static Cursor<sensing::ImuIncrementFeed> increments(sensing::imuIncrements());
    static Cursor<Magnetometer::SampleFeed> field(hardware::magnetometer().samples());
    static Cursor<Barometer::SampleFeed> pressure(hardware::barometer().samples());
    static Cursor<pyro_control::EventFeed> pyro(pyro_control::events());
    static uint64_t last_increment_ticks = 0;

    // TODO: noteServo() once the servo reports when it is being driven

    pyro_control::Event event = {};

    while (pyro.next(event)) {
        if (event.type == pyro_control::Event::Type::kFired) {
            g_estimator.notePyro(event.time_ticks);
        }
    }

    // The estimator holds only the newest of each, so anything older is of no use to it
    Magnetometer::Sample field_sample = {};

    if (field.latest(field_sample)) {
        const Magnetometer::Reading reading = hardware::magnetometer().reading(field_sample);
        g_estimator.addField(reading.time_ticks, navigation::rocketFromMag(reading.field));
    }

    Barometer::Sample pressure_sample = {};

    if (pressure.latest(pressure_sample)) {
        const Barometer::Reading reading = hardware::barometer().reading(pressure_sample);
        g_estimator.addPressure(reading.time_ticks, reading.pressure);
    }

    sensing::ImuIncrement item = {};

    while (increments.next(item)) {
        if (last_increment_ticks != 0) {
            feedIncrement(item, static_cast<float>(timebase::elapsed(last_increment_ticks, item.time_ticks)) * kSecondsPerTick);
        }

        last_increment_ticks = item.time_ticks;
    }
}

estimation::Estimator& navigation::estimator() {
    return g_estimator;
}

Vec3 navigation::rocketFromImu(Vec3 imu) {
    return kRocketFromImu * imu;
}

Vec3 navigation::rocketFromMag(Vec3 mag) {
    return kRocketFromMag * mag;
}
