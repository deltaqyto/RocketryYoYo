/**
 * @file sensing.cpp
 * @brief Sensor feeds derived from the driver feeds
 */
#include "sensing.h"

#include "gps.h"
#include "hardware.h"
#include "imu.h"
#include "time_fit.h"

namespace {

    sensing::ImuIncrementFeed g_imu_increments;
    sensing::TimeFitFeed g_time_fit_feed;

    timefit::Fit g_time_fit;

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

    /// Publish the fit after an accepted edge
    void publishTimeFit(uint64_t time_ticks) {
        sensing::TimeFit snapshot = {};

        snapshot.time_ticks = time_ticks;
        snapshot.valid = g_time_fit.valid();
        snapshot.edges = g_time_fit.edges();
        snapshot.rate_ppm = g_time_fit.ratePpm();
        snapshot.residual_ns = g_time_fit.residualNs();

        g_time_fit_feed.push(snapshot);
    }

} // namespace

void sensing::update(const clock::Tick&) {
    // Built on the first call to avoid undefined behaviour with uninitialised drivers
    static Cursor<Imu::SampleFeed> imu(hardware::imu().samples());
    static Cursor<Gps::PpsFeed> pps(hardware::gps().ppsEdges());

    Imu::Sample sample = {};

    while (imu.next(sample)) {
        sumIncrement(sample);
    }

    Gps::Pps edge = {};

    while (pps.next(edge)) {
        const timefit::Edge fit_edge = {edge.time_ticks, static_cast<uint64_t>(edge.itow_ms) * 1000000ull};

        if (g_time_fit.add(fit_edge)) {
            publishTimeFit(edge.time_ticks);
        }
    }
}

const sensing::ImuIncrementFeed& sensing::imuIncrements() {
    return g_imu_increments;
}

const sensing::TimeFitFeed& sensing::timeFit() {
    return g_time_fit_feed;
}
