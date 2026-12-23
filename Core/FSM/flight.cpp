/**
 * @file flight.cpp
 * @brief Timings, events and gate helpers for all flight states
 */
#include "flight.h"

#include "hardware.h"
#include "navigation.h"

namespace {

    // Require all devices except:
    constexpr uint32_t kNotNeededFaults = hardware::faultBit(hardware::Subsystem::kRadio);

    constexpr hardware::Subsystem kRequiredDrivers[] = {
        hardware::Subsystem::kImu,
        hardware::Subsystem::kMag,
        hardware::Subsystem::kBarometer,
        hardware::Subsystem::kGps,
        hardware::Subsystem::kVoltageSense,
        hardware::Subsystem::kFlash,
        hardware::Subsystem::kSdCard,
        hardware::Subsystem::kServo,
        hardware::Subsystem::kPyro,
    };

    fsm::flight::Timeline g_timeline = {};

    fsm::flight::PadRunFeed g_pad_runs;
    calibration::Run g_pad_run = {};
    bool g_has_pad_run = false;
    bool g_launch_latched = false;

} // namespace

fsm::flight::Timeline& fsm::flight::timeline() {
    return g_timeline;
}

void fsm::flight::resetPad(const calibration::Run& run) {
    estimation::Estimator& estimator = navigation::estimator();

    // The estimator takes rocket axes, while the published run keeps the IMU's
    calibration::Run rocket_run = run;
    rocket_run.gyro_zero = navigation::rocketFromImu(run.gyro_zero);

    if (estimator.reset(rocket_run)) {
        g_pad_run = run;
        g_has_pad_run = true;
        g_pad_runs.push(run);
    }

    // Raise even when the reset is ignored
    // Sudden motion can cause the solution hint to drift but a full still window could have passed
    estimator.setStationary(true);
}

void fsm::flight::setLaunchLatched(bool latched) {
    g_launch_latched = latched;
}

bool fsm::flight::launchLatched() {
    return g_launch_latched;
}

bool fsm::flight::hasPadRun() {
    return g_has_pad_run;
}

const calibration::Run& fsm::flight::padRun() {
    return g_pad_run;
}

const fsm::flight::PadRunFeed& fsm::flight::padRuns() {
    return g_pad_runs;
}

bool fsm::flight::apogeeOverdue(const clock::Tick& tick) {
    if (g_timeline.launch_ticks == 0) {
        return false;
    }

    return tick.now_ticks - g_timeline.launch_ticks >= kLatestApogeeTicks;
}

bool fsm::flight::requiredStarted() {
    return (hardware::faults() & ~kNotNeededFaults) == 0;
}

bool fsm::flight::requiredOk() {
    for (hardware::Subsystem subsystem : kRequiredDrivers) {
        if (hardware::status(subsystem) != DeviceStatus::kOk) {
            return false;
        }
    }

    return true;
}

fsm::flight::Hold::Hold(uint64_t duration_ticks)
    : duration_ticks_(duration_ticks) {
}

bool fsm::flight::Hold::update(bool condition, uint64_t time_ticks) {
    if (!condition) {
        active_ = false;
        return false;
    }

    if (!active_) {
        active_ = true;
        since_ticks_ = time_ticks;
    }

    latest_ticks_ = time_ticks;
    return held();
}

void fsm::flight::Hold::reset() {
    active_ = false;
}

bool fsm::flight::Hold::held() const {
    return active_ && latest_ticks_ - since_ticks_ >= duration_ticks_;
}

uint64_t fsm::flight::Hold::since() const {
    return since_ticks_;
}

void fsm::flight::StepReader::skip() {
    last_id_ = navigation::estimator().newestId();
}

bool fsm::flight::StepReader::next(estimation::Step& out) {
    const estimation::Estimator& estimator = navigation::estimator();
    const uint32_t newest = estimator.newestId();
    uint32_t id = last_id_ + 1;

    if (id < estimator.oldestId()) {
        id = estimator.oldestId();
    }

    // Inertial sample ids, so nonconsecutive ids for consecutive steps
    for (; id <= newest; id++) {
        if (estimator.step(id, out)) {
            last_id_ = id;
            return true;
        }
    }

    return false;
}
