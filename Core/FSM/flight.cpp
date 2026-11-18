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

} // namespace

fsm::flight::Timeline& fsm::flight::timeline() {
    return g_timeline;
}

void fsm::flight::resetPad() {
    estimation::Estimator& estimator = navigation::estimator();

    // TODO: the calibration run data is required here and should be passed to reset(), then stored if it is accepted
    estimator.reset();

    // Raise even when the reset is ignored
    // Sudden motion can cause the solution hint to drift but a full still window could have passed
    estimator.setStationary(true);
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
