/**
 * @file calibration.cpp
 * @brief Calibration state
 */
#include "calibration.h"

#include "hardware.h"
#include "navigation.h"
#include "voltage_sense.h"

void fsm::states::Calibration::entry(const clock::Tick& tick) {
    survey_.restart(tick);
    fault_.reset();
    reset_ = false;
}

void fsm::states::Calibration::loop(const clock::Tick& tick) {
    // Will have to wait, since drivers take time to enter kOk from startup
    fault_.update(!flight::requiredOk() || !batteryGood(), tick.now_ticks);

    if (reset_) {
        return;
    }

    survey_.update(tick);

    if (survey_.complete()) {
        flight::resetPad(survey_.run());
        reset_ = true;
        reset_ticks_ = tick.now_ticks;
    }
}

std::optional<fsm::Exit> fsm::states::Calibration::next(const clock::Tick& tick) {
    if (fault_.held()) {
        return Exit{StateId::kError, kDeviceFault};
    }

    if (!reset_) {
        return std::nullopt;
    }

    const estimation::Mode mode = navigation::estimator().mode();

    if (mode == estimation::Mode::kFailed) {
        return Exit{StateId::kError, kEstimatorFailed};
    }

    if (mode == estimation::Mode::kNavigating) {
        return Exit{StateId::kArmed, kNavigating};
    }

    if (tick.now_ticks - reset_ticks_ >= flight::kNavigateTimeoutTicks) {
        return Exit{StateId::kError, kNavigateTimedOut};
    }

    return std::nullopt;
}

bool fsm::states::Calibration::batteryGood() {
    return hardware::voltageSense().reading().average_voltage >= flight::kBatteryFloorV;
}
