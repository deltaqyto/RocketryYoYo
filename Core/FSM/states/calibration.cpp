/**
 * @file calibration.cpp
 * @brief Calibration state
 */
#include "calibration.h"

#include "navigation.h"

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
        // TODO: the calibration run data is required here and should be passed to resetPad()
        flight::resetPad();
        reset_ = true;
    }
}

std::optional<fsm::Exit> fsm::states::Calibration::next(const clock::Tick&) {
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

    return std::nullopt;
}

bool fsm::states::Calibration::batteryGood() {
    return true; // TODO: check hardware::voltageSense().reading().average_voltage above the flight floor
}
