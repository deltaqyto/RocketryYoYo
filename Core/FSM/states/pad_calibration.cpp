/**
 * @file pad_calibration.cpp
 * @brief Pad calibration state
 */
#include "pad_calibration.h"

#include "calibration_runner.h"
#include "calibration_set.h"
#include "hardware.h"
#include "navigation.h"
#include "voltage_sense.h"

void fsm::states::PadCalibration::entry(const clock::Tick&) {
    calibration::runner::queue(calibration::ProcedureId::kPad);
    fault_.reset();
    pad_failed_ = false;
    reset_ = false;
}

void fsm::states::PadCalibration::loop(const clock::Tick& tick) {
    // Will have to wait, since drivers take time to enter kOk from startup
    fault_.update(!flight::requiredOk() || !batteryGood(), tick.now_ticks);

    if (reset_) {
        return;
    }

    switch (calibration::runner::outcome(calibration::ProcedureId::kPad)) {
        case calibration::runner::Outcome::kDone:
            flight::resetPad(calibration::get<calibration::Run>());
            reset_ = true;
            reset_ticks_ = tick.now_ticks;
            break;
        case calibration::runner::Outcome::kFailed:
            pad_failed_ = true;
            break;
        default:
            break;
    }
}

std::optional<fsm::Exit> fsm::states::PadCalibration::next(const clock::Tick& tick) {
    if (!calibration::complete()) {
        return Exit{StateId::kError, kUncalibrated};
    }

    if (startupFailed()) {
        return Exit{StateId::kError, kStartupFailed};
    }

    if (pad_failed_) {
        return Exit{StateId::kError, kPadFailed};
    }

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

bool fsm::states::PadCalibration::batteryGood() {
    return hardware::voltageSense().reading().average_voltage >= flight::kBatteryFloorV;
}

bool fsm::states::PadCalibration::startupFailed() {
    for (calibration::ProcedureId id : calibration::kStartupProcedures) {
        if (calibration::runner::outcome(id) == calibration::runner::Outcome::kFailed) {
            return true;
        }
    }

    return false;
}