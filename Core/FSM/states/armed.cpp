/**
 * @file armed.cpp
 * @brief Armed state
 */
#include "armed.h"

#include "calibration_runner.h"
#include "calibration_set.h"
#include "hardware.h"
#include "servo.h"

void fsm::states::Armed::entry(const clock::Tick&) {
    // Default into safe starting angle when armed
    hardware::servo().setEnable(true);
    hardware::servo().setPosition(calibration::get<calibration::ServoDefault>().angle_deg);

    calibration::runner::queue(calibration::ProcedureId::kPad);
    launch_.reset();
}

void fsm::states::Armed::loop(const clock::Tick&) {
    // Keep refreshing the solution while waiting
    switch (calibration::runner::outcome(calibration::ProcedureId::kPad)) {
        case calibration::runner::Outcome::kDone:
            flight::resetPad(calibration::get<calibration::Run>());
            calibration::runner::queue(calibration::ProcedureId::kPad);
            break;
        case calibration::runner::Outcome::kFailed:
            // The last good run stays in use
            calibration::runner::queue(calibration::ProcedureId::kPad);
            break;
        default:
            break;
    }

    launch_.update();
}

std::optional<fsm::Exit> fsm::states::Armed::next(const clock::Tick&) {
    // Deliberately no fault-based exit from here, since this unit has no way to remotely indicate failure
    if (launch_.detected()) {
        flight::timeline().launch_ticks = launch_.since();
        return Exit{StateId::kBoost};
    }

    return std::nullopt;
}
