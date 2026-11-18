/**
 * @file armed.cpp
 * @brief Armed state
 */
#include "armed.h"

void fsm::states::Armed::entry(const clock::Tick& tick) {
    survey_.restart(tick);
    launch_.reset();
}

void fsm::states::Armed::loop(const clock::Tick& tick) {
    // Keep refreshing the solution while waiting
    survey_.update(tick);

    if (survey_.complete()) {
        // TODO: the calibration run data is required here and should be passed to resetPad()
        flight::resetPad();
        survey_.restart(tick);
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
