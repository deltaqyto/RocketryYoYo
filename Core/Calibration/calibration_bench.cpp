/**
 * @file calibration_bench.cpp
 * @brief Calibration wrapper for bench operations
 */
#include "calibration_bench.h"

#include "calibration_runner.h"
#include "calibration_set.h"
#include "fsm.h"
#include "hardware.h"
#include "led.h"
#include "pyro.h"

namespace {

    using calibration::runner::State;
    using calibration::runner::Status;

    constexpr rgbled::Program kRunningBlink{200, 800, 0, 1, 0};
    constexpr rgbled::Program kStepFlash{100, 0, 0, 1, 1};

    State g_shown_state = State::kIdle;
    uint16_t g_shown_progress = 0;
    bool g_flashing = false;

    /// Colour for the current state. Device faults keep the LED for their blink code
    void showState(State state) {
        g_flashing = false;

        if (hardware::faults() != 0) {
            return;
        }

        switch (state) {
            case State::kRunning:
                rgbled::play(rgbled::Colour::blue, kRunningBlink);
                break;
            case State::kPartial:
            case State::kFailed:
                rgbled::play(rgbled::Colour::red, rgbled::kSolid);
                break;
            case State::kIdle:
            case State::kSaved:
            case State::kInUse:
                rgbled::play(calibration::complete() ? rgbled::Colour::green : rgbled::Colour::yellow, rgbled::kSolid);
                break;
        }
    }

    void updateLed(const Status& status) {
        if (status.state != g_shown_state) {
            g_shown_state = status.state;
            g_shown_progress = status.progress;
            showState(status.state);
            return;
        }

        // A flash per step
        if (status.state == State::kRunning && status.progress != g_shown_progress && hardware::faults() == 0) {
            rgbled::play(rgbled::Colour::cyan, kStepFlash);
            g_flashing = true;
        }

        g_shown_progress = status.progress;

        if (g_flashing && rgbled::done()) {
            showState(status.state);
        }
    }

} // namespace

bool calibration::bench::enter() {
    const fsm::StateId active = fsm::active();

    // Neither state has armed anything, and an uncalibrated board waits in kError
    if (active != fsm::StateId::kCalibration && active != fsm::StateId::kError) {
        return false;
    }

    return fsm::force(fsm::StateId::kBench);
}

void calibration::bench::attach() {
    // For safety, turn off the pyros
    hardware::pyro().detach();

    g_shown_state = runner::status().state;
    showState(g_shown_state);
}

void calibration::bench::detach() {
    if (!hardware::pyro().attach()) {
        hardware::reportFault(hardware::Subsystem::kPyro);
    }
}

void calibration::bench::update() {
    updateLed(runner::status());
}
