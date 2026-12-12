/**
 * @file calibration_bench.cpp
 * @brief Calibration wrapper for bench operations
 */
#include "calibration_bench.h"

#include <stdio.h>
#include <string.h>

#include "calibration_runner.h"
#include "calibration_set.h"
#include "fsm.h"
#include "hardware.h"
#include "led.h"
#include "pyro.h"
#include "usb.h"

namespace {

    using calibration::runner::State;
    using calibration::runner::Status;

    // Repeat logs periodically for usb recovery
    constexpr uint64_t kReportTicks = 3ull * clock::kTicksPerSecond;

    constexpr rgbled::Program kRunningBlink{200, 800, 0, 1, 0};
    constexpr rgbled::Program kStepFlash{100, 0, 0, 1, 1};

    uint64_t g_next_report_ticks = 0;

    char g_line[32] = {};
    uint8_t g_line_length = 0;

    State g_shown_state = State::kIdle;
    uint16_t g_shown_progress = 0;
    bool g_flashing = false;

    bool g_exit_requested = false;

#ifdef CALIBRATION_BENCH_START
    bool g_autostart_pending = true;
#endif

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

    const char* sourceName(config::Source source) {
        switch (source) {
            case config::Source::kMeasured:
                return "measured";
            case config::Source::kUnity:
                return "UNITY";
            case config::Source::kStale:
                return "stale";
            case config::Source::kMissing:
                break;
        }

        return "MISSING";
    }

    const char* stateName(State state) {
        switch (state) {
            case State::kRunning:
                return "running";
            case State::kSaved:
                return "saved";
            case State::kInUse:
                return "in use";
            case State::kPartial:
                return "PARTIAL";
            case State::kFailed:
                return "FAILED";
            case State::kIdle:
                break;
        }

        return "idle";
    }

    void report() {
        char text[96];

        for (uint8_t index = 0; index < calibration::recordCount(); index++) {
            const config::Slot& slot = calibration::recordAt(index);

            snprintf(text, sizeof(text), "%-12s %s\r\n", calibration::nameOf(slot.id), sourceName(slot.source));
            usb::write(text);
        }

        const Status status = calibration::runner::status();

        if (status.subject != nullptr) {
            snprintf(text, sizeof(text), "%s %s %u/%u residual %.5f %s\r\n", status.subject, stateName(status.state), status.progress, status.goal, static_cast<double>(status.residual), status.failure != nullptr ? status.failure : "");
            usb::write(text);
        }

        usb::write("procedures:");

        for (calibration::ProcedureId id : calibration::kProcedures) {
            usb::write(" ");
            usb::write(calibration::procedureFor(id)->name());
        }

        usb::write("\r\ncommands: start <procedure>, unity|forget <record>, unity all, finish, abort, exit\r\n\r\n");
    }

    /// Provides null if accepted or a reason for refusal
    const char* runLine(char* line) {
        char* const argument = strchr(line, ' ');

        if (argument != nullptr) {
            *argument = '\0';
        }

        const char* const name = argument != nullptr ? argument + 1 : "";

        if (strcmp(line, "exit") == 0) {
            g_exit_requested = true;
            return nullptr;
        }

        if (strcmp(line, "finish") == 0) {
            return calibration::runner::finish();
        }

        if (strcmp(line, "abort") == 0) {
            return calibration::runner::abort();
        }

        if (strcmp(line, "start") == 0) {
            calibration::ProcedureId id = calibration::ProcedureId::kPoses;

            return calibration::procedureIdOf(name, id) ? calibration::runner::start(id) : "no procedure by that name";
        }

        if (strcmp(line, "unity") == 0 && strcmp(name, "all") == 0) {
            return calibration::runner::unityAll();
        }

        const bool unity = strcmp(line, "unity") == 0;

        if (unity || strcmp(line, "forget") == 0) {
            config::RecordId id = config::RecordId::kAccel;

            if (!calibration::idOf(name, id)) {
                return "no record by that name";
            }

            return unity ? calibration::runner::unity(id) : calibration::runner::forget(id);
        }

        return "unknown command";
    }

    void readConsole() {
        uint8_t byte = 0;

        while (usb::read(&byte, 1) == 1) {
            if (byte == '\r' || byte == '\n') {
                g_line[g_line_length] = '\0';

                if (g_line_length > 0) {
                    const char* const refusal = runLine(g_line);

                    if (refusal != nullptr) {
                        usb::write("refused: ");
                        usb::write(refusal);
                        usb::write("\r\n");
                    }

                    g_next_report_ticks = 0;
                }

                g_line_length = 0;
            } else if (g_line_length < sizeof(g_line) - 1) {
                g_line[g_line_length] = static_cast<char>(byte);
                g_line_length++;
            }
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

    usb::attach(nullptr);

    g_exit_requested = false;
    g_shown_state = runner::status().state;
    showState(g_shown_state);
}

void calibration::bench::detach() {
    usb::detach();

    if (!hardware::pyro().attach()) {
        hardware::reportFault(hardware::Subsystem::kPyro);
    }
}

void calibration::bench::update(const clock::Tick& tick) {
    usb::update();
    readConsole();

#ifdef CALIBRATION_BENCH_START
    if (g_autostart_pending && runner::start(ProcedureId::CALIBRATION_BENCH_START) == nullptr) {
        g_autostart_pending = false;
    }
#endif

    updateLed(runner::status());

    if (usb::connected() && tick.now_ticks >= g_next_report_ticks) {
        report();
        g_next_report_ticks = tick.now_ticks + kReportTicks;
    }
}

bool calibration::bench::exitRequested() {
    return g_exit_requested;
}
