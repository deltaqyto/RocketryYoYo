/**
 * @file device_modes.cpp
 * @brief Named modes for how loggers behave
 */
#include "device_modes.h"

#include <optional>

namespace {

    std::optional<device_modes::Mode> g_mode;

} // namespace

void device_modes::set(Mode mode) {
    if (g_mode == mode) {
        return;
    }

    g_mode = mode;

    switch (mode) {
        case Mode::kCalibration:
            // TODO: which log streams run, and at what rates, while the pad is surveyed
            break;
        case Mode::kPad:
            // TODO: which sensors are logged, and at what rates, through a wait of unknown length
            // TODO: GPS and radio behaviour while waiting
            break;
        case Mode::kAscent:
            // TODO: which sensors are logged, and at what rates
            // TODO: how samples held from before this mode reach the log
            break;
        case Mode::kDescent:
            // TODO: which sensors are logged, and at what rates
            break;
        case Mode::kLanded:
            // TODO: which log streams keep running once on the ground
            // TODO: radio and GPS behaviour for finding the vehicle
            break;
        case Mode::kFault:
            // TODO: which log streams run, so that a failed startup can be read back from the log
            // TODO: how the fault is reported
            break;
        case Mode::kBench:
            break;
    }
}

void device_modes::update(const clock::Tick&) {
    // TODO: anything timed within a mode, such as how long the sensors keep logging once kLanded is entered
}
