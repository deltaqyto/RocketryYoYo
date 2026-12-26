/**
 * @file device_modes.cpp
 * @brief Named modes for how loggers behave
 */
#include "device_modes.h"

#include <optional>

#include "flight.h"
#include "logging.h"

namespace {

    // TODO: Tune this value
    constexpr uint64_t kLandedLogTicks = 15ull * clock::kTicksPerSecond;

    std::optional<device_modes::Mode> g_mode;

    /// Latch state as last seen by the pad mode
    bool g_latch_seen = false;

    /// When kLanded was first updated. Empty until then
    std::optional<uint64_t> g_landed_since;

} // namespace

void device_modes::set(Mode mode) {
    if (g_mode == mode) {
        return;
    }

    g_mode = mode;
    g_latch_seen = false;
    g_landed_since.reset();

    switch (mode) {
        case Mode::kCalibration:
        case Mode::kPad:
            logging::setEnable(false);
            break;
        case Mode::kAscent:
        case Mode::kDescent:
            // Should have started by now, but explicitly start it again in case
            logging::setEnable(true);
            break;
        case Mode::kLanded:
            break;
        case Mode::kFault:
            // Failed startup
            break;
        case Mode::kBench:
            break;
    }
}

void device_modes::update(const clock::Tick& tick) {
    if (!g_mode.has_value()) {
        return;
    }

    switch (*g_mode) {
        case Mode::kPad: {
            // Logging follows the thrust latch so the launch itself is captured.
            // If climb never confirms, the latch clears and logging stops again
            const bool latched = fsm::flight::launchLatched();

            if (latched != g_latch_seen) {
                g_latch_seen = latched;
                logging::setEnable(latched);
            }

            break;
        }
        case Mode::kLanded: {
            if (!g_landed_since.has_value()) {
                g_landed_since = tick.now_ticks;
            } else if (logging::enabled() && tick.now_ticks - *g_landed_since >= kLandedLogTicks) {
                logging::setEnable(false);
            }

            break;
        }
        default:
            break;
    }
}
