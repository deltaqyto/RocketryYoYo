/**
 * @file pyro_test.cpp
 * @brief One-shot pyro test state
 */
#include "pyro_test.h"

#include <optional>
#include <stddef.h>

#include "hardware.h"
#include "pyro.h"
#include "pyro_control.h"

namespace {

    using fsm::Exit;
    using fsm::StateId;
    using pyro_control::Charge;

    constexpr size_t kChargeCount = static_cast<size_t>(Charge::kCount);

    // TODO: tune this value
    /// Exit the state automatically after this time
    constexpr uint64_t kNoFireTicks = 300ull * clock::kTicksPerSecond;

} // namespace

void fsm::states::PyroTest::entry(const clock::Tick& tick) {
    fired_ = false;
    entered_ticks_ = tick.now_ticks;

    if (!hardware::pyro().attach()) {
        hardware::reportFault(hardware::Subsystem::kPyro);
    }
}

bool fsm::states::PyroTest::tryFire(uint16_t chargeId) {
    const size_t index = static_cast<size_t>(chargeId);

    if (fired_ || index >= kChargeCount) {
        return false;
    }

    fired_ = true;

    // Arm before use
    hardware::pyro().arm();

    const clock::Tick tick = {clock::ticks64(), 0};
    pyro_control::fire(tick, static_cast<Charge>(index));

    return true;
}

std::optional<fsm::Exit> fsm::states::PyroTest::next(const clock::Tick& tick) {
    if (hardware::pyro().anyFiring()) {
        // Stay until it is done firing
        return std::nullopt;
    }
    // If timeout has elapsed/has fired, exit to diagnostics
    if (fired_ || tick.now_ticks - entered_ticks_ > kNoFireTicks) {
        // Arming is state-local, so disarming on exit is the safety gate
        hardware::pyro().disarm();
        return Exit{StateId::kDiagnostics};
    }

    return std::nullopt;
}
