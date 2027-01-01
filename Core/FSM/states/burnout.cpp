/**
 * @file burnout.cpp
 * @brief Burnout state
 */
#include "burnout.h"

#include "hardware.h"
#include "pyro.h"
#include "roll_program.h"

namespace {

    rollprogram::Neutral g_roll;

} // namespace

void fsm::states::Burnout::entry(const clock::Tick& tick) {
    // Arm if not already done earlier
    hardware::pyro().arm();

    // TODO activate science package
    rollprogram::start(tick, g_roll);
}

std::optional<fsm::Exit> fsm::states::Burnout::next(const clock::Tick&) {
    return Exit{StateId::kCoast};
}
