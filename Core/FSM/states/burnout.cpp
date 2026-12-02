/**
 * @file burnout.cpp
 * @brief Burnout state
 */
#include "burnout.h"

#include "hardware.h"
#include "pyro.h"

void fsm::states::Burnout::entry(const clock::Tick&) {
    // Arm if not already done earlier
    hardware::pyro().arm();

    // TODO activate science package
}

std::optional<fsm::Exit> fsm::states::Burnout::next(const clock::Tick&) {
    return Exit{StateId::kCoast};
}
