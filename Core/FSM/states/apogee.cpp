/**
 * @file apogee.cpp
 * @brief Apogee state
 */
#include "apogee.h"

#include "flight.h"
#include "log_offload.h"
#include "pyro_control.h"

void fsm::states::Apogee::entry(const clock::Tick& tick) {
    pyro_control::fire(tick, pyro_control::Charge::kDrogue);

    // A second copy of the log, in case the landing is rough
    log_offload::snapshot(tick.now_ticks + flight::kSnapshotDelayTicks);
}

std::optional<fsm::Exit> fsm::states::Apogee::next(const clock::Tick&) {
    return Exit{StateId::kDrogueDescent};
}
