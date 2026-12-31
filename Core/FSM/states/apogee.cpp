/**
 * @file apogee.cpp
 * @brief Apogee state
 */
#include "apogee.h"

#include "fin_control.h"
#include "flight.h"
#include "log_offload.h"
#include "pyro_control.h"
#include "roll_program.h"

void fsm::states::Apogee::entry(const clock::Tick& tick) {
    // The roll program runs to the end of coast, so it stops as Apogee is entered
    rollprogram::stop(tick);

    // The fin reaches neutral before the output is cut, so it does not coast from wherever it was
    fincontrol::setNeutralThenDisable(tick);

    pyro_control::fire(tick, pyro_control::Charge::kDrogue);

    // A second copy of the log, in case the landing is rough
    log_offload::snapshot(tick.now_ticks + flight::kSnapshotDelayTicks);
}

std::optional<fsm::Exit> fsm::states::Apogee::next(const clock::Tick&) {
    return Exit{StateId::kDrogueDescent};
}
