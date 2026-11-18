/**
 * @file apogee.cpp
 * @brief Apogee state
 */
#include "apogee.h"

#include "pyro_control.h"

void fsm::states::Apogee::entry(const clock::Tick& tick) {
    pyro_control::fire(tick, pyro_control::Charge::kDrogue);
}

std::optional<fsm::Exit> fsm::states::Apogee::next(const clock::Tick&) {
    return Exit{StateId::kDrogueDescent};
}
