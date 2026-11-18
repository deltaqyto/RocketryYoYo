/**
 * @file main_deployment.cpp
 * @brief Main deployment state
 */
#include "main_deployment.h"

#include "pyro_control.h"

void fsm::states::MainDeployment::entry(const clock::Tick& tick) {
    pyro_control::fire(tick, pyro_control::Charge::kMain);
}

std::optional<fsm::Exit> fsm::states::MainDeployment::next(const clock::Tick&) {
    return Exit{StateId::kMainDescent};
}
