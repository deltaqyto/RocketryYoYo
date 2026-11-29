/**
 * @file main_descent.cpp
 * @brief Descent under main
 */
#include "main_descent.h"

void fsm::states::MainDescent::entry(const clock::Tick&) {
    steps_.skip();
    landed_.reset();
}

void fsm::states::MainDescent::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        landed_.update(step);
    }
}

std::optional<fsm::Exit> fsm::states::MainDescent::next(const clock::Tick&) {
    if (landed_.detected()) {
        flight::timeline().landed_ticks = landed_.since();
        return Exit{StateId::kLanded, kSettled};
    }

    return std::nullopt;
}
