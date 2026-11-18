/**
 * @file drogue_descent.cpp
 * @brief Descent under drogue
 */
#include "drogue_descent.h"

void fsm::states::DrogueDescent::entry(const clock::Tick&) {
    steps_.skip();
    main_.reset();
    landed_.reset();
}

void fsm::states::DrogueDescent::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        main_.update(step);
        landed_.update(step);
    }
}

std::optional<fsm::Exit> fsm::states::DrogueDescent::next(const clock::Tick&) {
    flight::Timeline& timeline = flight::timeline();

    // Prioritise main if the launch was low
    if (main_.detected()) {
        timeline.main_ticks = main_.since();
        return Exit{StateId::kMain, kBelowMain};
    }

    if (landed_.detected()) {
        timeline.landed_ticks = landed_.since();
        return Exit{StateId::kLanded, kSettled};
    }

    return std::nullopt;
}
