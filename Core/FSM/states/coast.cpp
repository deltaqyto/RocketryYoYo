/**
 * @file coast.cpp
 * @brief Coast state
 */
#include "coast.h"

void fsm::states::Coast::entry(const clock::Tick&) {
    steps_.skip();
    apogee_.reset();
}

void fsm::states::Coast::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        apogee_.update(step);
    }
}

std::optional<fsm::Exit> fsm::states::Coast::next(const clock::Tick& tick) {
    flight::Timeline& timeline = flight::timeline();

    if (apogee_.detected()) {
        timeline.apogee_ticks = apogee_.since();
        return Exit{StateId::kApogee, kPastApogee};
    }

    if (flight::apogeeOverdue(tick)) {
        timeline.apogee_ticks = tick.now_ticks;
        return Exit{StateId::kApogee, kApogeeOverdue};
    }

    return std::nullopt;
}
