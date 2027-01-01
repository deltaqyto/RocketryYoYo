/**
 * @file coast.cpp
 * @brief Coast state
 */
#include "coast.h"

#include "fin_control.h"
#include "flight.h"
#include "pyro_control.h"
#include "roll_program.h"

void fsm::states::Coast::entry(const clock::Tick&) {
    steps_.skip();
    apogee_.reset();
    coning_.reset();
}

void fsm::states::Coast::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        apogee_.update(step);
        coning_.update(step);
    }
}

std::optional<fsm::Exit> fsm::states::Coast::next(const clock::Tick& tick) {
    flight::Timeline& timeline = flight::timeline();

    // An apogee exit in the same pass would mask the coning, so it is checked first
    if (apogee_.detected()) {
        timeline.apogee_ticks = apogee_.since();

        // Apogee ends the coning watch for good, so the charges can no longer fire from it
        coning_.shutdown();

        return Exit{StateId::kApogee, kPastApogee};
    }

    if (flight::apogeeOverdue(tick)) {
        timeline.apogee_ticks = tick.now_ticks;

        coning_.shutdown();

        return Exit{StateId::kApogee, kApogeeOverdue};
    }

    if (coning_.detected()) {
        // Stopped before the neutral command so the program cannot override it
        rollprogram::stop(tick);
        fincontrol::setNeutralThenDisable(tick);

        // The two charges must fire together
        pyro_control::fire(tick, pyro_control::Charge::kYoYo1a);
        pyro_control::fire(tick, pyro_control::Charge::kYoYo1b);

        coning_.shutdown();
    }

    return std::nullopt;
}
