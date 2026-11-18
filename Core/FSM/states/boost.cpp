/**
 * @file boost.cpp
 * @brief Boost state
 */
#include "boost.h"

#include "navigation.h"

void fsm::states::Boost::entry(const clock::Tick& tick) {
    flight::Timeline& timeline = flight::timeline();

    // Entered without a launch being detected, by force() or as the start state
    if (timeline.launch_ticks == 0) {
        timeline.launch_ticks = tick.now_ticks;
    }

    estimation::Estimator& estimator = navigation::estimator();

    // Drop any incomplete estimator solution and activate it
    estimator.discardPartialSolution();
    estimator.setStationary(false);

    steps_.skip();
    burnout_.reset();
}

void fsm::states::Boost::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        burnout_.update(step);
    }
}

std::optional<fsm::Exit> fsm::states::Boost::next(const clock::Tick& tick) {
    flight::Timeline& timeline = flight::timeline();

    if (burnout_.detected()) {
        timeline.burnout_ticks = burnout_.since();
        return Exit{StateId::kBurnout, kThrustEnded};
    }

    if (tick.now_ticks - timeline.launch_ticks >= flight::kMaxBurnTicks) {
        timeline.burnout_ticks = tick.now_ticks;
        return Exit{StateId::kBurnout, kBurnTimedOut};
    }

    if (flight::apogeeOverdue(tick)) {
        timeline.apogee_ticks = tick.now_ticks;
        return Exit{StateId::kApogee, kApogeeOverdue};
    }

    return std::nullopt;
}
