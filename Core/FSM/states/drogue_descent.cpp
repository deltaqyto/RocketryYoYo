/**
 * @file drogue_descent.cpp
 * @brief Descent under drogue
 */
#include "drogue_descent.h"

#include "log_offload.h"

void fsm::states::DrogueDescent::entry(const clock::Tick&) {
    steps_.skip();
    below_cutoff_.reset();
    main_.reset();
    landed_.reset();
}

void fsm::states::DrogueDescent::loop(const clock::Tick&) {
    estimation::Step step = {};

    while (steps_.next(step)) {
        if (below_cutoff_.update(step.altitude_m < flight::kSnapshotCutoffM, step.time)) {
            // Need to stop this before getting to parachute altitude, since the snapshot process runs blocking code that exceeds the loop budget
            // The dump should finish up well before this point.
            log_offload::stopSnapshot();
        }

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
