/**
 * @file roll_program.h
 * @brief Roll program interface and runner
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "estimator.h"
#include "feed.h"

namespace rollprogram {

    /// Rocket state handed to a program at each evaluation
    struct Input {
        uint64_t time_ticks; ///< Clock time of the evaluation
        uint64_t elapsed_ticks; ///< Time since the program was started
        float neutral_deg; ///< Fin angle taken as neutral

        // A reference keeps programs on live state without copying per evaluation
        const estimation::Estimator& estimator;
    };

    /// Roll program: emits the fin angle to command at each evaluation
    class Program {
    public:
        /// Fin angle to command at this evaluation
        virtual float angleDeg(const Input&) const = 0;

    protected:
        // Non-virtual to keep operator delete out of the link
        ~Program() = default;
    };

    /// Stub program that holds the fin at the neutral angle
    class Neutral : public Program {
    public:
        float angleDeg(const Input& input) const override {
            return input.neutral_deg;
        }
    };

    /// Fin angle commanded at an evaluation
    struct Command {
        uint64_t time_ticks; ///< Time of the command
        uint32_t id; ///< Monotonic increasing id
        float angle_deg; ///< Fin angle
    };

    using CommandFeed = Feed<Command, 4>;

    /// Begin running program. Ignored while a program is already running or the estimator holds no solution
    void start(const clock::Tick& tick, const Program& program);

    /// Stop the running program and command the fin back to neutral. Sent even when nothing is running, unless the last commanded angle already is neutral
    void stop(const clock::Tick& tick);

    /// Evaluate the running program and command the fin. Call once per loop. Stops the program if the estimator loses its solution
    void update(const clock::Tick& tick);

    const CommandFeed& commands();

} // namespace rollprogram