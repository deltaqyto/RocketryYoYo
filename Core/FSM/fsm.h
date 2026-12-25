/**
 * @file fsm.h
 * @brief Flight state machine
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "feed.h"

/*
 * Build with -DFSM_START_STATE=<StateId enumerator> to override start().
 */

namespace fsm {

    /// In flight order
    enum class StateId : uint8_t {
        kCalibration,
        kArmed,
        kBoost,
        kBurnout,
        kCoast,
        kApogee,
        kDrogueDescent,
        kMain,
        kMainDescent,
        kLanded,
        kError,

        // Special states
        kBench, ///< Calibration procedures
        kPyroTest, ///< One-shot pyro fire

        kCount,
    };

    /// State exit information
    struct Exit {
        StateId target;
        uint8_t code = 0; ///< Meaning is set by the state that is leaving
    };

    /// One state being entered
    struct Entry {
        enum class Cause : uint8_t {
            kStart, ///< The start state, on the first update()
            kExit, ///< The previous state's next()
            kForced, ///< force()
        };

        uint64_t time_ticks; ///< Start of the pass it was entered on
        StateId state;
        StateId previous; ///< Same as state for kStart
        Cause cause;
        uint8_t code; ///< Exit::code for kExit, otherwise 0
    };

    using EntryFeed = Feed<Entry, 8>;

    /// Name the state the first update() enters. Must be called. kError if never called. False if out of range
    bool start(StateId target);

    /// Try to make a state transition, then run the active state. Call once per loop
    void update(const clock::Tick& tick);

    /// Enter target on the next update(). Re-runs entry() if target is active. False if out of range
    bool force(StateId target);

    /// True for states that are considered on the ground
    bool isGroundState(StateId state);

    /// States that can be freely reached when on the ground
    bool isGroundJumpTarget(StateId state);

    /// Fire one charge while kPyroTest is active
    bool pyroTestFire(uint16_t chargeId);

    StateId active();

    /// The state start() named. kError if never called
    StateId startState();

    /// Lowercase state name. "?" if out of range
    const char* name(StateId state);

    const EntryFeed& entries();

} // namespace fsm
