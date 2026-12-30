/**
 * @file calibration_runner.h
 * @brief Runs calibration procedures one at a time and stores what they measure
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "config_types.h"
#include "procedure.h"

namespace calibration::runner {

    enum class Outcome : uint8_t {
        kNone, ///< Not queued since boot
        kQueued,
        kRunning,
        kDone, ///< Every result is in the set
        kPartial, ///< Some results are in the set. The procedure's failure() names what was dropped
        kFailed, ///< Nothing was committed. The procedure's failure() says why, and lastResult() holds any figures it rejected
        kAborted, ///< Given up, or the FSM left the state it was queued in
    };

    enum class State : uint8_t {
        kIdle,
        kRunning,
        kSaved, ///< Every result of the last command is in use and stored
        kInUse, ///< Every result of the last procedure is in use, but only in RAM
        kPartial, ///< Some results of the last procedure are in use. failure names what was dropped
        kFailed, ///< The last procedure or save failed. failure says why
    };

    /// The procedure or record command started most recently
    struct Status {
        State state;
        const char* subject; ///< Name of the procedure or record. Null before any
        uint16_t progress;
        uint16_t goal;
        float residual; ///< Of the last fit. Negative if it has none
        const char* failure; ///< Null unless kPartial or kFailed
    };

    /// Queue kStartupProcedures. Call once the records are loaded and the FSM is started
    void begin();

    /// Call once per loop, ahead of the FSM
    void update(const clock::Tick& tick);

    /// Run once those queued ahead of it are done and its devices are ready. Aborted if the FSM leaves the active state first. False if it is already queued or running, or the queue is full
    bool queue(ProcedureId id);

    /// Of the last time id was queued
    Outcome outcome(ProcedureId id);

    Status status();

    // Commands for a control link. Each returns null if taken, or why it was refused. All are refused outside the diagnostics state

    /// Results are saved when the procedure completes
    const char* start(ProcedureId id);

    /// Fit what the running procedure holds
    const char* finish();

    /// Give up the running procedure
    const char* abort();

    /// Reeason for unity() or forget() to refuse record, or null. Record 0 checks unityAll()
    const char* recordRefusal(config::RecordId record);

    /// Fill a record with figures that change nothing, and save
    const char* unity(config::RecordId record);

    /// Fill every missing record with figures that change nothing, and save
    const char* unityAll();

    /// Drop a record and save
    const char* forget(config::RecordId record);

} // namespace calibration::runner
