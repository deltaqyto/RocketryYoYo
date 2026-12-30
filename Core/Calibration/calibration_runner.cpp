/**
 * @file calibration_runner.cpp
 * @brief Runs calibration procedures one at a time and stores what they measure
 */
#include "calibration_runner.h"

#include <stdio.h>

#include "calibration_set.h"
#include "fsm.h"

namespace {

    using calibration::Procedure;
    using calibration::ProcedureId;
    using calibration::runner::Outcome;
    using calibration::runner::State;
    using calibration::runner::Status;

    constexpr const char* kBusy = "a procedure is running or queued";
    constexpr const char* kLocked = "only taken in the diagnostics state";
    constexpr const char* kPerBoot = "measured on every power-up";

    constexpr uint8_t kQueueSize = 4;

    struct Queued {
        ProcedureId id;
        fsm::StateId state; ///< Active when it was queued
    };

    Queued g_queue[kQueueSize] = {};
    uint8_t g_queued = 0;

    Procedure* g_running = nullptr;
    ProcedureId g_running_id = ProcedureId::kPoses;
    fsm::StateId g_running_state = fsm::StateId::kError;

    Outcome g_outcomes[calibration::kProcedureCount] = {};

    // A perBoot() procedure saves only its first result of each power-up
    bool g_saved_this_boot[calibration::kProcedureCount] = {};

    Status g_status = {State::kIdle, nullptr, 0, 0, -1.0f, nullptr};

    char g_refusal[48] = {};

    uint8_t indexOf(ProcedureId id) {
        return static_cast<uint8_t>(id);
    }

    void settle(Outcome outcome) {
        g_outcomes[indexOf(g_running_id)] = outcome;
        g_running = nullptr;
    }

    void fail(const char* reason) {
        g_status.state = State::kFailed;
        g_status.failure = reason;
    }

    /// Clear what the last procedure left in the status
    void beginCommand(const char* subject) {
        g_status = {State::kIdle, subject, 0, 0, -1.0f, nullptr};
    }

    bool busy() {
        return g_running != nullptr || g_queued > 0;
    }

    /// Name of the first prerequisite not yet measured, or null
    const char* unmetPrerequisite(const Procedure& procedure) {
        const calibration::RecordList needed = procedure.prerequisites();

        for (uint8_t index = 0; index < needed.count; index++) {
            if (calibration::sourceOf(needed.ids[index]) != config::Source::kMeasured) {
                return calibration::nameOf(needed.ids[index]);
            }
        }

        return nullptr;
    }

    /// Forget every record measured on top of changed, then every record measured on top of those
    void forgetDependents(config::RecordId changed) {
        for (ProcedureId id : calibration::kProcedures) {
            const Procedure* const procedure = calibration::procedureFor(id);

            if (!calibration::contains(procedure->prerequisites(), changed)) {
                continue;
            }

            const calibration::RecordList writes = procedure->writes();

            for (uint8_t index = 0; index < writes.count; index++) {
                // A forgotten record is skipped from then on, which ends the walk
                if (calibration::sourceOf(writes.ids[index]) != config::Source::kMissing) {
                    calibration::forget(writes.ids[index]);
                    forgetDependents(writes.ids[index]);
                }
            }
        }
    }

    /// dropped names a result left out of the save, or is null
    void saveOrFail(const char* dropped) {
        if (!calibration::save()) {
            fail("flash save failed");
            return;
        }

        g_status.state = dropped != nullptr ? State::kPartial : State::kSaved;
        g_status.failure = dropped;
    }

    void launch(ProcedureId id, fsm::StateId state, const clock::Tick& tick) {
        Procedure* const procedure = calibration::procedureFor(id);

        g_status = {State::kRunning, procedure->name(), 0, procedure->goal(), -1.0f, nullptr};
        g_running = procedure;
        g_running_id = id;
        g_running_state = state;
        g_outcomes[indexOf(id)] = Outcome::kRunning;
        procedure->begin(tick);
    }

    void complete() {
        g_running->commit();

        const calibration::RecordList writes = g_running->writes();

        // writes() also lists any fit that was dropped, so its dependents are forgotten too, which only costs a rerun
        for (uint8_t index = 0; index < writes.count; index++) {
            forgetDependents(writes.ids[index]);
        }

        calibration::apply();

        const uint8_t index = indexOf(g_running_id);
        const bool save = !g_running->perBoot() || !g_saved_this_boot[index];
        const char* const dropped = g_running->failure();

        // Marked before the save, so a failed save is not retried by a later run
        if (g_running->perBoot()) {
            g_saved_this_boot[index] = true;
        }

        settle(dropped != nullptr ? Outcome::kPartial : Outcome::kDone);

        if (save) {
            saveOrFail(dropped);
        } else {
            g_status.state = dropped != nullptr ? State::kPartial : State::kInUse;
            g_status.failure = dropped;
        }
    }

    void step(const clock::Tick& tick) {
        const Procedure::Phase phase = g_running->update(tick);

        g_status.progress = g_running->progress();
        g_status.goal = g_running->goal();
        g_status.residual = g_running->residual();

        if (phase == Procedure::Phase::kDone) {
            complete();
        } else if (phase == Procedure::Phase::kFailed) {
            fail(g_running->failure());
            settle(Outcome::kFailed);
        }
    }

    /// Give up anything tied to a state other than active
    void dropLeftovers(fsm::StateId active) {
        if (g_running != nullptr && g_running_state != active) {
            g_running->abort();
            settle(Outcome::kAborted);
            g_status.state = State::kIdle;
        }

        uint8_t kept = 0;

        for (uint8_t index = 0; index < g_queued; index++) {
            if (g_queue[index].state == active) {
                g_queue[kept] = g_queue[index];
                kept++;
            } else {
                g_outcomes[indexOf(g_queue[index].id)] = Outcome::kAborted;
            }
        }

        g_queued = kept;
    }

    /// Start the first queued procedure whose devices are ready
    void startNext(const clock::Tick& tick) {
        for (uint8_t index = 0; index < g_queued; index++) {
            if (!calibration::procedureFor(g_queue[index].id)->ready()) {
                continue;
            }

            const Queued next = g_queue[index];

            for (uint8_t later = index; later + 1 < g_queued; later++) {
                g_queue[later] = g_queue[later + 1];
            }

            g_queued--;
            launch(next.id, next.state, tick);
            return;
        }
    }

    /// Refusal shared by every command, or null
    const char* refuseCommand() {
        if (fsm::active() != fsm::StateId::kDiagnostics) {
            return kLocked;
        }

        return busy() ? kBusy : nullptr;
    }

} // namespace

void calibration::runner::begin() {
    for (ProcedureId id : kStartupProcedures) {
        queue(id);
    }
}

void calibration::runner::update(const clock::Tick& tick) {
    dropLeftovers(fsm::active());

    if (g_running == nullptr) {
        startNext(tick);
    }

    if (g_running != nullptr) {
        step(tick);
    }
}

bool calibration::runner::queue(ProcedureId id) {
    const Procedure* const procedure = procedureFor(id);

    if (procedure == nullptr || g_queued >= kQueueSize || unmetPrerequisite(*procedure) != nullptr) {
        return false;
    }

    if (g_running != nullptr && g_running_id == id) {
        return false;
    }

    for (uint8_t index = 0; index < g_queued; index++) {
        if (g_queue[index].id == id) {
            return false;
        }
    }

    g_queue[g_queued] = {id, fsm::active()};
    g_queued++;
    g_outcomes[indexOf(id)] = Outcome::kQueued;

    return true;
}

calibration::runner::Outcome calibration::runner::outcome(ProcedureId id) {
    return indexOf(id) < kProcedureCount ? g_outcomes[indexOf(id)] : Outcome::kNone;
}

calibration::runner::Status calibration::runner::status() {
    return g_status;
}

const char* calibration::runner::start(ProcedureId id) {
    Procedure* const procedure = procedureFor(id);

    if (procedure == nullptr) {
        return "no such procedure";
    }

    const char* const refusal = refuseCommand();

    if (refusal != nullptr) {
        return refusal;
    }

    const char* const unmet = unmetPrerequisite(*procedure);

    if (unmet != nullptr) {
        snprintf(g_refusal, sizeof(g_refusal), "%s must be measured first", unmet);
        return g_refusal;
    }

    if (!procedure->ready()) {
        return "a device it needs is not ready";
    }

    launch(id, fsm::active(), {clock::ticks64(), 0});

    return nullptr;
}

const char* calibration::runner::finish() {
    if (fsm::active() != fsm::StateId::kDiagnostics) {
        return kLocked;
    }

    if (g_running == nullptr) {
        return "nothing is running";
    }

    g_running->finish();

    return nullptr;
}

const char* calibration::runner::abort() {
    if (fsm::active() != fsm::StateId::kDiagnostics) {
        return kLocked;
    }

    if (g_running == nullptr) {
        return "nothing is running";
    }

    g_running->abort();
    settle(Outcome::kAborted);
    g_status.state = State::kIdle;

    return nullptr;
}

const char* calibration::runner::recordRefusal(config::RecordId record) {
    const char* const refusal = refuseCommand();

    if (refusal != nullptr) {
        return refusal;
    }

    return perBoot(record) ? kPerBoot : nullptr;
}

const char* calibration::runner::unity(config::RecordId record) {
    const char* const refusal = recordRefusal(record);

    if (refusal != nullptr) {
        return refusal;
    }

    beginCommand(nameOf(record));
    fillUnity(record);
    forgetDependents(record);
    apply();
    saveOrFail(nullptr);

    return nullptr;
}

const char* calibration::runner::unityAll() {
    const char* const refusal = refuseCommand();

    if (refusal != nullptr) {
        return refusal;
    }

    for (uint8_t index = 0; index < recordCount(); index++) {
        const config::RecordId record = recordAt(index).id;

        // Measured figures stay. Only the gaps are filled
        if (!perBoot(record) && sourceOf(record) == config::Source::kMissing) {
            fillUnity(record);
            forgetDependents(record);
        }
    }

    beginCommand("all");
    apply();
    saveOrFail(nullptr);

    return nullptr;
}

const char* calibration::runner::forget(config::RecordId record) {
    const char* const refusal = recordRefusal(record);

    if (refusal != nullptr) {
        return refusal;
    }

    beginCommand(nameOf(record));
    calibration::forget(record);
    forgetDependents(record);
    saveOrFail(nullptr);

    return nullptr;
}
