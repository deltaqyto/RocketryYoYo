/**
 * @file procedure.h
 * @brief A calibration procedure
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "config_types.h"

namespace calibration {

    enum class ProcedureId : uint8_t {
        kPoses,
        kSoak,
        kSpin,
        kTumble,
        kVoltageSteps,
        kSweep,
        kRoll,
        kShuntZero,
        kPad,
    };

    inline constexpr ProcedureId kProcedures[] = {
        ProcedureId::kPoses,
        ProcedureId::kSoak,
        ProcedureId::kSpin,
        ProcedureId::kTumble,
        ProcedureId::kVoltageSteps,
        ProcedureId::kSweep,
        ProcedureId::kRoll,
        ProcedureId::kShuntZero,
        ProcedureId::kPad,
    };

    inline constexpr uint8_t kProcedureCount = sizeof(kProcedures) / sizeof(kProcedures[0]);

    /// Queued at boot, in this order
    inline constexpr ProcedureId kStartupProcedures[] = {
        ProcedureId::kShuntZero,
    };

    struct RecordList {
        const config::RecordId* ids;
        uint8_t count;
    };

    inline bool contains(RecordList list, config::RecordId id) {
        for (uint8_t index = 0; index < list.count; index++) {
            if (list.ids[index] == id) {
                return true;
            }
        }

        return false;
    }

    class Procedure {
    public:
        enum class Phase : uint8_t {
            kRunning,
            kDone, ///< commit() may be called. failure() provides names for any result that was dropped
            kFailed, ///< Nothing to commit. failure() provides reasons
        };

        /// Figures from the last run for one record, whether or not they were good enough to commit
        struct Figures {
            const void* data; ///< Null if the run never got as far as figures for this record
            uint16_t bytes;
            bool accepted; ///< Within every limit, so commit() writes them
        };

        /// Short lower case name
        virtual const char* name() const = 0;

        /// Records taken from the set while running, which must be measured before begin()
        virtual RecordList prerequisites() const {
            return {nullptr, 0};
        }

        /// Mark procedure results as ephemeral and to be discarded every boot
        virtual bool perBoot() const {
            return false;
        }

        /// Procedure has all devices ready
        virtual bool ready() const = 0;

        /// Discard anything held and start. Only called while ready() and every prerequisite is measured
        virtual void begin(const clock::Tick& tick) = 0;

        /// Call once per loop while it returns kRunning
        virtual Phase update(const clock::Tick& tick) = 0;

        /// Stop gathering at the next update() and fit what is held. Does nothing if the procedure needs its full set
        virtual void finish() {
        }

        /// Stop now
        virtual void abort() {
        }

        /// Pass every good result into the set
        virtual void commit() = 0;

        /// All potentially affected records
        virtual RecordList writes() const = 0;

        /// record is one of writes()
        virtual Figures lastResult(config::RecordId record) const = 0;

        /// Steps completed, out of goal()
        virtual uint16_t progress() const = 0;

        virtual uint16_t goal() const = 0;

        /// Why the last run failed, or which of its results was dropped. Null if neither
        virtual const char* failure() const = 0;

        /// Get fit residualm or -1 if not applicable
        virtual float residual() const {
            return -1.0f;
        }

    protected:
        ~Procedure() = default;
    };

    /// Null if id is not a procedure
    Procedure* procedureFor(ProcedureId id);

    /// Get Procedure with that name. False if there is none
    bool procedureIdOf(const char* name, ProcedureId& out);

} // namespace calibration
