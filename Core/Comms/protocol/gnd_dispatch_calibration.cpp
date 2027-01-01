/**
 * @file gnd_dispatch_calibration.cpp
 * @brief calib.* and diag.enter command handlers
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "calibration_bench.h"
#include "calibration_runner.h"
#include "calibration_set.h"
#include "config_types.h"
#include "fsm.h"
#include "procedures/procedures.h"

namespace gnd {
    namespace detail {

        namespace {

            /// calib.input ids
            constexpr uint8_t kInputPadTemperature = 0;

            bool inDiagnostic() {
                return fsm::active() == fsm::StateId::kDiagnostics;
            }

            /// Map a runner refusal (null when accepted) to ok/refused
            void respondRunner(const char* why, CommandCode code, uint16_t id) {
                respond(why == nullptr ? ResponseStatus::kOk : ResponseStatus::kRefused, RefusalCode::kRunnerRefused, code, id, nullptr, 0);
            }

            /// Accept a calib.unity or calib.forget to run on a later pass, or refuse it now
            void deferRunner(CommandCode code, config::RecordId record, uint16_t id) {
                if (deferredPending()) {
                    refuse(code, id, RefusalCode::kBusy);
                    return;
                }

                if (calibration::runner::recordRefusal(record) != nullptr) {
                    refuse(code, id, RefusalCode::kRunnerRefused);
                    return;
                }

                deferRecordCommand(code, record);
                respond(ResponseStatus::kAccepted, RefusalCode::kBadParam, code, id, nullptr, 0);
            }

        } // namespace

        void handleCalibProcedures(uint16_t id) {
            uint8_t payload[1 + calibration::kProcedureCount] = {};

            payload[0] = calibration::kProcedureCount;

            for (uint8_t index = 0; index < calibration::kProcedureCount; index++) {
                payload[1 + index] = static_cast<uint8_t>(calibration::kProcedures[index]);
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kCalibProcedures, id, payload, sizeof(payload));
        }

        void handleCalibStart(const gnd::Frame& frame, uint16_t id) {
            if (!inDiagnostic()) {
                refuse(CommandCode::kCalibStart, id, RefusalCode::kStateNotPermitted);
                return;
            }

            if (frame.header.length < 1 || frame.payload[0] >= calibration::kProcedureCount) {
                refuse(CommandCode::kCalibStart, id, RefusalCode::kBadParam);
                return;
            }

            // A held record command would be refused once a procedure is running
            if (deferredPending()) {
                refuse(CommandCode::kCalibStart, id, RefusalCode::kBusy);
                return;
            }

            respondRunner(calibration::runner::start(static_cast<calibration::ProcedureId>(frame.payload[0])), CommandCode::kCalibStart, id);
        }

        void handleCalibFinish(uint16_t id) {
            if (!inDiagnostic()) {
                refuse(CommandCode::kCalibFinish, id, RefusalCode::kStateNotPermitted);
                return;
            }

            respondRunner(calibration::runner::finish(), CommandCode::kCalibFinish, id);
        }

        void handleCalibAbort(uint16_t id) {
            if (!inDiagnostic()) {
                refuse(CommandCode::kCalibAbort, id, RefusalCode::kStateNotPermitted);
                return;
            }

            respondRunner(calibration::runner::abort(), CommandCode::kCalibAbort, id);
        }

        void handleCalibUnity(const gnd::Frame& frame, uint16_t id) {
            if (!inDiagnostic()) {
                refuse(CommandCode::kCalibUnity, id, RefusalCode::kStateNotPermitted);
                return;
            }

            if (frame.header.length < 2) {
                refuse(CommandCode::kCalibUnity, id, RefusalCode::kBadParam);
                return;
            }

            // A record id of 0 means "all"
            const uint16_t record = get16(frame.payload);

            // The runner takes an unknown id and saves nothing new, so refuse it here
            if (record != 0 && calibration::nameOf(static_cast<config::RecordId>(record)) == nullptr) {
                refuse(CommandCode::kCalibUnity, id, RefusalCode::kBadParam);
                return;
            }

            deferRunner(CommandCode::kCalibUnity, static_cast<config::RecordId>(record), id);
        }

        void handleCalibForget(const gnd::Frame& frame, uint16_t id) {
            if (!inDiagnostic()) {
                refuse(CommandCode::kCalibForget, id, RefusalCode::kStateNotPermitted);
                return;
            }

            if (frame.header.length < 2) {
                refuse(CommandCode::kCalibForget, id, RefusalCode::kBadParam);
                return;
            }

            const config::RecordId record = static_cast<config::RecordId>(get16(frame.payload));

            if (calibration::nameOf(record) == nullptr) {
                refuse(CommandCode::kCalibForget, id, RefusalCode::kBadParam);
                return;
            }

            deferRunner(CommandCode::kCalibForget, record, id);
        }

        void packCalibProgress(uint8_t* out) {
            // State, progress, goal and residual
            const calibration::runner::Status status = calibration::runner::status();

            out[0] = static_cast<uint8_t>(status.state);
            put16(out + 1, status.progress);
            put16(out + 3, status.goal);

            const float residual = status.residual;
            memcpy(out + 5, &residual, sizeof(residual));
        }

        void handleCalibProgress(uint16_t id) {
            uint8_t payload[kCalibProgressBytes] = {};
            packCalibProgress(payload);

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kCalibProgress, id, payload, sizeof(payload));
        }

        void handleCalibInput(const gnd::Frame& frame, uint16_t id) {
            // Layout: u8 input id, then an f32 value to set it, or nothing to clear it
            const uint16_t length = frame.header.length;

            if ((length != 1 && length != 1 + sizeof(float)) || frame.payload[0] != kInputPadTemperature) {
                refuse(CommandCode::kCalibInput, id, RefusalCode::kBadParam);
                return;
            }

            if (length == 1) {
                calibration::procedures::clearPadTemperature();
            } else {
                float value = 0.0f;
                memcpy(&value, frame.payload + 1, sizeof(value));

                if (!calibration::procedures::enterPadTemperature(value)) {
                    refuse(CommandCode::kCalibInput, id, RefusalCode::kBadParam);
                    return;
                }
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kCalibInput, id, nullptr, 0);
        }

        void handleDiagEnter(uint16_t id) {
            // bench::enter() itself only moves the FSM from kPadCalibration, kArmed or kError
            const fsm::StateId active = fsm::active();

            if ((active != fsm::StateId::kPadCalibration && active != fsm::StateId::kArmed && active != fsm::StateId::kError) || !calibration::bench::enter()) {
                refuse(CommandCode::kDiagEnter, id, RefusalCode::kStateNotPermitted);
                return;
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kDiagEnter, id, nullptr, 0);
        }

    } // namespace detail
} // namespace gnd
