/**
 * @file gnd_dispatch_deferred.cpp
 * @brief Slot for deferred commands
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "calibration_runner.h"
#include "calibration_set.h"
#include "config_access.h"

namespace gnd {
    namespace detail {

        namespace {

            struct Deferred {
                bool pending = false;
                CommandCode code = CommandCode::kConfigSet;
                config::RecordId record = config::RecordId::kAccel;

                // config.set only
                uint8_t version = 0;
                config::Source source = config::Source::kMeasured;
                uint16_t bytes = 0;
                uint8_t data[gnd::kMaxPayloadBytes] = {};
            };

            Deferred g_deferred = {};

            /// Do the held command's write. False if it was refused or the flash save failed
            bool run(uint32_t& sequence) {
                if (g_deferred.code == CommandCode::kConfigSet) {
                    return config::setStaged(g_deferred.record, g_deferred.version, g_deferred.source, g_deferred.data, g_deferred.bytes, sequence);
                }

                const char* why = nullptr;

                if (g_deferred.code == CommandCode::kCalibForget) {
                    why = calibration::runner::forget(g_deferred.record);
                } else if (static_cast<uint16_t>(g_deferred.record) == 0) {
                    why = calibration::runner::unityAll();
                } else {
                    why = calibration::runner::unity(g_deferred.record);
                }

                sequence = calibration::store().sequence();

                // A failed save is reported in the status, not in the return value
                return why == nullptr && calibration::runner::status().state != calibration::runner::State::kFailed;
            }

        } // namespace

        bool deferredPending() {
            return g_deferred.pending;
        }

        void deferConfigSet(config::RecordId record, uint8_t version, config::Source source, const uint8_t* data, uint16_t bytes) {
            g_deferred.pending = true;
            g_deferred.code = CommandCode::kConfigSet;
            g_deferred.record = record;
            g_deferred.version = version;
            g_deferred.source = source;
            g_deferred.bytes = bytes;
            memcpy(g_deferred.data, data, bytes);
        }

        void deferRecordCommand(CommandCode code, config::RecordId record) {
            g_deferred.pending = true;
            g_deferred.code = code;
            g_deferred.record = record;
        }

        void flushDeferred() {
            if (!g_deferred.pending) {
                return;
            }

            g_deferred.pending = false;

            uint32_t sequence = 0;
            const bool saved = run(sequence);

            // Completion EVENT: u16 origin command code, u8 status, then either the new image sequence (ok) or a refusal code
            uint8_t payload[7] = {};
            uint16_t length = 0;

            put16(payload + length, static_cast<uint16_t>(g_deferred.code));
            length += 2;
            payload[length++] = saved ? static_cast<uint8_t>(ResponseStatus::kOk) : static_cast<uint8_t>(ResponseStatus::kRefused);

            if (saved) {
                put32(payload + length, sequence);
                length += 4;
            } else {
                const RefusalCode refusal = g_deferred.code == CommandCode::kConfigSet ? RefusalCode::kBadParam : RefusalCode::kRunnerRefused;
                put16(payload + length, static_cast<uint16_t>(refusal));
                length += 2;
            }

            // Id 0 is left to this event: the numbered event sequence starts at 1
            send(MessageType::kEvent, 0, static_cast<uint16_t>(EventCode::kDeferredComplete), payload, length);
        }

        void dropDeferred() {
            g_deferred.pending = false;
        }

    } // namespace detail
} // namespace gnd
