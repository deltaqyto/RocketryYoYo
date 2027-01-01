/**
 * @file gnd_dispatch_config.cpp
 * @brief config.* command handlers
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "calibration_runner.h"
#include "calibration_set.h"
#include "config_access.h"
#include "config_types.h"
#include "fsm.h"

namespace gnd {
    namespace detail {

        namespace {

            /// Scratch for building responses
            uint8_t g_detail[gnd::kMaxPayloadBytes] = {};

        } // namespace

        void handleConfigGet(const gnd::Frame& frame, uint16_t id) {
            if (frame.header.length < 2) {
                refuse(CommandCode::kConfigGet, id, RefusalCode::kBadParam);
                return;
            }

            config::RecordInfo info = {};

            if (!config::get(static_cast<config::RecordId>(get16(frame.payload)), info) || info.data == nullptr) {
                refuse(CommandCode::kConfigGet, id, RefusalCode::kBadParam);
                return;
            }

            // Record identity and bytes: u16 id, u8 version, u8 source, u16 len, u32 crc, bytes. Bytes ride in the response up to the payload limit
            uint16_t length = 0;

            put16(g_detail + length, info.id);
            length += 2;
            g_detail[length++] = info.version;
            g_detail[length++] = static_cast<uint8_t>(info.source);
            put16(g_detail + length, info.bytes);
            length += 2;
            put32(g_detail + length, info.crc);
            length += 4;

            // The response's status byte takes one byte of the payload
            if (info.bytes > sizeof(g_detail) - 1 - length) {
                refuse(CommandCode::kConfigGet, id, RefusalCode::kBadParam);
                return;
            }

            memcpy(g_detail + length, info.data, info.bytes);
            length += info.bytes;

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kConfigGet, id, g_detail, length);
        }

        void handleConfigSet(const gnd::Frame& frame, uint16_t id) {
            // Layout: u16 record id, u8 version, u8 source, u16 byte count, then the bytes
            constexpr uint16_t kSetHeaderBytes = 6;

            if (fsm::active() != fsm::StateId::kDiagnostics) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kStateNotPermitted);
                return;
            }

            // A running procedure saves over the same records when it completes
            if (deferredPending() || calibration::runner::status().state == calibration::runner::State::kRunning) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kBusy);
                return;
            }

            if (frame.header.length < kSetHeaderBytes) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kBadParam);
                return;
            }

            const uint16_t bytes = get16(frame.payload + 4);

            if (bytes > gnd::kMaxPayloadBytes - kSetHeaderBytes || frame.header.length != kSetHeaderBytes + bytes) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kBadParam);
                return;
            }

            const config::Source source = static_cast<config::Source>(frame.payload[3]);

            // Only measured or unity figures are settable from the ground
            // This is technically a redundant gate, since the calibration code checks again
            if (source != config::Source::kMeasured && source != config::Source::kUnity) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kBadParam);
                return;
            }

            const config::RecordId record = static_cast<config::RecordId>(get16(frame.payload));

            // Records measured on every power-up are never supplied
            if (calibration::perBoot(record)) {
                refuse(CommandCode::kConfigSet, id, RefusalCode::kBadParam);
                return;
            }

            deferConfigSet(record, frame.payload[2], source, frame.payload + kSetHeaderBytes, bytes);

            // Accepted now, saved on a later update() pass, completion EVENT after.
            respond(ResponseStatus::kAccepted, RefusalCode::kBadParam, CommandCode::kConfigSet, id, nullptr, 0);
        }

    } // namespace detail
} // namespace gnd
