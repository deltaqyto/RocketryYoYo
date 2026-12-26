/**
 * @file gnd_dispatch_log.cpp
 * @brief log.read and log.wipe command handlers
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "flash.h"
#include "flash_map.h"
#include "hardware.h"
#include "logging.h"

namespace gnd {
    namespace detail {

        namespace {

            /// u32 offset, u32 bytes in the log
            constexpr uint16_t kReadHeaderBytes = 8;

            constexpr uint16_t kMaxReadBytes = 496;

            uint8_t g_read[kReadHeaderBytes + kMaxReadBytes] = {};

            /// Fixed confirm token for log.wipe
            constexpr char kWipeToken[] = "delete log";
            constexpr uint16_t kWipeTokenBytes = sizeof(kWipeToken) - 1;

            /// True from an accepted log.wipe until its completion EVENT
            bool g_wipe_pending = false;

        } // namespace

        void handleLogRead(const gnd::Frame& frame, uint16_t id) {
            // u32 offset from the start of the log, u16 length
            if (frame.header.length < 6) {
                refuse(CommandCode::kLogRead, id, RefusalCode::kBadParam);
                return;
            }

            const uint32_t offset = get32(frame.payload);
            uint16_t length = get16(frame.payload + 4);

            // The log is partly erased until the wipe is done
            if (logging::store().wiping()) {
                refuse(CommandCode::kLogRead, id, RefusalCode::kBusy);
                return;
            }

            // Pages still buffered in RAM are not part of the log yet
            const uint32_t total = logging::store().end() - flashmap::kLogBase;

            if (offset > total || length > kMaxReadBytes) {
                refuse(CommandCode::kLogRead, id, RefusalCode::kBadParam);
                return;
            }

            if (length > total - offset) {
                length = static_cast<uint16_t>(total - offset);
            }

            put32(g_read, offset);
            put32(g_read + 4, total);

            if (length > 0) {
                // A program or erase in progress ignores reads
                if (hardware::flash().busy()) {
                    refuse(CommandCode::kLogRead, id, RefusalCode::kBusy);
                    return;
                }

                if (!hardware::flash().read(flashmap::kLogBase + offset, g_read + kReadHeaderBytes, length)) {
                    respond(ResponseStatus::kError, RefusalCode::kBadParam, CommandCode::kLogRead, id, nullptr, 0);
                    return;
                }
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kLogRead, id, g_read, static_cast<uint16_t>(kReadHeaderBytes + length));
        }

        void handleLogWipe(const gnd::Frame& frame, uint16_t id) {
            // Layout: the confirm token bytes
            if (frame.header.length != kWipeTokenBytes || memcmp(frame.payload, kWipeToken, kWipeTokenBytes) != 0) {
                refuse(CommandCode::kLogWipe, id, RefusalCode::kBadToken);
                return;
            }

            // A redirected log is being read off the flash
            if (logging::store().wiping() || logging::store().redirected()) {
                refuse(CommandCode::kLogWipe, id, RefusalCode::kBusy);
                return;
            }

            if (!logging::wipe()) {
                respond(ResponseStatus::kError, RefusalCode::kBadParam, CommandCode::kLogWipe, id, nullptr, 0);
                return;
            }

            g_wipe_pending = true;
            respond(ResponseStatus::kAccepted, RefusalCode::kBadParam, CommandCode::kLogWipe, id, nullptr, 0);
        }

        void reportLogWipe() {
            if (!g_wipe_pending || logging::store().wiping()) {
                return;
            }

            g_wipe_pending = false;

            // Completion EVENT: u16 origin command code, u8 status
            uint8_t payload[3] = {};
            put16(payload, static_cast<uint16_t>(CommandCode::kLogWipe));
            payload[2] = static_cast<uint8_t>(ResponseStatus::kOk);

            // Id 0 is left to this event: the numbered event sequence starts at 1
            send(MessageType::kEvent, 0, static_cast<uint16_t>(EventCode::kDeferredComplete), payload, sizeof(payload));
        }

        void dropLogWipeReport() {
            g_wipe_pending = false;
        }

    } // namespace detail
} // namespace gnd
