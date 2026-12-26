/**
 * @file gnd_dispatch_log.cpp
 * @brief log.read command handler
 */
#include "gnd_dispatch_detail.h"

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

        } // namespace

        void handleLogRead(const gnd::Frame& frame, uint16_t id) {
            // u32 offset from the start of the log, u16 length
            if (frame.header.length < 6) {
                refuse(CommandCode::kLogRead, id, RefusalCode::kBadParam);
                return;
            }

            const uint32_t offset = get32(frame.payload);
            uint16_t length = get16(frame.payload + 4);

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

    } // namespace detail
} // namespace gnd
