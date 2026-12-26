/**
 * @file gnd_dispatch_events.cpp
 * @brief Unsolicited EVENT frames
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include <optional>

#include "fsm.h"
#include "hardware.h"
#include "pyro_control.h"

namespace gnd {
    namespace detail {

        namespace {

            /// Closest spacing of progress events within one runner state
            constexpr uint64_t kProgressSpacingTicks = clock::kTicksPerSecond / 5;

            std::optional<Cursor<fsm::EntryFeed>> g_entries;
            std::optional<Cursor<pyro_control::EventFeed>> g_pyro;

            uint32_t g_sent_faults = 0;

            uint8_t g_sent_progress[kCalibProgressBytes] = {};
            bool g_have_progress = false;
            uint64_t g_next_progress_ticks = 0;

            uint16_t g_event_id = 0;

            void put64(uint8_t* at, uint64_t value) {
                put32(at, static_cast<uint32_t>(value));
                put32(at + 4, static_cast<uint32_t>(value >> 32));
            }

            /// A frame the transport has no room for stays pending, so it counts as sent
            void sendEvent(EventCode code, const uint8_t* payload, uint16_t length) {
                g_event_id++;
                send(MessageType::kEvent, g_event_id, static_cast<uint16_t>(code), payload, length);
            }

        } // namespace

        void restartEvents() {
            // History is left out: a new cursor starts at the newest item
            g_entries.emplace(fsm::entries());
            g_pyro.emplace(pyro_control::events());

            g_sent_faults = 0;
            g_have_progress = false;
            g_next_progress_ticks = 0;
        }

        void emitEvent(const clock::Tick& tick) {
            if (!g_entries.has_value() || !g_pyro.has_value()) {
                return;
            }

            fsm::Entry entry = {};

            if (g_entries->next(entry)) {
                // u64 time, u8 state, u8 previous, u8 cause, u8 code
                uint8_t payload[12] = {};
                put64(payload, entry.time_ticks);
                payload[8] = static_cast<uint8_t>(entry.state);
                payload[9] = static_cast<uint8_t>(entry.previous);
                payload[10] = static_cast<uint8_t>(entry.cause);
                payload[11] = entry.code;
                sendEvent(EventCode::kFsmTransition, payload, sizeof(payload));
                return;
            }

            pyro_control::Event event = {};

            if (g_pyro->next(event)) {
                // u64 time, u8 type, u8 charge
                uint8_t payload[10] = {};
                put64(payload, event.time_ticks);
                payload[8] = static_cast<uint8_t>(event.type);
                payload[9] = static_cast<uint8_t>(event.charge);
                sendEvent(EventCode::kPyroEvent, payload, sizeof(payload));
                return;
            }

            const uint32_t faults = hardware::faults();

            if (faults != g_sent_faults) {
                uint8_t payload[4] = {};
                put32(payload, faults);
                g_sent_faults = faults;
                sendEvent(EventCode::kFaultChanged, payload, sizeof(payload));
                return;
            }

            uint8_t progress[kCalibProgressBytes] = {};
            packCalibProgress(progress);

            if (g_have_progress && memcmp(progress, g_sent_progress, sizeof(progress)) == 0) {
                return;
            }

            // A change of runner state (first byte) is sent at once
            if (g_have_progress && progress[0] == g_sent_progress[0] && tick.now_ticks < g_next_progress_ticks) {
                return;
            }

            memcpy(g_sent_progress, progress, sizeof(progress));
            g_have_progress = true;
            g_next_progress_ticks = tick.now_ticks + kProgressSpacingTicks;
            sendEvent(EventCode::kCalibProgress, progress, sizeof(progress));
        }

    } // namespace detail
} // namespace gnd
