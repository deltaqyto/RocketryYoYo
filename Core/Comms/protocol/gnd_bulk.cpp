/**
 * @file gnd_bulk.cpp
 * @brief Flight board side of a bulk log session
 */
#include "gnd_bulk.h"

#include <optional>

#include "crc32.h"
#include "flash.h"
#include "flash_map.h"
#include "gnd_dispatch_detail.h"
#include "gnd_radio.h"
#include "gnd_stream.h"
#include "hardware.h"
#include "logging.h"
#include "radio_link.h"
#include "transfer.h"

namespace {

    using CommandCode = gnd::CommandCode;
    using RefusalCode = gnd::RefusalCode;
    using ResponseStatus = gnd::ResponseStatus;

    using namespace gnd::detail;

    /// u16 session id, u32 offset, u32 end
    constexpr uint16_t kOpenBytes = 10;

    /// u32 offset, u32 end, u32 CRC of the page before the offset
    constexpr uint16_t kOpenedBytes = 12;

    // Outlasts a page program, so logging does not fail a read
    constexpr uint64_t kFlashWaitUs = 5000;

    // TODO: Tune this value
    // Silence that ends a session once the last block has been read
    constexpr uint32_t kDoneSilenceUs = 500000;

    /// A range of the log
    class LogSource : public transfer::Source {
    public:
        void set(uint32_t address, uint32_t length) {
            address_ = address;
            length_ = length;
            end_read_ = length == 0;
        }

        /// True once the end of the range has been read, or the range is empty
        bool endRead() const {
            return end_read_;
        }

        uint64_t sizeBytes() const override {
            return length_;
        }

        bool read(uint64_t offset, uint8_t* data, uint32_t length) override {
            const uint64_t deadline_us = clock::micros64() + kFlashWaitUs;

            while (hardware::flash().busy()) {
                if (clock::micros64() >= deadline_us) {
                    return false;
                }
            }

            if (!hardware::flash().read(address_ + static_cast<uint32_t>(offset), data, static_cast<uint16_t>(length))) {
                return false;
            }

            if (offset + length >= length_) {
                end_read_ = true;
            }

            return true;
        }

    private:
        uint32_t address_ = 0;
        uint32_t length_ = 0;
        bool end_read_ = false;
    };

    enum class State : uint8_t {
        kIdle,
        kArmed, ///< Accepted, and waiting for the response to leave
        kRunning,
    };

    LogSource g_source;
    transfer::Source* const g_sources[] = {&g_source};

    std::optional<transfer::Sender> g_sender;
    gnd::RadioTransport* g_radio = nullptr;

    State g_state = State::kIdle;
    uint64_t g_deadline = 0;
    uint32_t g_heard = 0; ///< Packets taken from the receiver

    uint64_t silenceDeadline(uint64_t now_ticks, uint32_t silence_us = gnd::bulk::kSilenceUs) {
        return now_ticks + static_cast<uint64_t>(silence_us) * clock::kTicksPerUs;
    }

} // namespace

namespace gnd {
    namespace bulk {

        void attach(RadioTransport& radio, RadioLink& link) {
            g_radio = &radio;
            g_sender.emplace(link, g_sources, 1);
        }

        void handleOpen(const gnd::Frame& frame, uint16_t id, bool over_radio) {
            if (frame.header.length < kOpenBytes) {
                refuse(CommandCode::kBulkSessionOpen, id, RefusalCode::kBadParam);
                return;
            }

            // USB reads the log with log.read
            if (!over_radio || g_radio == nullptr) {
                refuse(CommandCode::kBulkSessionOpen, id, RefusalCode::kNotSupported);
                return;
            }

            if (logging::store().wiping()) {
                refuse(CommandCode::kBulkSessionOpen, id, RefusalCode::kBusy);
                return;
            }

            const uint32_t total = logging::store().end() - flashmap::kLogBase;
            const uint32_t offset = get32(frame.payload + 2);
            uint32_t end = get32(frame.payload + 6);

            if (end == 0) {
                end = total;
            }

            if (end > total || offset > end || offset % Flash::kPageBytes != 0) {
                refuse(CommandCode::kBulkSessionOpen, id, RefusalCode::kBadParam);
                return;
            }

            // Lets the ground station check that what it already has is from this log
            uint32_t page_crc = 0;

            if (offset > 0) {
                uint8_t page[Flash::kPageBytes];

                if (hardware::flash().busy()) {
                    refuse(CommandCode::kBulkSessionOpen, id, RefusalCode::kBusy);
                    return;
                }

                if (!hardware::flash().read(flashmap::kLogBase + offset - Flash::kPageBytes, page, sizeof(page))) {
                    respond(ResponseStatus::kError, RefusalCode::kBadParam, CommandCode::kBulkSessionOpen, id, nullptr, 0);
                    return;
                }

                page_crc = crc::crc32(page, sizeof(page));
            }

            gnd::stream::stop();
            g_source.set(flashmap::kLogBase + offset, end - offset);
            g_state = State::kArmed;
            g_deadline = silenceDeadline(clock::ticks64());

            uint8_t detail[kOpenedBytes] = {};
            put32(detail, offset);
            put32(detail + 4, end);
            put32(detail + 8, page_crc);

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kBulkSessionOpen, id, detail, sizeof(detail));
        }

        void update(const clock::Tick& tick, bool response_sent) {
            switch (g_state) {
                case State::kIdle:
                    break;

                case State::kArmed:
                    if (tick.now_ticks >= g_deadline) {
                        g_state = State::kIdle;
                    } else if (response_sent && g_radio->pause()) {
                        g_sender->reset();
                        g_heard = 0;
                        g_deadline = silenceDeadline(tick.now_ticks);
                        g_state = State::kRunning;
                    }
                    break;

                case State::kRunning: {
                    g_sender->update(tick);

                    const transfer::Sender::Stats& stats = g_sender->stats();
                    const uint32_t heard = stats.hellos + stats.requests + stats.duplicates;

                    if (heard != g_heard) {
                        g_heard = heard;
                        g_deadline = silenceDeadline(tick.now_ticks, g_source.endRead() ? kDoneSilenceUs : kSilenceUs);
                    } else if (tick.now_ticks >= g_deadline) {
                        // A finished transfer also ends here, since the sender is not told of it
                        stop();
                    }
                    break;
                }
            }
        }

        void stop() {
            if (g_state == State::kRunning) {
                g_radio->resume();
            }

            g_state = State::kIdle;
        }

    } // namespace bulk
} // namespace gnd
