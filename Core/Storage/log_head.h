/**
 * @file log_head.h
 * @brief Logging unit manager
 */
#pragma once

#include <stdint.h>
#include <string.h>

#include "clock.h"
#include "log_records.h"
#include "log_store.h"

/*
 * Ids form one sequence across every logger, so a gap in it is a packet lost on the way to the flash.
 * Backfill is given a block of ids ahead of every live packet, and fills it whenever the live loggers leave room.
 * Records therefore reach the flash out of order, and are sorted by id to recover it.
 */

namespace flightlog {

    /// Largest packet a logger can emit
    inline constexpr uint16_t kMaxPacketBytes = 64;

    /// One packet on its way to the head
    struct Packet {
        Record type;
        uint16_t length;
        uint64_t time_ticks;
        uint32_t missed; ///< Packets lost since this logger's previous one
        uint8_t payload[kMaxPacketBytes];

        template <typename Payload>
        void set(const Payload& payload_in, uint64_t time) {
            static_assert(sizeof(Payload) <= kMaxPacketBytes, "Packet is larger than kMaxPacketBytes");

            type = Payload::kType;
            length = sizeof(Payload);
            time_ticks = time;
            memcpy(payload, &payload_in, sizeof(Payload));
        }
    };

    /// Something the head gives turns to
    class Logger {
    public:
        enum class Result : uint8_t {
            kSkipped, ///< Nothing to emit
            kEmitted,
            kMore, ///< Emitted, and has more waiting
        };

        enum class Start : uint8_t {
            kNewest, ///< Only what arrives after begin()
            kOldest, ///< Everything still held
        };

        /// Called once, before the first turn
        virtual void begin(Start start) = 0;

        /// Fill out with one packet, or skip
        virtual Result emit(Packet& out) = 0;

    protected:
        ~Logger() = default;
    };

    class Head {
    public:
        static constexpr uint8_t kMaxLoggers = 32;

        /// Backfill only runs while more than backfill_free_pages are free
        Head(Store& store, uint16_t backfill_free_pages);

        /// Register a live logger, begun from its newest at once if logging has started. False once kMaxLoggers are registered
        bool add(Logger& logger);

        /// Begin logger from its oldest and reserve count ids for it ahead of every live packet still to come. False once kMaxLoggers are registered
        bool backfill(Logger& logger, uint32_t count);

        /// Begin every live logger from its newest and start handing out turns. Does nothing if started
        void start();

        /// Stop handing out turns. The store still writes out what it holds
        void stop();

        bool started() const;

        /// Step the store, then hand out turns until deadline_ticks. Call once per loop
        void update(const clock::Tick& tick, uint64_t deadline_ticks);

        /// Packets overwritten in a feed before their logger reached them
        uint32_t missed() const;

    private:
        struct Slot {
            Logger* logger;
            uint32_t next_id; ///< Backfill only
            uint32_t end_id; ///< Backfill only
            bool backfill;
        };

        /// Give one logger a turn and append what it emits
        Logger::Result turn(Slot& slot);

        /// The store can take a turn's packet. Backfill keeps backfill_free_pages in hand for the live loggers
        bool room(bool backfill) const;

        Slot slots_[kMaxLoggers] = {};
        uint8_t count_ = 0;

        Packet packet_ = {};

        Store& store_;

        /// Next live id
        uint32_t next_id_ = 0;

        uint32_t missed_ = 0;
        uint16_t backfill_free_pages_;

        /// Slot the next pass starts its turns from
        uint8_t first_ = 0;
        bool started_ = false;
    };

} // namespace flightlog
