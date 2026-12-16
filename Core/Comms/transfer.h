/**
 * @file transfer.h
 * @brief Bulk transfer over the radio link
 */
#pragma once

#include <stdint.h>

#include "clock.h"

class RadioLink;

namespace transfer {

    inline constexpr uint8_t kProtocolVersion = 1;

    /// Block size
    inline constexpr uint32_t kBlockBytes = 4096;

    /// Data bytes per chunk
    inline constexpr uint32_t kChunkBytes = 30;

    inline constexpr uint32_t kChunksPerBlock = (kBlockBytes + kChunkBytes - 1) / kChunkBytes;

    inline constexpr uint32_t kBitmapBytes = (kChunksPerBlock + 7) / 8;

    /// Data to send. Called from Sender::update() only
    class Source {
    public:
        virtual uint64_t sizeBytes() const = 0;

        /// Blocking. Range never exceeds sizeBytes(). Return false on a read failure
        virtual bool read(uint64_t offset, uint8_t* data, uint32_t length) = 0;

    protected:
        ~Source() = default;
    };

    /// Where received data goes. Called from Receiver::update() only
    class Sink {
    public:
        /// Called before the first block; returning false refuses the transfer
        virtual bool begin(uint8_t source, uint64_t size_bytes) = 0;

        /// True while the last write is still being stored. The data handed to write() stays valid until this is false
        virtual bool busy() = 0;

        /// Blocks arrive in order; length is kBlockBytes except for a short final block. Returning false fails the transfer
        virtual bool write(uint32_t block, const uint8_t* data, uint32_t length) = 0;

        /// Once per begin(). complete is false for a transfer that stopped short
        virtual void finish(bool complete) = 0;

    protected:
        ~Sink() = default;
    };

    /// Answers requests from a Receiver; listens for requests except while answering one
    class Sender {
    public:
        struct Config {
            uint32_t gap_us = 0; ///< Between chunks
            uint32_t guard_us = 1000; ///< From turning to transmit until the first chunk

            // Test hooks, off at 0
            uint16_t drop_chunk_permille = 0;
            uint16_t drop_end_permille = 0;
        };

        struct Stats {
            uint64_t bytes_sent;
            uint32_t hellos;
            uint32_t requests;
            uint32_t duplicates; ///< Requests repeating the last one served; counted but not served
            uint32_t blocks_read;
            uint32_t read_failures;
            uint32_t chunks_sent;
            uint32_t chunks_dropped; ///< By the test hook
            uint32_t infos_failed;
            uint32_t ends_sent;
            uint32_t ends_failed;
            uint32_t ends_dropped; ///< By the test hook
        };

        enum class State : uint8_t {
            kStarting,
            kListening,
            kReplying,
            kStreaming,
            kEnding,
            kSettling,
        };

        /// sources must outlive the sender. A source's id is its index
        Sender(RadioLink& link, Source* const* sources, uint8_t count);

        /// Call every pass after RadioLink::update()
        void update(const clock::Tick& tick);

        /// Returns to listening, clearing the block cache and stats
        void reset();

        void setConfig(const Config& config);
        const Config& config() const;

        const Stats& stats() const;
        State state() const;

    private:
        void handle(const uint8_t* packet, uint8_t length, const clock::Tick& tick);
        void handleHello(const uint8_t* packet, uint8_t length);
        void handleRequest(const uint8_t* packet, uint8_t length, const clock::Tick& tick);

        /// False if the source could not be read
        bool load(uint8_t source, uint32_t block);

        void stream(const clock::Tick& tick);

        /// Queue BLOCK_END behind the chunks
        void end(uint8_t flags);

        /// True once the reply has an outcome
        bool reply(uint8_t length, uint32_t& failed);

        RadioLink& link_;
        Source* const* sources_;

        uint8_t buffer_[kBlockBytes] = {};
        uint8_t wanted_[kBitmapBytes] = {};
        uint8_t packet_[32] = {};

        Config config_ = {};
        Stats stats_ = {};

        uint64_t next_send_ticks_ = 0;
        uint32_t prng_;

        uint32_t cached_block_ = 0;
        uint32_t cached_length_ = 0;
        uint32_t cached_crc_ = 0;

        uint32_t block_ = 0;
        uint8_t chunk_count_ = 0;
        uint8_t next_chunk_ = 0;
        uint8_t packet_length_ = 0;

        uint8_t count_;
        uint8_t cached_source_ = 0;
        uint8_t last_seq_ = 0;

        State state_ = State::kStarting;
        bool cache_valid_ = false;
        bool cached_blank_ = false;
        bool last_seq_valid_ = false;
        bool sent_ = false;

        /// Set once the chunk at next_chunk_ has passed the drop test hook
        bool rolled_ = false;
    };

    /// Transfers one source from a Sender to a Sink, owning all timers and retries
    class Receiver {
    public:
        struct Config {
            uint32_t timeout_us = 50000; ///< Resend the request after this long of silence
            uint32_t abandon_us = 10000000; ///< The transfer fails if there is no progress for this long

            /// Test hook, off at 0; share of INFO and BLOCK_END packets to ignore on arrival
            uint16_t ignore_permille = 0;
        };

        struct Stats {
            uint64_t bytes;
            uint64_t started_ticks;
            uint64_t finished_ticks; ///< 0 while running
            uint32_t blocks;
            uint32_t blank_blocks;
            uint32_t chunks_received;
            uint32_t chunks_duplicate;
            uint32_t chunks_stray; ///< For another block, or malformed
            uint32_t requests;
            uint32_t re_requests; ///< Any request past the first one for a block
            uint32_t request_failures; ///< HELLO or REQUEST not delivered
            uint32_t timeouts;
            uint32_t crc_failures;
            uint32_t ignored; ///< By the test hook
        };

        enum class State : uint8_t {
            kIdle,
            kHello,
            kAwaitInfo,
            kRequest,
            kAwaitBlock,
            kStoring,
            kComplete,
            kFailed,
        };

        enum class Failure : uint8_t {
            kNone,
            kStopped,
            kAbandoned, ///< No progress within Config::abandon_us
            kVersion,
            kNoSource,
            kTooLarge, ///< Past a 32 bit block index
            kRefused, ///< By Sink::begin()
            kUnreadable, ///< The sender could not read a block
            kSinkWrite,
        };

        Receiver(RadioLink& link, Sink& sink);

        /// Returns false while a transfer is already running
        bool start(uint8_t source);

        /// Fail a running transfer as kStopped
        void stop();

        /// Call every pass after RadioLink::update()
        void update(const clock::Tick& tick);

        /// True from start() until complete or failed
        bool active() const;

        void setConfig(const Config& config);
        const Config& config() const;

        const Stats& stats() const;
        State state() const;
        Failure failure() const;

        uint8_t source() const;
        uint64_t sizeBytes() const;
        uint32_t blockCount() const;

    private:
        void handle(const uint8_t* packet, uint8_t length, const clock::Tick& tick);
        void handleInfo(const uint8_t* packet, uint8_t length, const clock::Tick& tick);
        void handleChunk(const uint8_t* packet, uint8_t length, const clock::Tick& tick);
        void handleEnd(const uint8_t* packet, uint8_t length, const clock::Tick& tick);

        void hello();

        void startBlock();

        /// Ask for every chunk not yet received
        void requestMissing();

        void request(const uint8_t* wanted);

        /// True once the packet is delivered and the link is receiving
        bool deliver(const clock::Tick& tick);

        void complete(const clock::Tick& tick);
        void fail(Failure failure);

        bool missing() const;

        RadioLink& link_;
        Sink& sink_;

        uint8_t buffer_[kBlockBytes] = {};
        uint8_t received_[kBitmapBytes] = {};
        uint8_t packet_[32] = {};

        Config config_ = {};
        Stats stats_ = {};

        uint64_t size_ = 0;
        uint64_t deadline_ticks_ = 0;
        uint64_t progress_ticks_ = 0;
        uint32_t prng_;

        uint32_t block_count_ = 0;
        uint32_t block_ = 0;
        uint32_t block_length_ = 0;
        uint8_t chunk_count_ = 0;
        uint8_t packet_length_ = 0;
        uint8_t source_ = 0;
        uint8_t seq_ = 0;

        State state_ = State::kIdle;
        Failure failure_ = Failure::kNone;
        bool sink_open_ = false;
        bool first_request_ = false;
        bool sent_ = false;
    };

} // namespace transfer
