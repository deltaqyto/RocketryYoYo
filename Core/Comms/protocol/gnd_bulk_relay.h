/**
 * @file gnd_bulk_relay.h
 * @brief Ground board side of a bulk log session
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "gnd_frame.h"
#include "transfer.h"

class RadioLink;

namespace gnd {

    class RadioTransport;

    /// Receives log ranges from the flight board and turns it into BULK frames for the host
    class BulkRelay : private transfer::Sink {
    public:
        enum class Reason : uint8_t {
            kComplete = 0,
            kSilence = 1,
            kAborted = 2,
            kUnreadable = 3,
        };

        BulkRelay(RadioTransport& radio, RadioLink& link);

        /// Start a session for the range the flight board accepted, once the radio is idle
        void arm(uint16_t session, uint32_t offset, uint32_t end);

        /// End the running session. Does nothing without one
        void abort(Reason reason);

        /// True from arm() until the close frame has been written
        bool active() const;

        uint16_t session() const;

        /// Advance the session. With buffer_free, write the next host frame into buffer and return its length, or 0
        uint16_t update(const clock::Tick& tick, uint8_t* buffer, uint16_t capacity, bool buffer_free);

    private:
        enum class State : uint8_t {
            kIdle,
            kArmed,
            kReceiving,
            kClosing,
        };

        bool begin(uint8_t source, uint64_t size_bytes) override;
        bool busy() override;
        bool write(uint32_t block, const uint8_t* data, uint32_t length) override;
        void finish(bool complete) override;

        void close(Reason reason);

        RadioTransport& radio_;
        transfer::Receiver receiver_;

        uint8_t payload_[kMaxPayloadBytes] = {};

        /// Block still being passed to the host, held in the receiver's buffer
        const uint8_t* block_ = nullptr;
        uint32_t block_offset_ = 0;
        uint32_t block_length_ = 0;
        uint32_t block_sent_ = 0;

        uint32_t offset_ = 0;
        uint32_t end_ = 0;
        uint32_t delivered_ = 0; ///< End of the bytes passed to the host
        uint64_t deadline_ = 0;
        uint16_t session_ = 0;
        State state_ = State::kIdle;
        Reason reason_ = Reason::kComplete;
    };

} // namespace gnd
