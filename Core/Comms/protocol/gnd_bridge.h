/**
 * @file gnd_bridge.h
 * @brief Ground board role
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "gnd_bulk_relay.h"
#include "gnd_frame.h"

class Radio;
class RadioLink;

namespace gnd {

    class RadioTransport;
    class Transport;

    /// Frames are passed on whole and unchanged (except for ground commands and bulk sessions)
    class Bridge {
    public:
        Bridge(Transport& host, RadioTransport& radio, RadioLink& link, const Radio& device);

        /// Call every loop pass, after the radio transport's update()
        void update(const clock::Tick& tick);

    private:
        static constexpr uint16_t kFrameBytes = kHeaderBytes + kMaxPayloadBytes + kCrcBytes;

        void fromHost(uint16_t length);
        void answer(const Frame& frame);

        /// Start receiving when the flight board accepts the host's bulk.open
        void watchOpen(const Frame& frame);

        /// Queue a RESPONSE for the host
        void reply(const Frame& frame, const uint8_t* payload, uint16_t length);

        void refuse(const Frame& frame, RefusalCode refusal);

        Transport& host_;
        RadioTransport& radio_;
        const RadioLink& link_;
        const Radio& device_;
        BulkRelay relay_;

        /// The bulk.open last passed to the flight board, until it is answered
        uint16_t open_id_ = 0;
        uint16_t open_session_ = 0;
        bool open_pending_ = false;

        uint8_t up_[kFrameBytes] = {}; ///< Host to flight board
        uint16_t up_length_ = 0;
        uint8_t down_[kFrameBytes] = {}; ///< To the host
        uint16_t down_length_ = 0;
    };

} // namespace gnd
