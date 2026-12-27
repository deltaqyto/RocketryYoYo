/**
 * @file gnd_radio.cpp
 * @brief Ground link transport over the nRF24 radio: queueing, hand-up, update dispatch
 */
#include "gnd_radio.h"

#include <string.h>

#include "gnd_radio_detail.h"
#include "radio.h"

namespace gnd {

    using namespace radio_detail;

    RadioTransport::RadioTransport(RadioLink& link, Radio& radio)
        : link_(link),
          radio_(radio) {
        readBoardUid(uid_);

        radio_.setAddress(kBootstrapAddress);

#if GROUND_BOARD
        phase_ = Phase::kHelloWait;
        next_hello_deadline_ = 0;
#else
        phase_ = Phase::kUnpairedListen;
#endif
    }

    void RadioTransport::setUid(uint32_t word0, uint32_t word1, uint32_t word2) {
        uid_[0] = word0;
        uid_[1] = word1;
        uid_[2] = word2;
    }

    uint8_t RadioTransport::nextSeq() {
        const uint8_t seq = seq_;
        seq_ = static_cast<uint8_t>((seq_ + 1) & kSeqMask);
        return seq;
    }

    bool RadioTransport::push(const uint8_t* data, uint16_t length) {
        // Frames are dropped while unpaired: there is no pair address to send them on
        if (!isPaired() || paused_ || tx_frame_length_ != 0 || length == 0 || length > sizeof(tx_frame_)) {
            return false;
        }

        // Whole frames only
        if (length < kHeaderBytes || data[0] != kMagic) {
            return false;
        }

        const uint8_t type = data[1];
        const bool expects_reply = (type == static_cast<uint8_t>(MessageType::kHello)) || (type == static_cast<uint8_t>(MessageType::kRequest));
        const bool echo_request_seq = (type == static_cast<uint8_t>(MessageType::kHelloAck)) || (type == static_cast<uint8_t>(MessageType::kResponse));

        memcpy(tx_frame_, data, length);
        tx_frame_length_ = length;
        tx_frame_id_ = read16(data + 2);
        tx_kind_ = expects_reply ? Kind::kReq : Kind::kResp;
        tx_expects_reply_ = expects_reply;
        tx_echo_request_seq_ = echo_request_seq;
        tx_part_ = 0;
        tx_part_count_ = 0;
        tx_attempts_ = 0;
        tx_sent_ = false;
        tx_holdoff_deadline_ = 0;

        return true;
    }

    bool RadioTransport::hasRoom() const {
        return isPaired() && !paused_ && tx_frame_length_ == 0;
    }

    bool RadioTransport::pause() {
        if (!isPaired() || tx_frame_length_ != 0 || link_.outcome() == RadioLink::Outcome::kPending) {
            return false;
        }

        dropRx();
        phase_ = Phase::kPairedIdle;
        paused_ = true;

        return true;
    }

    void RadioTransport::resume() {
        if (!paused_) {
            return;
        }

        paused_ = false;
        dropRx();

        // The peer was not listened for while paused, so the silence timer starts again
        last_alive_ticks_ = clock::ticks64();
        next_heartbeat_deadline_ = last_alive_ticks_;
        beginListening();
    }

    uint16_t RadioTransport::receive(uint8_t* buffer, uint16_t capacity) {
        if (!rx_frame_ready_) {
            return 0;
        }

        if (rx_frame_length_ > capacity) {
            rx_frame_ready_ = false;
            rx_frame_length_ = 0;
            return capacity;
        }

        memcpy(buffer, rx_frame_, rx_frame_length_);
        const uint16_t length = rx_frame_length_;
        rx_frame_ready_ = false;
        rx_frame_length_ = 0;
        return length;
    }

    void RadioTransport::beginListening() {
        if (link_.direction() != RadioLink::Direction::kReceive) {
            link_.beginReceive();
        }
    }

    bool RadioTransport::isPaired() const {
        return phase_ == Phase::kPairedIdle || phase_ == Phase::kTransmit || phase_ == Phase::kAwaitResponse || phase_ == Phase::kHeartbeat;
    }

    void RadioTransport::dropTx() {
        tx_frame_length_ = 0;
        tx_part_ = 0;
        tx_part_count_ = 0;
        tx_attempts_ = 0;
        tx_sent_ = false;
        response_matched_ = false;
        tx_expects_reply_ = false;
        tx_echo_request_seq_ = false;
    }

    void RadioTransport::dropRx() {
        rx_frame_ready_ = false;
        rx_frame_length_ = 0;
        rx_expect_part_ = 0;
        rx_part_count_ = 0;
    }

    bool RadioTransport::reassembling(uint64_t now_ticks) const {
        return rx_expect_part_ != 0 && now_ticks < rx_part_deadline_;
    }

    void RadioTransport::suspend() {
        if (suspended_) {
            return;
        }

        paused_ = false;
        dropTx();
        dropRx();
        radio_.flushTransmit();

        // A radio that is not listening will not ack
        link_.beginTransmit();
        radio_.setAddress(kBootstrapAddress);

#if GROUND_BOARD
        phase_ = Phase::kHelloWait;
        next_hello_deadline_ = 0;
#else
        phase_ = Phase::kUnpairedListen;
#endif

        suspended_ = true;
    }

    void RadioTransport::update(const clock::Tick& tick) {
        suspended_ = false;

        // A packet settling in RadioLink owns the link this pass, and a paused transport has lent it out
        if (paused_ || link_.outcome() == RadioLink::Outcome::kPending) {
            return;
        }

        switch (phase_) {
            case Phase::kPairedIdle:
            case Phase::kTransmit:
            case Phase::kAwaitResponse:
            case Phase::kHeartbeat:
                updateExchange(tick);
                break;

            default:
                updatePairing(tick);
                break;
        }
    }

} // namespace gnd
