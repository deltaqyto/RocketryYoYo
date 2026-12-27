/**
 * @file gnd_radio_exchange.cpp
 * @brief Radio transport frame exchange: fragmentation, retries, reassembly
 */
#include "gnd_radio.h"

#include <string.h>

#include "gnd_radio_detail.h"
#include "radio.h"

namespace gnd {

    using namespace radio_detail;

    namespace {

        /// Events carry their sender's own seq, so a matching seq alone does not make a frame the reply
        bool isReply(const uint8_t* frame, uint16_t length) {
            return length >= kHeaderBytes && (frame[1] == static_cast<uint8_t>(MessageType::kResponse) || frame[1] == static_cast<uint8_t>(MessageType::kHelloAck));
        }

    } // namespace

    bool RadioTransport::sendCurrentPart() {
        uint8_t packet[Radio::kMaxPayload];
        const uint16_t remaining = static_cast<uint16_t>(tx_frame_length_ - tx_part_ * kFragmentDataBytes);
        const uint8_t data_bytes = static_cast<uint8_t>(remaining < kFragmentDataBytes ? remaining : kFragmentDataBytes);

        // A response echoes the seq of the request it answers
        const uint8_t seq = tx_echo_request_seq_ ? echo_seq_ : nextSeq();

        // The reply echoes the seq of the request's first part
        if (tx_part_ == 0 && tx_kind_ == Kind::kReq) {
            tx_request_seq_ = seq;
        }

        if (tx_part_count_ == 1) {
            packet[0] = static_cast<uint8_t>((static_cast<uint8_t>(tx_kind_) << kKindShift) | seq);
            write16(packet + 1, tx_frame_id_);
            memcpy(packet + 3, tx_frame_, tx_frame_length_);
            return link_.sendReliable(packet, static_cast<uint8_t>(3 + tx_frame_length_));
        }

        packet[0] = static_cast<uint8_t>((static_cast<uint8_t>(tx_kind_) << kKindShift) | kFragmentFlag | seq);
        write16(packet + 1, tx_frame_id_);
        packet[3] = tx_part_;
        packet[4] = tx_part_count_;
        memcpy(packet + 5, tx_frame_ + tx_part_ * kFragmentDataBytes, data_bytes);
        return link_.sendReliable(packet, static_cast<uint8_t>(5 + data_bytes));
    }

    void RadioTransport::awaitResponse(const clock::Tick& tick) {
        drainIncoming();

        // A flag rather than rx_frame_ready_, which the data layer may already have cleared by taking the reply
        if (response_matched_) {
            dropTx();
            phase_ = Phase::kPairedIdle;
            return;
        }

        // Transmitting now would cut off a reply that is part way here
        if (tick.now_ticks < await_deadline_ || reassembling(tick.now_ticks)) {
            return;
        }

        if (tx_attempts_ < kMaxResends) {
            tx_attempts_++;
            tx_part_ = 0;
            tx_sent_ = false;
            phase_ = Phase::kTransmit;
            return;
        }

        // No echoed response: drop the frame and go back to listening so the data layer can re-handshake
        dropTx();
        phase_ = Phase::kPairedIdle;
        beginListening();
    }

    void RadioTransport::unpairIfSilent(const clock::Tick& tick) {
        // last_alive_ticks_ can be stamped later than this pass's tick, so compare before subtracting
        if (tick.now_ticks <= last_alive_ticks_ || tick.now_ticks - last_alive_ticks_ < kLinkLostTicks) {
            return;
        }

        dropTx();
        dropRx();

#if GROUND_BOARD
        radio_.setAddress(kBootstrapAddress);
        next_hello_deadline_ = tick.now_ticks;
        phase_ = Phase::kHelloWait;
#else
        unpairedListen();
#endif
    }

    bool RadioTransport::sendHeartbeat() {
        uint8_t packet[kHeartbeatBytes];
        packet[0] = static_cast<uint8_t>((static_cast<uint8_t>(Kind::kResp) << kKindShift) | nextSeq());
        write16(packet + 1, 0);
        return link_.sendReliable(packet, kHeartbeatBytes);
    }

    void RadioTransport::handleDatagram(const uint8_t* data, uint8_t length) {
        if (length < 3) {
            return;
        }

        const uint8_t kind = static_cast<uint8_t>((data[0] >> kKindShift) & kKindMask);
        const uint8_t seq = data[0] & kSeqMask;
        const bool fragmented = (data[0] & kFragmentFlag) != 0;

        if (kind == static_cast<uint8_t>(Kind::kHello) || kind == static_cast<uint8_t>(Kind::kHelloAck)) {
            handlePairingDatagram(data, length);
            return;
        }

        last_alive_ticks_ = clock::ticks64();

        const uint16_t id = read16(data + 1);
        const Kind link_kind = (kind == static_cast<uint8_t>(Kind::kReq)) ? Kind::kReq : Kind::kResp;

        if (!fragmented) {
            const uint16_t frame_length = static_cast<uint16_t>(length - 3);

            // Heartbeat
            if (frame_length == 0 || frame_length > sizeof(rx_frame_) || rx_frame_ready_) {
                return;
            }

            memcpy(rx_frame_, data + 3, frame_length);
            rx_frame_length_ = frame_length;
            rx_frame_ready_ = true;

            // Any part-received frame has just been overwritten
            rx_expect_part_ = 0;

            if (link_kind == Kind::kReq) {
                echo_seq_ = seq;
            } else if (phase_ == Phase::kAwaitResponse && seq == tx_request_seq_ && isReply(rx_frame_, rx_frame_length_)) {
                response_matched_ = true;
            }

            return;
        }

        if (length < 6) {
            return;
        }

        const uint8_t part = data[3];
        const uint8_t count = data[4];
        const uint16_t part_bytes = static_cast<uint16_t>(length - 5);

        // A single part is always sent whole, so a fragmented datagram claiming one part could never complete
        if (count < 2 || count > kMaxParts || part >= count || part_bytes > kFragmentDataBytes || rx_frame_ready_) {
            return;
        }

        if (part == 0) {
            rx_kind_ = link_kind;
            rx_id_ = id;
            rx_part_count_ = count;
            rx_expect_part_ = 1;
            rx_frame_length_ = part_bytes;
            rx_request_seq_ = seq;
            rx_part_deadline_ = clock::ticks64() + kReassemblyQuietTicks;
            memcpy(rx_frame_, data + 5, part_bytes);
            return;
        }

        if (rx_frame_length_ == 0 || rx_kind_ != link_kind || rx_id_ != id || rx_part_count_ != count || part != rx_expect_part_) {
            return;
        }

        if (rx_frame_length_ + part_bytes > sizeof(rx_frame_)) {
            rx_frame_length_ = 0;
            return;
        }

        memcpy(rx_frame_ + rx_frame_length_, data + 5, part_bytes);
        rx_frame_length_ += part_bytes;
        rx_expect_part_++;
        rx_part_deadline_ = clock::ticks64() + kReassemblyQuietTicks;

        if (part + 1 == count) {
            rx_frame_ready_ = true;
            rx_part_count_ = 0;
            rx_expect_part_ = 0;

            if (rx_kind_ == Kind::kReq) {
                echo_seq_ = rx_request_seq_;
            } else if (phase_ == Phase::kAwaitResponse && rx_request_seq_ == tx_request_seq_ && isReply(rx_frame_, rx_frame_length_)) {
                response_matched_ = true;
            }
        }
    }

    void RadioTransport::drainIncoming() {
        while (!rx_frame_ready_) {
            uint8_t packet[Radio::kMaxPayload];
            const uint8_t length = link_.receive(packet);

            if (length == 0) {
                return;
            }

            handleDatagram(packet, length);
        }
    }

    void RadioTransport::updateExchange(const clock::Tick& tick) {
        switch (phase_) {
            case Phase::kPairedIdle:
                beginListening();
                drainIncoming();
                unpairIfSilent(tick);

                if (phase_ != Phase::kPairedIdle) {
                    return;
                }

                // Transmitting now would make the peer's remaining parts fail
                if (reassembling(tick.now_ticks)) {
                    return;
                }

                if (tx_frame_length_ != 0) {
                    if (tick.now_ticks >= tx_holdoff_deadline_ && tick.now_ticks >= listen_deadline_) {
                        tx_part_ = 0;
                        tx_part_count_ = 0;
                        tx_sent_ = false;
                        phase_ = Phase::kTransmit;
                    }
                } else if (tick.now_ticks >= next_heartbeat_deadline_) {
                    heartbeat_sent_ = false;
                    phase_ = Phase::kHeartbeat;
                }
                break;

            case Phase::kTransmit:
                if (tx_frame_length_ == 0) {
                    phase_ = Phase::kPairedIdle;
                    beginListening();
                    return;
                }

                if (link_.direction() != RadioLink::Direction::kTransmit && !link_.beginTransmit()) {
                    return;
                }

                if (tx_part_count_ == 0) {
                    const uint16_t length = tx_frame_length_;
                    tx_part_count_ = (length <= kWholeDataBytes) ? 1 : static_cast<uint8_t>((length + kFragmentDataBytes - 1) / kFragmentDataBytes);
                    tx_part_ = 0;
                }

                if (!tx_sent_) {
                    if (!sendCurrentPart()) {
                        return;
                    }
                    tx_sent_ = true;
                    return;
                }

                // update() returns while the part is pending, so its outcome is settled here
                if (link_.outcome() != RadioLink::Outcome::kDelivered) {
                    // Usually both ends transmitting at once, so listen for a moment and repeat the whole frame
                    if (tx_attempts_ < kMaxResends) {
                        tx_attempts_++;
                        tx_sent_ = false;

                        const uint32_t seed = randomWord(uid_[0] ^ static_cast<uint32_t>(tick.now_ticks));
                        tx_holdoff_deadline_ = tick.now_ticks + kRetryHoldoffTicks + seed % kRetryJitterTicks;
                    } else {
                        if (!tx_echo_request_seq_) {
                            listen_deadline_ = tick.now_ticks + kListenGapTicks;
                        }

                        dropTx();
                    }

                    phase_ = Phase::kPairedIdle;
                    beginListening();
                    return;
                }

                // The radio acknowledgement proves the flight board is there
                last_alive_ticks_ = tick.now_ticks;
                tx_sent_ = false;

                if (tx_part_ + 1 < tx_part_count_) {
                    tx_part_++;
                } else if (tx_expects_reply_) {
                    await_deadline_ = tick.now_ticks + kResponseTimeoutTicks;
                    phase_ = Phase::kAwaitResponse;
                    beginListening();
                } else {
                    // Events and telemetry can be queued continuously, unlike responses
                    if (!tx_echo_request_seq_) {
                        listen_deadline_ = tick.now_ticks + kListenGapTicks;
                    }

                    dropTx();
                    phase_ = Phase::kPairedIdle;
                    beginListening();
                }
                break;

            case Phase::kAwaitResponse:
                awaitResponse(tick);
                break;

            case Phase::kHeartbeat:
                if (!heartbeat_sent_) {
                    if (link_.direction() != RadioLink::Direction::kTransmit && !link_.beginTransmit()) {
                        return;
                    }

                    heartbeat_sent_ = sendHeartbeat();
                    return;
                }

                // The acknowledgement settles by the next pass.
                if (link_.outcome() == RadioLink::Outcome::kDelivered) {
                    last_alive_ticks_ = tick.now_ticks;
                }

                {
                    const uint32_t seed = randomWord(uid_[0] ^ static_cast<uint32_t>(tick.now_ticks));
                    next_heartbeat_deadline_ = tick.now_ticks + kHeartbeatPeriodTicks + seed % kHeartbeatJitterTicks;
                }

                phase_ = Phase::kPairedIdle;
                beginListening();
                break;

            default:
                break;
        }
    }

} // namespace gnd
