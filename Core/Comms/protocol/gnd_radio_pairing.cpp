/**
 * @file gnd_radio_pairing.cpp
 * @brief Radio transport pairing: HELLO/HELLO_ACK for bootstrap, derived pair address
 */
#include "gnd_radio.h"

#include "gnd_radio_detail.h"
#include "radio.h"

namespace gnd {

    using namespace radio_detail;

    bool RadioTransport::sendHello() {
        uint8_t packet[Radio::kMaxPayload];
        packet[0] = static_cast<uint8_t>((static_cast<uint8_t>(Kind::kHello) << kKindShift) | nextSeq());
        write16(packet + 1, 0);
        write32(packet + 3, uid_[0]);
        write32(packet + 7, uid_[1]);
        write32(packet + 11, uid_[2]);
        packet[15] = static_cast<uint8_t>(Role::kGroundBoardAdmin);

        if (link_.direction() != RadioLink::Direction::kTransmit && !link_.beginTransmit()) {
            return false;
        }

        return link_.stream(packet, kHelloBytes);
    }

    bool RadioTransport::sendHelloAck() {
        uint8_t packet[Radio::kMaxPayload];
        packet[0] = static_cast<uint8_t>((static_cast<uint8_t>(Kind::kHelloAck) << kKindShift) | hello_seq_);
        write16(packet + 1, 0);
        write32(packet + 3, uid_[0]);
        write32(packet + 7, uid_[1]);
        write32(packet + 11, uid_[2]);

        if (link_.direction() != RadioLink::Direction::kTransmit && !link_.beginTransmit()) {
            return false;
        }

        return link_.sendReliable(packet, kHelloAckBytes);
    }

    void RadioTransport::pairWith(const uint32_t (&peer)[3]) {
        uint8_t address[5] = {};
        deriveAddress(uid_, peer, address);
        radio_.setAddress(address);
    }

    void RadioTransport::unpairedListen() {
        radio_.setAddress(kBootstrapAddress);
        have_ack_ = false;
        phase_ = Phase::kUnpairedListen;
        beginListening();
    }

    void RadioTransport::handlePairingDatagram(const uint8_t* data, uint8_t length) {
        const uint8_t kind = static_cast<uint8_t>((data[0] >> kKindShift) & kKindMask);

        if (kind == static_cast<uint8_t>(Kind::kHello)) {
            if (length != kHelloBytes || data[15] != static_cast<uint8_t>(Role::kGroundBoardAdmin)) {
                return;
            }

            const uint32_t peer[3] = {read32(data + 3), read32(data + 7), read32(data + 11)};

#if GROUND_BOARD
            // Another ground board with a lower uid owns the channel, back off
            if (uidLess(peer, uid_)) {
                const uint32_t seed = randomWord(uid_[0] ^ peer[0]);
                const uint64_t span = kGroundBackoffMaxTicks - kGroundBackoffMinTicks;
                backoff_deadline_ = clock::ticks64() + kGroundBackoffMinTicks + seed % span;
                phase_ = Phase::kGroundBackoff;
            }
#else
            if (phase_ == Phase::kUnpairedListen) {
                for (uint8_t i = 0; i < 3; i++) {
                    peer_uid_[i] = peer[i];
                }
                hello_seq_ = data[0] & kSeqMask;

                const uint32_t seed = randomWord(uid_[0] ^ peer[0]);
                const uint64_t span = kAckSlotMaxTicks - kAckSlotMinTicks;
                ack_slot_deadline_ = clock::ticks64() + kAckSlotMinTicks + seed % span;
                phase_ = Phase::kAckWait;
            }
#endif
            return;
        }

#if GROUND_BOARD
        if (kind == static_cast<uint8_t>(Kind::kHelloAck)) {
            if (length != kHelloAckBytes || phase_ != Phase::kAckCollect) {
                return;
            }

            const uint32_t peer[3] = {read32(data + 3), read32(data + 7), read32(data + 11)};

            if (!have_ack_ || uidLess(peer, best_flight_uid_)) {
                for (uint8_t i = 0; i < 3; i++) {
                    best_flight_uid_[i] = peer[i];
                }
                have_ack_ = true;
            }
        }
#endif
    }

    void RadioTransport::updatePairing(const clock::Tick& tick) {
        switch (phase_) {
            case Phase::kUnpairedListen:
                beginListening();
                drainIncoming();
                break;

            case Phase::kHelloWait:
                if (tick.now_ticks < next_hello_deadline_) {
                    beginListening();
                    drainIncoming();
                    return;
                }

                if (!sendHello()) {
                    return;
                }

                have_ack_ = false;
                ack_collect_deadline_ = tick.now_ticks + kAckCollectTicks;
                phase_ = Phase::kAckCollect;
                break;

            case Phase::kAckCollect:
                // HELLO is streamed, so wait for it to leave before listening for ACKs
                if (!link_.idle()) {
                    return;
                }

                beginListening();
                drainIncoming();

                if (phase_ != Phase::kAckCollect || tick.now_ticks < ack_collect_deadline_) {
                    return;
                }

                if (have_ack_) {
                    pairWith(best_flight_uid_);
                    last_alive_ticks_ = tick.now_ticks;

                    // The first heartbeat goes out at once so the flight board sees traffic on the pair address
                    next_heartbeat_deadline_ = tick.now_ticks;
                    phase_ = Phase::kPairedIdle;
                } else {
                    const uint32_t seed = randomWord(uid_[0] ^ static_cast<uint32_t>(tick.now_ticks));
                    next_hello_deadline_ = tick.now_ticks + kHelloPeriodTicks + seed % kHelloJitterTicks;
                    phase_ = Phase::kHelloWait;
                }
                break;

            case Phase::kAckWait:
                if (tick.now_ticks < ack_slot_deadline_) {
                    beginListening();
                    drainIncoming();
                    return;
                }

                if (!sendHelloAck()) {
                    return;
                }

                pair_wait_deadline_ = 0;
                phase_ = Phase::kPairWait;
                break;

            case Phase::kPairWait:
                // The first pass after the ACK has settled switches address and starts the wait
                if (pair_wait_deadline_ == 0) {
                    pairWith(peer_uid_);
                    pair_wait_deadline_ = tick.now_ticks + kPairWaitTicks;
                    beginListening();
                    return;
                }

                {
                    const uint32_t before = link_.received();
                    beginListening();
                    drainIncoming();

                    if (rx_frame_ready_ || link_.received() != before) {
                        last_alive_ticks_ = tick.now_ticks;
                        next_heartbeat_deadline_ = tick.now_ticks + kHeartbeatPeriodTicks;
                        phase_ = Phase::kPairedIdle;
                    } else if (tick.now_ticks >= pair_wait_deadline_) {
                        unpairedListen();
                    }
                }
                break;

            case Phase::kGroundBackoff:
                beginListening();
                drainIncoming();

                if (phase_ == Phase::kGroundBackoff && tick.now_ticks >= backoff_deadline_) {
                    next_hello_deadline_ = tick.now_ticks;
                    phase_ = Phase::kHelloWait;
                }
                break;

            default:
                break;
        }
    }

} // namespace gnd
