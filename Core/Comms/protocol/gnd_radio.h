/**
 * @file gnd_radio.h
 * @brief Ground link transport over the nRF24 radio
 */
#pragma once

#include "radio_link.h"

#include "gnd_frame.h"
#include "gnd_transport.h"

class Radio;

namespace gnd {

    /*
     * Datagram layout for 32 byte payload:
     *   byte 0: bits 7-6 kind (0 HELLO, 1 HELLO_ACK, 2 REQ, 3 RESP), bit 5 fragment flag, bits 4-0 seq
     *   bytes 1-2: u16 frame id, little endian (zero for pairing datagrams)
     *   whole datagrams: frame bytes, up to 29 of them
     *   fragmented datagrams: byte 3 part index, byte 4 part count, then up to 27 frame bytes per part
     *
     * seq is per-sender monotonic and moves on every datagram the sender originates.
     * A RESP or HELLO_ACK echoes the seq of the REQ or HELLO it answers.
     * Therefore, retry always changes the radio payload and bypasses hardware PID+CRC suppression.
     *
     * For each transfer, the requester handles timers. For each request, wait upto 250 ms for the echoed response
     * Resend twice twice with a fresh seq if no response is heard.
     * A part that is not acked triggers a frame restart after a short random delay, within the same allowance.
     * On failure it drops the queued frame and returns to listening.
     *
     * While unpaired the ground sends HELLO on the bootstrap address every ~2 s.
     * Flight boards listen and answer with HELLO_ACK in a randomised contention slot.
     * Both sides derive the paired pipe address from the two uids and switch to it.
     * Ordinary data-layer HELLO/HELLO_ACK frames flow unchanged once paired.

     * While paired with nothing queued, each board sends an empty RESP datagram as a heartbeat.
     * The time of last response is tracked on any datagram from the peer, or any acknowledgment.
     * After kLinkLostTicks of silence, unpair and return to pairing behaviours.
     */
    class RadioTransport : public Transport {
    public:
        RadioTransport(RadioLink& link, Radio& radio);

        /// Queue a whole frame. False if another frame is still in flight or unpaired
        bool push(const uint8_t* data, uint16_t length) override;

        /// True while paired and no frame is in flight
        bool hasRoom() const override;

        /// Copy the oldest receieved frame into buffer and return its length (0 if none is ready)
        uint16_t receive(uint8_t* buffer, uint16_t capacity) override;

        /// Pump pairing, transmissions, retries and reassembly. Call every loop pass after Radio::update() and RadioLink::update()
        void update(const clock::Tick& tick);

        /// Lend the radio out without unpairing. False while a frame or packet is still going out
        bool pause();

        /// Take the radio back after pause()
        void resume();

        /// Drop the pairing and stop receiving
        void suspend();

        /// True while a peer is paired
        bool isPaired() const;

        /// Override the board id words read from UID_BASE, for tests
        void setUid(uint32_t word0, uint32_t word1, uint32_t word2);

    private:
        enum class Kind : uint8_t {
            kHello = 0,
            kHelloAck = 1,
            kReq = 2,
            kResp = 3,
        };

        enum class Phase : uint8_t {
            kUnpairedListen,
            kHelloWait,
            kAckCollect,
            kAckWait,
            kPairWait,
            kGroundBackoff,
            kPairedIdle,
            kTransmit,
            kAwaitResponse,
            kHeartbeat,
        };

        // Shared
        uint8_t nextSeq();
        void beginListening();
        void dropTx();
        void dropRx();
        /// True while parts of a frame are still arriving
        bool reassembling(uint64_t now_ticks) const;

        // Pairing
        void updatePairing(const clock::Tick& tick);
        bool sendHello();
        bool sendHelloAck();
        void pairWith(const uint32_t (&peer)[3]);
        void unpairedListen();
        void handlePairingDatagram(const uint8_t* data, uint8_t length);

        // Frame exchange
        void updateExchange(const clock::Tick& tick);
        bool sendCurrentPart();
        void awaitResponse(const clock::Tick& tick);
        void unpairIfSilent(const clock::Tick& tick);
        bool sendHeartbeat();
        void drainIncoming();
        void handleDatagram(const uint8_t* data, uint8_t length);

        RadioLink& link_;
        Radio& radio_;
        uint32_t uid_[3] = {};

        Phase phase_ = Phase::kUnpairedListen;

        uint8_t seq_ = 0;
        uint8_t echo_seq_ = 0;

        // Outgoing frame, one in flight at a time
        uint8_t tx_frame_[kHeaderBytes + kMaxPayloadBytes + kCrcBytes] = {};
        uint16_t tx_frame_length_ = 0;
        uint16_t tx_frame_id_ = 0;
        Kind tx_kind_ = Kind::kReq;
        bool tx_expects_reply_ = false;
        bool tx_echo_request_seq_ = false;
        uint8_t tx_part_ = 0;
        uint8_t tx_part_count_ = 0;
        uint8_t tx_attempts_ = 0;
        bool tx_sent_ = false;
        uint8_t tx_request_seq_ = 0;
        bool response_matched_ = false;
        uint64_t await_deadline_ = 0;
        uint64_t last_alive_ticks_ = 0;
        uint64_t next_heartbeat_deadline_ = 0;
        bool heartbeat_sent_ = false;

        // Incoming reassembly, one whole frame at a time
        uint8_t rx_frame_[kHeaderBytes + kMaxPayloadBytes + kCrcBytes] = {};
        uint16_t rx_frame_length_ = 0;
        bool rx_frame_ready_ = false;
        Kind rx_kind_ = Kind::kReq;
        uint16_t rx_id_ = 0;
        uint8_t rx_part_count_ = 0;
        uint8_t rx_expect_part_ = 0;
        uint8_t rx_request_seq_ = 0;
        uint64_t rx_part_deadline_ = 0;

        uint64_t tx_holdoff_deadline_ = 0; ///< A failed send must wait before re-sending
        uint64_t listen_deadline_ = 0; ///< No new frame is started before this
        bool suspended_ = false;
        bool paused_ = false;

        // Pairing state
        uint32_t peer_uid_[3] = {};
        uint8_t hello_seq_ = 0;
        uint64_t next_hello_deadline_ = 0;
        uint64_t ack_slot_deadline_ = 0;
        uint64_t ack_collect_deadline_ = 0;
        uint64_t pair_wait_deadline_ = 0;
        uint64_t backoff_deadline_ = 0;
        bool have_ack_ = false;
        uint32_t best_flight_uid_[3] = {};
    };

} // namespace gnd
