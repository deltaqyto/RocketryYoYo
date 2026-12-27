/**
 * @file gnd_bulk_relay.cpp
 * @brief Ground board side of a bulk log session
 */
#include "gnd_bulk_relay.h"

#include <string.h>

#include "gnd_bulk.h"
#include "gnd_dispatch_detail.h"
#include "gnd_radio.h"
#include "radio_link.h"

namespace {

    /// u16 session id, u32 offset from the start of the log
    constexpr uint16_t kDataHeaderBytes = 6;

    constexpr uint32_t kDataBytes = gnd::kMaxPayloadBytes - kDataHeaderBytes;

    /// u16 session id, u8 reason, u32 end of the delivered bytes
    constexpr uint16_t kCloseBytes = 7;

} // namespace

namespace gnd {

    BulkRelay::BulkRelay(RadioTransport& radio, RadioLink& link)
        : radio_(radio),
          receiver_(link, *this) {
        transfer::Receiver::Config config;
        config.abandon_us = bulk::kSilenceUs;
        receiver_.setConfig(config);
    }

    void BulkRelay::arm(uint16_t session, uint32_t offset, uint32_t end) {
        session_ = session;
        offset_ = offset;
        end_ = end;
        delivered_ = offset;
        block_ = nullptr;
        deadline_ = clock::ticks64() + static_cast<uint64_t>(bulk::kSilenceUs) * clock::kTicksPerUs;
        state_ = State::kArmed;
    }

    void BulkRelay::abort(Reason reason) {
        if (state_ == State::kReceiving) {
            receiver_.stop();
            close(reason);
        } else if (state_ == State::kArmed) {
            close(reason);
        }
    }

    bool BulkRelay::active() const {
        return state_ != State::kIdle;
    }

    uint16_t BulkRelay::session() const {
        return session_;
    }

    uint16_t BulkRelay::update(const clock::Tick& tick, uint8_t* buffer, uint16_t capacity, bool buffer_free) {
        if (state_ == State::kArmed) {
            if (tick.now_ticks >= deadline_) {
                close(Reason::kSilence);
            } else if (radio_.pause()) {
                receiver_.start(0);
                state_ = State::kReceiving;
            }
        }

        if (state_ == State::kReceiving) {
            receiver_.update(tick);

            if (!receiver_.active()) {
                if (receiver_.state() == transfer::Receiver::State::kComplete) {
                    close(Reason::kComplete);
                } else if (receiver_.failure() == transfer::Receiver::Failure::kAbandoned) {
                    close(Reason::kSilence);
                } else {
                    close(Reason::kUnreadable);
                }
            } else if (block_ != nullptr && buffer_free) {
                const uint32_t left = block_length_ - block_sent_;
                const uint32_t bytes = left < kDataBytes ? left : kDataBytes;
                const uint32_t at = block_offset_ + block_sent_;

                detail::put16(payload_, session_);
                detail::put32(payload_ + 2, at);
                memcpy(payload_ + kDataHeaderBytes, block_ + block_sent_, bytes);

                block_sent_ += bytes;
                delivered_ = at + bytes;

                if (block_sent_ >= block_length_) {
                    block_ = nullptr;
                }

                return encodeFrame(buffer, capacity, MessageType::kBulkData, 0, static_cast<uint16_t>(CommandCode::kBulkSessionOpen), payload_, static_cast<uint16_t>(kDataHeaderBytes + bytes));
            }
        }

        if (state_ == State::kClosing && buffer_free) {
            state_ = State::kIdle;

            detail::put16(payload_, session_);
            payload_[2] = static_cast<uint8_t>(reason_);
            detail::put32(payload_ + 3, delivered_);

            return encodeFrame(buffer, capacity, MessageType::kBulkCtrl, 0, static_cast<uint16_t>(CommandCode::kBulkSessionClose), payload_, kCloseBytes);
        }

        return 0;
    }

    bool BulkRelay::begin(uint8_t, uint64_t size_bytes) {
        return size_bytes == end_ - offset_;
    }

    bool BulkRelay::busy() {
        return block_ != nullptr;
    }

    bool BulkRelay::write(uint32_t block, const uint8_t* data, uint32_t length) {
        block_ = data;
        block_offset_ = offset_ + block * transfer::kBlockBytes;
        block_length_ = length;
        block_sent_ = 0;

        return true;
    }

    void BulkRelay::finish(bool complete) {
        if (!complete) {
            block_ = nullptr;
        }
    }

    void BulkRelay::close(Reason reason) {
        block_ = nullptr;
        reason_ = reason;
        state_ = State::kClosing;
        radio_.resume();
    }

} // namespace gnd
