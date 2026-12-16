/**
 * @file radio_link.cpp
 * @brief Half duplex link over the radio
 */
#include "radio_link.h"

#include "radio.h"

/*
 * The radio completion flag can refer to multiple packets, so it cannot be used reliably
 * With one acknowledged packet in flight it does not have to be. The packet holds its place in the transmit queue until it is acknowledged, and a packet out of retries is counted lost and flushed in the same Radio::update().
 * So a lost count that moved is a failure, and an empty queue with the count unmoved is a delivery.
 */

namespace {

    // Past the longest the radio can spend retrying: 15 retries at the widest 4 ms delay, plus whatever was queued ahead
    constexpr uint64_t kSettleTicks = 100ULL * clock::kTicksPerSecond / 1000;

} // namespace

RadioLink::RadioLink(Radio& radio)
    : radio_(radio) {
}

void RadioLink::update(const clock::Tick& tick) {
    if (outcome_ != Outcome::kPending) {
        return;
    }

    if (radio_.lost() != lost_at_send_) {
        settle(Outcome::kFailed);
        return;
    }

    if (radio_.transmitIdle()) {
        settle(Outcome::kDelivered);
        return;
    }

    // A radio that stopped answering never reports either way
    if (tick.now_ticks >= deadline_ticks_) {
        radio_.flushTransmit();
        settle(Outcome::kFailed);
    }
}

RadioLink::Direction RadioLink::direction() const {
    return direction_;
}

bool RadioLink::beginReceive() {
    if (outcome_ == Outcome::kPending) {
        return false;
    }

    // Left queued, a packet would go out ahead of the next transmission
    if (!radio_.flushTransmit()) {
        return false;
    }

    if (!radio_.listen(true)) {
        return false;
    }

    direction_ = Direction::kReceive;
    return true;
}

bool RadioLink::beginTransmit() {
    if (!radio_.listen(false)) {
        return false;
    }

    direction_ = Direction::kTransmit;
    return true;
}

bool RadioLink::sendReliable(const uint8_t* data, uint8_t length) {
    if (direction_ != Direction::kTransmit || outcome_ == Outcome::kPending) {
        return false;
    }

    const uint32_t lost = radio_.lost();

    if (!radio_.send(data, length)) {
        return false;
    }

    lost_at_send_ = lost;
    deadline_ticks_ = clock::ticks64() + kSettleTicks;
    outcome_ = Outcome::kPending;
    return true;
}

RadioLink::Outcome RadioLink::outcome() const {
    return outcome_;
}

bool RadioLink::stream(const uint8_t* data, uint8_t length) {
    // Queued behind a reliable packet, it would hold the queue open and delay the outcome
    if (direction_ != Direction::kTransmit || outcome_ == Outcome::kPending) {
        return false;
    }

    if (!radio_.sendUnacknowledged(data, length)) {
        return false;
    }

    streamed_++;
    return true;
}

bool RadioLink::idle() {
    return radio_.transmitIdle();
}

uint8_t RadioLink::receive(uint8_t* data) {
    const uint8_t length = radio_.receive(data);

    if (length > 0) {
        received_++;
    }

    return length;
}

uint32_t RadioLink::streamed() const {
    return streamed_;
}

uint32_t RadioLink::delivered() const {
    return delivered_;
}

uint32_t RadioLink::failed() const {
    return failed_;
}

uint32_t RadioLink::received() const {
    return received_;
}

void RadioLink::settle(Outcome outcome) {
    outcome_ = outcome;

    if (outcome == Outcome::kDelivered) {
        delivered_++;
    } else {
        failed_++;
    }
}
