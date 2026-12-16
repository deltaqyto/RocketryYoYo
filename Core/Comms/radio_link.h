/**
 * @file radio_link.h
 * @brief Half duplex link over the radio
 */
#pragma once

#include <stdint.h>

#include "clock.h"

class Radio;

class RadioLink {
public:
    enum class Direction : uint8_t {
        kTransmit,
        kReceive,
    };

    enum class Outcome : uint8_t {
        kNone, ///< Nothing sent reliably yet
        kPending,
        kDelivered,
        kFailed,
    };

    /// Starts in Direction::kTransmit
    explicit RadioLink(Radio& radio);

    /// Settle the pending reliable packet. Call after Radio::update()
    void update(const clock::Tick& tick);

    Direction direction() const;

    /// Drop any queued packets and begin listening. False if hardware error or a reliable packet is pending
    bool beginReceive();

    /// False if the radio is detached or the bus is down
    bool beginTransmit();

    /// Sends with acknowledgement and retries. Returns false while receiving, while a packet is pending, or when the transmit queue is full
    bool sendReliable(const uint8_t* data, uint8_t length);

    /// Of the last reliable packet
    Outcome outcome() const;

    /// Sends without acknowledgement. Returns false while receiving, while a reliable packet is pending, or when the transmit queue is full
    bool stream(const uint8_t* data, uint8_t length);

    /// True if nothing is left to transmit
    bool idle();

    /// Copies the oldest queued packet into a Radio::kMaxPayload sized buffer. Returns length = 0 if no data
    uint8_t receive(uint8_t* data);

    uint32_t streamed() const;
    uint32_t delivered() const;
    uint32_t failed() const;
    uint32_t received() const;

private:
    void settle(Outcome outcome);

    Radio& radio_;
    uint64_t deadline_ticks_ = 0;
    uint32_t lost_at_send_ = 0;
    uint32_t streamed_ = 0;
    uint32_t delivered_ = 0;
    uint32_t failed_ = 0;
    uint32_t received_ = 0;
    Direction direction_ = Direction::kTransmit;
    Outcome outcome_ = Outcome::kNone;
};
