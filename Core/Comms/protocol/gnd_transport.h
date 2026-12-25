/**
 * @file gnd_transport.h
 * @brief Transport interface for ground link
 */
#pragma once

#include <stdint.h>

namespace gnd {

    /// Frames down, frames up. Fragmentation and reliable exchange are internal to the transport. This layer deals in whole frames only. Implemented by each transport (USB-CDC, radio)
    class Transport {
    public:
        /// Queue a whole encoded frame for transmission. False if the transport was full and dropped it
        virtual bool push(const uint8_t* data, uint16_t length) = 0;

        /// True if the transport can take another whole frame
        virtual bool hasRoom() const = 0;

        /// Copy the oldest received frame into buffer and return its length (0 if no frames pending). Returns capacity if a larger frame was dropped. To be called from gnd::update() only
        virtual uint16_t receive(uint8_t* buffer, uint16_t capacity) = 0;

    protected:
        virtual ~Transport() = default;
    };

} // namespace gnd
