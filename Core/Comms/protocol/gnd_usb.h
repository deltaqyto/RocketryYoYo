/**
 * @file gnd_usb.h
 * @brief Ground link transport over the USB-CDC byte stream
 */
#pragma once

#include "gnd_transport.h"

namespace gnd {

    /// Each frame is COBS/R-encoded (Core/cobsr.c) with 0x00 delimiter.
    class UsbTransport : public Transport {
    public:
        bool push(const uint8_t* data, uint16_t length) override;

        bool hasRoom() const override;

        uint16_t receive(uint8_t* buffer, uint16_t capacity) override;
    };

} // namespace gnd
