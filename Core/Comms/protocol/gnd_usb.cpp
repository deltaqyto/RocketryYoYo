/**
 * @file gnd_usb.cpp
 * @brief Ground link transport over the USB-CDC byte stream
 */
#include "gnd_usb.h"

#include <stddef.h>

#include "cobsr.h"
#include "gnd_frame.h"
#include "usb.h"

namespace {

    /// One frame's worst case on the wire: COBS overhead of a maximum frame + delimiter
    constexpr uint16_t kMaxWireBytes = static_cast<uint16_t>(COBSR_ENCODE_DST_BUF_LEN_MAX(gnd::kHeaderBytes + gnd::kMaxPayloadBytes + gnd::kCrcBytes) + 1);

    /// Run of bytes up to the next delimiter.
    // Buffer is dropped if it fills up (resynch on next delimiter)
    uint8_t g_wire[kMaxWireBytes] = {};
    uint16_t g_wire_length = 0;

} // namespace

namespace gnd {

    bool UsbTransport::push(const uint8_t* data, uint16_t length) {
        uint8_t wire[kMaxWireBytes];

        const cobsr_encode_result encoded = cobsr_encode(wire, sizeof(wire) - 1, data, length);

        if (encoded.status != COBSR_ENCODE_OK) {
            return false;
        }

        const uint16_t framed = static_cast<uint16_t>(encoded.out_len + 1);
        wire[encoded.out_len] = 0x00;

        // Check if it fits first
        if (usb::txFree() < framed) {
            return false;
        }

        return usb::write(wire, framed) == framed;
    }

    bool UsbTransport::hasRoom() const {
        return usb::txFree() >= kMaxWireBytes;
    }

    uint16_t UsbTransport::receive(uint8_t* buffer, uint16_t capacity) {
        usb::update();

        while (true) {
            // Pull bytes up to and including the next delimiter
            bool complete = false;

            while (g_wire_length < sizeof(g_wire)) {
                uint8_t byte = 0;

                if (usb::read(&byte, 1) != 1) {
                    break; // Nothing right now
                }

                g_wire[g_wire_length++] = byte;

                if (byte == 0x00) {
                    complete = true;
                    break;
                }
            }

            if (!complete) {
                if (g_wire_length < sizeof(g_wire)) {
                    return 0; // Waiting for delimiter
                }

                // Full buffer. Drop and resynch on 0x00
                g_wire_length = 0;
                continue;
            }

            const uint16_t length = static_cast<uint16_t>(g_wire_length - 1);  // Do not count delimiter
            g_wire_length = 0;

            const cobsr_decode_result decoded = cobsr_decode(buffer, capacity, g_wire, length);

            if (decoded.status == COBSR_DECODE_OK) {
                return static_cast<uint16_t>(decoded.out_len);
            }

            if (decoded.status == COBSR_DECODE_OUT_BUFFER_OVERFLOW) {
                // Larger than any frame used in the protocol. Reported as a full buffer so the data layer keeps polling
                return capacity;
            }

            // No valid data yet, wait for delimiter
        }
    }

} // namespace gnd
