/**
 * @file gnd_frame.cpp
 * @brief Ground link protocol frame codec
 */
#include "gnd_frame.h"

#include <string.h>

#include "crc32.h"

namespace gnd {

namespace {

    void put16(uint8_t* at, uint16_t value) {
        at[0] = static_cast<uint8_t>(value & 0xFF);
        at[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    }

    uint16_t get16(const uint8_t* at) {
        return static_cast<uint16_t>(at[0]) | static_cast<uint16_t>(static_cast<uint16_t>(at[1]) << 8);
    }

} // namespace

    uint16_t encodeFrame(uint8_t* buffer, uint16_t capacity, MessageType type, uint16_t id, uint16_t code, const uint8_t* payload, uint16_t length) {
        if (length > kMaxPayloadBytes || capacity < kHeaderBytes + length + kCrcBytes) {
            return 0;
        }

        buffer[0] = kMagic;
        buffer[1] = static_cast<uint8_t>(type);
        put16(buffer + 2, id);
        put16(buffer + 4, code);
        put16(buffer + 6, length);

        if (length > 0) {
            memcpy(buffer + kHeaderBytes, payload, length);
        }

        // CRC over header+payload with the crc field zero
        uint8_t* const crc_at = buffer + kHeaderBytes + length;
        const uint32_t sum = crc::crc32(buffer, static_cast<uint32_t>(kHeaderBytes) + length);
        put16(crc_at, static_cast<uint16_t>(sum & 0xFFFF));
        put16(crc_at + 2, static_cast<uint16_t>((sum >> 16) & 0xFFFF));

        return kHeaderBytes + length + kCrcBytes;
    }

    bool decodeFrame(const uint8_t* data, uint16_t length, Frame& out) {
        if (length < kHeaderBytes + kCrcBytes || data[0] != kMagic) {
            return false;
        }

        out.header.type = static_cast<MessageType>(data[1]);
        out.header.id = get16(data + 2);
        out.header.code = get16(data + 4);
        out.header.length = get16(data + 6);

        if (out.header.length > kMaxPayloadBytes || length != static_cast<uint32_t>(kHeaderBytes) + out.header.length + kCrcBytes) {
            return false;
        }

        // The crc field is zero for the calculation
        uint8_t copy[kHeaderBytes + kMaxPayloadBytes + kCrcBytes];
        if (length > sizeof(copy)) {
            return false;
        }

        memcpy(copy, data, length);
        memset(copy + kHeaderBytes + out.header.length, 0, kCrcBytes);

        const uint32_t want = crc::crc32(copy, static_cast<uint32_t>(length) - kCrcBytes);
        const uint32_t got = static_cast<uint32_t>(get16(data + kHeaderBytes + out.header.length)) | (static_cast<uint32_t>(get16(data + kHeaderBytes + out.header.length + 2)) << 16);

        if (want != got) {
            return false;
        }

        out.payload = data + kHeaderBytes;
        return true;
    }

} // namespace gnd