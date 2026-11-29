/**
 * @file crc32.cpp
 * @brief CRC-32 as zlib computes it
 */
#include "crc32.h"

// Bitwise rather than table driven, so it costs no flash for a table
uint32_t crc::crc32(const uint8_t* data, uint32_t length) {
    uint32_t crc = 0xFFFFFFFFu;

    for (uint32_t index = 0; index < length; index++) {
        crc ^= data[index];

        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ ((crc & 1u) != 0 ? 0xEDB88320u : 0u);
        }
    }

    return ~crc;
}
