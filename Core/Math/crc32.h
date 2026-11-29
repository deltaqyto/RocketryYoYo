/**
 * @file crc32.h
 * @brief CRC-32 as zlib computes it
 */
#pragma once

#include <stdint.h>

namespace crc {

    /// Reflected 0xEDB88320, initial and final XOR 0xFFFFFFFF
    uint32_t crc32(const uint8_t* data, uint32_t length);

} // namespace crc
