/**
 * @file flash_map.h
 * @brief Flash allocation map
 */
#pragma once

#include <stdint.h>

#include "flash.h"


namespace flashmap {

    /// Config sectors, counting from base
    inline constexpr uint32_t kConfigSectors = 2;

    /// Tail sectors to keep unused
    inline constexpr uint32_t kTailSectors = 2;

    inline constexpr uint32_t kConfigBase = 0;

    /// First byte of the log, on the first block boundary after config
    inline constexpr uint32_t kLogBase = ((kConfigSectors * Flash::kSectorBytes + Flash::kBlockBytes - 1) / Flash::kBlockBytes) * Flash::kBlockBytes;

    /// Last byte of the log + 1, trimmed to be within logging region
    inline constexpr uint32_t kLogEnd = ((Flash::kCapacityBytes - kTailSectors * Flash::kSectorBytes) / Flash::kBlockBytes) * Flash::kBlockBytes;

    static_assert(kLogBase < kLogEnd, "The log does not have space reserved");

} // namespace flashmap
