/**
 * @file config_data.h
 * @brief A stored record slot
 */
#pragma once

#include <stdint.h>

#include "config_types.h"

namespace config {

    /// Configuration record slot
    struct Slot {
        RecordId id;
        uint8_t version; ///< Version of record
        uint16_t bytes;
        void* data; ///< Trivially copyable. Only meaningful while source is not kMissing
        Source source;
    };

} // namespace config
