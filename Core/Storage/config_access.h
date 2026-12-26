/**
 * @file config_access.h
 * @brief Record-level access to the live configuration
 */
#pragma once

#include <stdint.h>

#include "config_store.h"
#include "config_types.h"

namespace config {

    /// A record in the config store
    struct RecordInfo {
        uint16_t id;
        uint8_t version;
        Source source;
        uint16_t bytes;
        uint32_t crc; ///< The CRC save() would store for this record
        const uint8_t* data; ///< Figures. Points into the live slot image
    };

    /// Records the live store. Must be called to make following functions work
    void bindStore(Store& store);

    /// Bound slots
    uint8_t recordCount();

    /// Record id at index, up to recordCount(). Id zero if unbound or out of range: ids start at one
    RecordId recordIdAt(uint8_t index);

    /// True if id names a bound slot holding a record. False if unbound, unknown id, or the slot is kMissing
    bool get(RecordId id, RecordInfo& out);

    /// Stage a record's figures and commit them. The new image sequence lands in sequenceOut on success
    bool setStaged(RecordId id, uint8_t version, Source source, const uint8_t* data, uint16_t bytes, uint32_t& sequenceOut);

} // namespace config
