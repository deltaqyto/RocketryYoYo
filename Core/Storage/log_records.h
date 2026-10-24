/**
 * @file log_records.h
 * @brief Packet types used in the flight log
 */
#pragma once

#include <stdint.h>

/*
 * Packet definitions written 1:1 into the log.
 */

namespace flightlog {

    /// Packet type. 0x00 and 0xFF are never used
    enum class Record : uint8_t {
        kSession = 1,
        kDeviceChange = 2,
    };


    extern const uint32_t kCatalogueHash; ///< CRC-32 of this file's text
    extern const uint32_t kCommit; ///< Leading 32 bits of the git commit hash
    extern const bool kDirty; ///< Built from a tree with uncommitted changes

    /// Build identity, generated at build time - used to identify the format of a log, since there is no index or schema stored
    struct Session {
        static constexpr Record kType = Record::kSession;

        uint32_t catalogue_hash;
        uint32_t commit;
        uint8_t dirty;
    };

    /// A driver's status changed
    struct DeviceChange {
        static constexpr Record kType = Record::kDeviceChange;

        uint8_t subsystem; ///< hardware::Subsystem code
        uint8_t status; ///< DeviceStatus
    };

    /// Bytes a packet of that type occupies. 0 if not registered
    constexpr uint16_t payloadBytes(Record type) {
        switch (type) {
            case Record::kSession:
                return sizeof(Session);
            case Record::kDeviceChange:
                return sizeof(DeviceChange);
        }

        return 0;
    }

} // namespace flightlog
