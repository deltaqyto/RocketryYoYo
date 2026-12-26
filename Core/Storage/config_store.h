/**
 * @file config_store.h
 * @brief Persistent configuration records in flash
 */
#pragma once

#include <stdint.h>

#include "config_data.h"
#include "flash.h"
#include "flash_map.h"

// Multiple copies are stored on seperate sectors, so that a partial save does not corrupt the live copy.

namespace config {

    /// Copies (one per sector)
    inline constexpr uint32_t kCopies = 2;

    static_assert(kCopies <= flashmap::kConfigSectors, "Every copy needs a sector of the configuration reservation");

    /// ASCII "CFG1"
    inline constexpr uint32_t kMagic = 0x43464731u;

    /// Records start one page into the sector, behind the commit header
    inline constexpr uint32_t kImageOffset = Flash::kPageBytes;

    /// Room for records and their headers
    inline constexpr uint32_t kMaxImageBytes = Flash::kSectorBytes - kImageOffset;

    /// Commits a copy, alone in the first page of its sector
    struct ImageHeader {
        uint32_t magic;
        uint32_t sequence; ///< Sequential index, incremented on changes
        uint16_t bytes; ///< Records and their headers
        uint16_t reserved;
        uint32_t crc; ///< CRC-32 of header with this field = 0
    };

    /// Ahead of each record's figures
    struct RecordHeader {
        uint16_t id; ///< RecordId
        uint8_t version;
        uint8_t source; ///< Source
        uint16_t bytes;
        uint16_t reserved;
        uint32_t crc; ///< CRC-32 of record with this field = 0
    };

    /// What load() found
    enum class Outcome : uint8_t {
        kLoaded, ///< A copy was read. Individual records may still be missing
        kEmpty, ///< Neither sector holds a copy
        kUnreadable, ///< The flash would not read, or neither copy has a valid header
    };

    class Store {
    public:
        /// Claim the flash and fill slots from the newest copy. Any slot not found is left as kMissing. slots must outlive the store
        Outcome load(Flash& flash, Slot* slots, uint8_t count);

        /// Write every filled slot to the stale sector and commit it. Blocks for up to about 500 ms
        bool save();

        /// Release the flash
        void detach();

        /// Slot holding id. Null if none
        Slot* find(uint16_t id) const;

        /// The slots as handed to load(), and their count. Null and zero until load() fills them
        const Slot* slots() const { return slots_; }
        uint8_t slotCount() const { return count_; }

        /// Sequence of the live image, incremented by save(). Zero until a copy is found or written
        uint32_t sequence() const { return sequence_; }

    private:
        /// Fill slots from the copy at address
        void readRecords(uint32_t address, uint16_t image_bytes);

        /// Read length bytes into a running CRC, keeping them if data is not null. False if the flash would not read
        bool readInto(uint32_t address, uint8_t* data, uint32_t length, uint32_t& crc);

        Flash* flash_ = nullptr;
        Slot* slots_ = nullptr;
        uint8_t count_ = 0;

        /// Sector the live copy sits in
        uint32_t live_address_ = 0;
        uint32_t sequence_ = 0;

        /// False until a copy is found or written
        bool live_ = false;
    };

} // namespace config
