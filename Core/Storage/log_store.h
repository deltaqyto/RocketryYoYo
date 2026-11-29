/**
 * @file log_store.h
 * @brief Append-only flight log on flash
 */
#pragma once

#include <stdint.h>

#include "device_types.h"
#include "flash.h"
#include "flash_map.h"
#include "log_records.h"

/*
 * Pages are written in address order from the base of the region. Each is a PageHeader then whole records, and a page failing its CRC is skipped whole.
 * A record is its type byte, its id, a signed 32 bit tick offset from the page's base_ticks, then its packet.
 * Only wipe() erases.
 * For flight use, this is to be bound only by flightlog::Head.
 */

namespace flightlog {

    /// Assigned by the producer and stored as given
    using RecordId = uint16_t;

    inline constexpr uint16_t kRecordHeaderBytes = sizeof(Record) + sizeof(RecordId) + sizeof(int32_t);

    /// Head record for all pages
    struct PageHeader {
        uint64_t base_ticks; ///< Record offsets are measured from here
        uint32_t crc; ///< CRC-32 over the whole page, with this field = 0
        uint16_t used; ///< Bytes of records after this header. 0xFFFF only on an unwritten page
        uint16_t dropped; ///< Records refused since the previous page was closed, capped at 0xFFFF
    };

    /// Page sink that allows redirecting log data off-module when enabled
    class PageSink {
    public:
        /// False if not ready to accept data
        virtual bool ready() = 0;

        /// Take one page of Store::kPageBytes. False to leave it buffered in the store
        virtual bool take(const uint8_t* page) = 0;

        /// Bytes the sink can still consume
        virtual uint32_t remaining() const = 0;

    protected:
        ~PageSink() = default;
    };

    class Store {
    public:
        static constexpr uint16_t kPageBytes = Flash::kPageBytes;

        /// Record bytes per page
        static constexpr uint16_t kPagePayload = kPageBytes - sizeof(PageHeader);

        /// Buffered pages in ram
        static constexpr uint16_t kBufferPages = 16;

        /// Find the head and check reserve_bytes above it read erased. Blocking. False only if the flash could not be read
        bool attach(Flash& flash, uint32_t reserve_bytes);

        /// Write out the open and buffered pages
        void detach();

        DeviceStatus status() const;

        /// Check if the log can fit at least `reserve_bytes`. False when wiping
        bool hasRoom() const;

        /// Add a packet to the log, taken at `time_ticks`. False and counts a drop when there is no room for it
        template <typename Packet>
        bool append(const Packet& packet, RecordId id, uint64_t time_ticks) {
            static_assert(payloadBytes(Packet::kType) == sizeof(Packet), "Packet size disagrees with payloadBytes()");
            static_assert(kRecordHeaderBytes + sizeof(Packet) <= kPagePayload, "Packet does not fit in a page");

            return appendBytes(Packet::kType, id, &packet, sizeof(Packet), time_ticks);
        }

        /// Add a packet whose type is only known at runtime. Also refused when `length` does not match the type
        bool append(Record type, RecordId id, const void* payload, uint16_t length, uint64_t time_ticks);

        /// Count the pages that can still be opened before an append is refused
        uint16_t freePages() const;

        /// Step the log forward, programming at most one page or issuing one erase. Never waits on the flash
        void update();

        /// Count the bytes written to flash
        uint32_t used() const;

        /// Count the bytes the log can still take
        uint32_t remaining() const;

        /// Count the records refused since attach()
        uint32_t dropped() const;

        /// Count the pages waiting to go to flash
        uint16_t pending() const;

        /// Get the address after the last page written to flash (last page byte + 1)
        uint32_t end() const;

        /// Erase the whole log. All currently writing data is discarded, update() must be called to operate the erase. Refused while being redirected
        void wipe();

        bool wiping() const;

        /// Send every page not yet programmed to sink, until detach(). end() stops moving. False while wiping, detached or already redirected
        bool redirect(PageSink& sink);

        bool redirected() const;

    private:
        bool appendBytes(Record type, RecordId id, const void* payload, uint16_t length, uint64_t time_ticks);

        bool findHead();

        /// Read one page and check whether every byte of it is erased
        bool readsErased(uint32_t address, bool& erased);

        /// Open a page to append into. False when the buffer is full or the log has no room
        bool openPage(uint64_t base_ticks);

        void closePage();

        /// Program the oldest buffered page, or hand it to the sink. It stays buffered when either fails
        bool writePage();

        void stepWipe();

        void drop();

        /// Wait for the flash to go idle. False when it does not inside `timeout_us`
        bool waitIdle(uint32_t timeout_us);

        /// Get a buffered page by age, where 0 is the oldest
        uint8_t* slot(uint16_t index);

        /// Ring of pages, where the open page sits behind the buffered ones
        uint8_t buffer_[kBufferPages][kPageBytes] = {};
        uint16_t oldest_ = 0;
        uint16_t buffered_ = 0;

        uint16_t open_used_ = 0;
        uint64_t base_ticks_ = 0;
        uint64_t opened_ticks_ = 0;

        /// Address of the next page to program
        uint32_t head_ = flashmap::kLogBase;

        /// Address of the first byte that is not known to be erased
        uint32_t limit_ = flashmap::kLogBase;

        uint32_t reserve_ = 0;

        uint32_t dropped_ = 0;
        uint16_t dropped_since_page_ = 0;

        /// Blocks the running wipe still has to erase
        uint32_t wipe_blocks_ = 0;

        Flash* flash_ = nullptr;
        PageSink* sink_ = nullptr;
        DeviceStatus status_ = DeviceStatus::kNotAttached;
        bool open_ = false;
        bool wiping_ = false;
        bool attached_ = false;
    };

    /// Walks the log from the start, handing out one record at a time. Pages that fail their check are skipped
    class Reader {
    public:
        struct Entry {
            Record type;
            RecordId id;
            uint64_t time_ticks;
            const uint8_t* payload; ///< Points at payloadBytes(type) bytes, valid until the next call
        };

        enum class Result : uint8_t {
            kRecord,
            kEnd,
            kBusy, ///< The flash is busy, so call again
            kFailed, ///< The flash refused a read, call again to retry
        };

        /// Start a walk that stops at `end`, which comes from Store::end()
        void begin(Flash& flash, uint32_t end);

        /// Hand out the next record
        Result next(Entry& entry);

        /// Get the header of the page the last record came from
        const PageHeader& page() const;

        /// Count the pages skipped for failing their check
        uint32_t skipped() const;

    private:
        /// Check the CRC and framing of the page just read
        bool check();

        uint8_t page_[Store::kPageBytes] = {};
        PageHeader header_ = {};

        Flash* flash_ = nullptr;

        /// Address of the next page to read
        uint32_t address_ = flashmap::kLogBase;
        uint32_t end_ = flashmap::kLogBase;

        /// Offset of the next record within the loaded page
        uint16_t position_ = 0;

        uint32_t skipped_ = 0;
        bool loaded_ = false;
    };

} // namespace flightlog
