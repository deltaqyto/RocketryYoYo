/**
 * @file log_store.cpp
 * @brief Append-only flight log over the region of the flash the map gives it
 */
#include "log_store.h"

#include <stddef.h>
#include <string.h>

#include "clock.h"
#include "crc32.h"

/*
 * Pages are programmed in address order and only wipe() erases, so written pages sit contiguous from the base of the region and everything above the head reads erased.
 * That makes the head findable by a binary search over the used field alone.
 * The store never erases to make room. A log short of its reserve is reported through hasRoom() and left for a wipe to be asked for, since an erase the store chose for itself could take a flight nobody has read out.
 */

namespace {

    constexpr uint32_t kPageBytes = flightlog::Store::kPageBytes;

    constexpr uint32_t kBase = flashmap::kLogBase;
    constexpr uint32_t kEnd = flashmap::kLogEnd;
    constexpr uint32_t kPageCount = (kEnd - kBase) / kPageBytes;

    constexpr uint16_t kUnwritten = 0xFFFF;
    constexpr uint8_t kErased = 0xFF;

    /// Datasheet page program maximum
    constexpr uint32_t kProgramTimeoutUs = 3000;

    /// Datasheet block erase maximum
    constexpr uint32_t kEraseTimeoutUs = 2000000;

    /// Bounds what a power loss takes with the open page
    constexpr uint64_t kMaxPageAgeTicks = clock::kTicksPerSecond;

    constexpr uint32_t kUsedOffset = offsetof(flightlog::PageHeader, used);
    constexpr uint32_t kCrcOffset = offsetof(flightlog::PageHeader, crc);

    /// Within a record
    constexpr uint32_t kIdOffset = sizeof(flightlog::Record);
    constexpr uint32_t kTimeOffset = kIdOffset + sizeof(flightlog::RecordId);

    static_assert(sizeof(flightlog::PageHeader) == 16, "PageHeader must carry no padding");

    /// Zeroes the page's crc field and returns the CRC over the page
    uint32_t pageCrc(uint8_t* page) {
        memset(page + kCrcOffset, 0, sizeof(uint32_t));
        return crc::crc32(page, kPageBytes);
    }

} // namespace

bool flightlog::Store::attach(Flash& flash, uint32_t reserve_bytes) {
    detach();

    flash_ = &flash;
    reserve_ = reserve_bytes;

    // A warm restart can find an erase still running
    if (!waitIdle(kEraseTimeoutUs) || !findHead()) {
        return false;
    }

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void flightlog::Store::detach() {
    if (attached_ && !wiping_) {
        if (open_) {
            closePage();
        }

        while (buffered_ > 0) {
            if ((sink_ == nullptr && !waitIdle(kProgramTimeoutUs)) || !writePage()) {
                break;
            }
        }
    }

    oldest_ = 0;
    buffered_ = 0;
    open_used_ = 0;
    head_ = kBase;
    limit_ = kBase;
    reserve_ = 0;
    dropped_ = 0;
    dropped_since_page_ = 0;
    wipe_blocks_ = 0;
    flash_ = nullptr;
    sink_ = nullptr;
    status_ = DeviceStatus::kNotAttached;
    open_ = false;
    wiping_ = false;
    attached_ = false;
}

DeviceStatus flightlog::Store::status() const {
    return status_;
}

bool flightlog::Store::hasRoom() const {
    if (sink_ != nullptr) {
        return attached_ && sink_->remaining() >= reserve_;
    }

    return attached_ && !wiping_ && limit_ - head_ >= reserve_;
}

bool flightlog::Store::append(Record type, RecordId id, const void* payload, uint16_t length, uint64_t time_ticks) {
    // payloadBytes() gives 0 for a type outside the catalogue
    if (length == 0 || length != payloadBytes(type) || kRecordHeaderBytes + length > kPagePayload) {
        drop();
        return false;
    }

    return appendBytes(type, id, payload, length, time_ticks);
}

uint16_t flightlog::Store::freePages() const {
    if (!attached_ || wiping_) {
        return 0;
    }

    const uint32_t slots = kBufferPages - buffered_ - (open_ ? 1u : 0u);
    const uint32_t room = remaining() / kPageBytes;

    return static_cast<uint16_t>(slots < room ? slots : room);
}

void flightlog::Store::update() {
    if (!attached_) {
        return;
    }

    if (wiping_) {
        stepWipe();
        return;
    }

    if (open_ && clock::ticks64() - opened_ticks_ >= kMaxPageAgeTicks) {
        closePage();
    }

    const bool writable = sink_ != nullptr ? sink_->ready() : !flash_->busy();

    if (buffered_ > 0 && writable) {
        writePage();
    }
}

uint32_t flightlog::Store::used() const {
    return head_ - kBase;
}

uint32_t flightlog::Store::remaining() const {
    if (!attached_) {
        return 0;
    }

    const uint32_t held = (buffered_ + (open_ ? 1u : 0u)) * kPageBytes;

    if (sink_ != nullptr) {
        const uint32_t room = sink_->remaining();
        return room > held ? room - held : 0;
    }

    const uint32_t committed = head_ + held;

    return limit_ > committed ? limit_ - committed : 0;
}

uint32_t flightlog::Store::dropped() const {
    return dropped_;
}

uint16_t flightlog::Store::pending() const {
    return buffered_;
}

uint32_t flightlog::Store::end() const {
    return head_;
}

void flightlog::Store::wipe() {
    // The flash might be being read out while redirected
    if (!attached_ || wiping_ || sink_ != nullptr) {
        return;
    }

    // Nothing above an early limit was ever checked, so the whole region is taken
    const uint32_t top = limit_ < kEnd ? kEnd : head_;

    wipe_blocks_ = (top - kBase + Flash::kBlockBytes - 1) / Flash::kBlockBytes;

    oldest_ = 0;
    buffered_ = 0;
    open_ = false;
    wiping_ = true;
}

bool flightlog::Store::wiping() const {
    return wiping_;
}

bool flightlog::Store::redirect(PageSink& sink) {
    if (!attached_ || wiping_ || sink_ != nullptr) {
        return false;
    }

    // Set sink. Any new/buffer pages will follow it
    sink_ = &sink;

    return true;
}

bool flightlog::Store::redirected() const {
    return sink_ != nullptr;
}

bool flightlog::Store::appendBytes(Record type, RecordId id, const void* payload, uint16_t length, uint64_t time_ticks) {
    if (!attached_ || wiping_) {
        return false;
    }

    const uint16_t record_bytes = static_cast<uint16_t>(kRecordHeaderBytes + length);

    if (open_) {
        const int64_t offset = static_cast<int64_t>(time_ticks - base_ticks_);
        const bool fits = open_used_ + record_bytes <= kPagePayload;

        // Producers date their own packets, so a record can sit either side of the page's base
        const bool reachable = offset >= INT32_MIN && offset <= INT32_MAX;

        if (!fits || !reachable) {
            closePage();
        }
    }

    if (!open_ && !openPage(time_ticks)) {
        drop();
        return false;
    }

    const int32_t offset = static_cast<int32_t>(time_ticks - base_ticks_);
    uint8_t* record = slot(buffered_) + sizeof(PageHeader) + open_used_;

    record[0] = static_cast<uint8_t>(type);
    memcpy(record + kIdOffset, &id, sizeof(id));
    memcpy(record + kTimeOffset, &offset, sizeof(offset));
    memcpy(record + kRecordHeaderBytes, payload, length);

    open_used_ = static_cast<uint16_t>(open_used_ + record_bytes);

    return true;
}

bool flightlog::Store::findHead() {
    uint32_t low = 0;
    uint32_t high = kPageCount;

    // First page whose used field reads unwritten
    while (low < high) {
        const uint32_t middle = low + (high - low) / 2;
        uint8_t bytes[sizeof(uint16_t)] = {};

        if (!flash_->read(kBase + middle * kPageBytes + kUsedOffset, bytes, sizeof(bytes))) {
            status_ = flash_->status();
            return false;
        }

        uint16_t used = 0;
        memcpy(&used, bytes, sizeof(used));

        if (used == kUnwritten) {
            high = middle;
        } else {
            low = middle + 1;
        }
    }

    head_ = kBase + low * kPageBytes;

    bool erased = true;

    // A program cut short by a power loss can leave records down behind a header that still reads unwritten. The reader rejects the page by its CRC
    if (head_ < kEnd) {
        if (!readsErased(head_, erased)) {
            return false;
        }

        if (!erased) {
            head_ += kPageBytes;
        }
    }

    const uint32_t available = kEnd - head_;
    const uint32_t checked_end = reserve_ < available ? head_ + reserve_ : kEnd;

    // Past the reserve the region is trusted to read erased. An interrupted wipe is the one thing that could leave it otherwise, and it only leaves the block it was erasing undefined
    // The search lands in that block or at the start of the one above it, so the reserve check covers it
    limit_ = kEnd;

    for (uint32_t address = head_; address < checked_end; address += kPageBytes) {
        if (!readsErased(address, erased)) {
            return false;
        }

        if (!erased) {
            limit_ = address;
            break;
        }
    }

    return true;
}

bool flightlog::Store::readsErased(uint32_t address, bool& erased) {
    // Only runs from attach(), when the buffer is empty
    uint8_t* page = buffer_[0];

    if (!flash_->read(address, page, kPageBytes)) {
        status_ = flash_->status();
        return false;
    }

    erased = true;

    for (uint32_t index = 0; index < kPageBytes; index++) {
        if (page[index] != kErased) {
            erased = false;
            break;
        }
    }

    return true;
}

bool flightlog::Store::openPage(uint64_t base_ticks) {
    if (buffered_ == kBufferPages) {
        return false;
    }

    // Called with no page open, so remaining() already counts every buffered one
    const bool room = sink_ != nullptr ? remaining() >= kPageBytes : head_ + (buffered_ + 1u) * kPageBytes <= limit_;

    if (!room) {
        return false;
    }

    // Erased bytes program as a no-op, so the unused tail of the page is left as it was
    memset(slot(buffered_), kErased, kPageBytes);

    open_used_ = 0;
    base_ticks_ = base_ticks;
    opened_ticks_ = clock::ticks64();
    open_ = true;

    return true;
}

void flightlog::Store::closePage() {
    uint8_t* page = slot(buffered_);
    const PageHeader header = {base_ticks_, 0, open_used_, dropped_since_page_};

    memcpy(page, &header, sizeof(header));

    const uint32_t crc = pageCrc(page);
    memcpy(page + kCrcOffset, &crc, sizeof(crc));

    buffered_++;
    dropped_since_page_ = 0;
    open_ = false;
}

bool flightlog::Store::writePage() {
    if (sink_ != nullptr) {
        if (!sink_->take(slot(0))) {
            return false;
        }
    } else {
        if (!flash_->program(head_, slot(0), kPageBytes)) {
            status_ = flash_->status();
            return false;
        }

        head_ += kPageBytes;
    }

    oldest_ = static_cast<uint16_t>((oldest_ + 1) % kBufferPages);
    buffered_--;
    status_ = DeviceStatus::kOk;

    return true;
}

void flightlog::Store::stepWipe() {
    if (flash_->busy()) {
        return;
    }

    if (wipe_blocks_ == 0) {
        head_ = kBase;
        limit_ = kEnd;
        wiping_ = false;
        return;
    }

    // Newest block first, so an interrupted wipe leaves a shorter log rather than a hole
    const uint32_t address = kBase + (wipe_blocks_ - 1) * Flash::kBlockBytes;

    if (!flash_->eraseBlock(address)) {
        status_ = flash_->status();
        return;
    }

    wipe_blocks_--;
    status_ = DeviceStatus::kOk;
}

void flightlog::Store::drop() {
    dropped_++;

    if (dropped_since_page_ < UINT16_MAX) {
        dropped_since_page_++;
    }
}

bool flightlog::Store::waitIdle(uint32_t timeout_us) {
    const uint64_t deadline_us = clock::micros64() + timeout_us;

    while (flash_->busy()) {
        if (clock::micros64() >= deadline_us) {
            status_ = DeviceStatus::kStalled;
            return false;
        }
    }

    return true;
}

uint8_t* flightlog::Store::slot(uint16_t index) {
    return buffer_[(oldest_ + index) % kBufferPages];
}

void flightlog::Reader::begin(Flash& flash, uint32_t end) {
    flash_ = &flash;
    address_ = kBase;
    end_ = end;
    position_ = 0;
    skipped_ = 0;
    loaded_ = false;
}

flightlog::Reader::Result flightlog::Reader::next(Entry& entry) {
    while (true) {
        if (loaded_ && position_ < header_.used) {
            const uint8_t* record = page_ + sizeof(PageHeader) + position_;
            int32_t offset = 0;

            memcpy(&entry.id, record + kIdOffset, sizeof(entry.id));
            memcpy(&offset, record + kTimeOffset, sizeof(offset));

            entry.type = static_cast<Record>(record[0]);
            entry.time_ticks = header_.base_ticks + static_cast<uint64_t>(static_cast<int64_t>(offset));
            entry.payload = record + kRecordHeaderBytes;

            // check() has already walked the framing, so the length is known good
            position_ = static_cast<uint16_t>(position_ + kRecordHeaderBytes + payloadBytes(entry.type));

            return Result::kRecord;
        }

        loaded_ = false;

        if (address_ >= end_) {
            return Result::kEnd;
        }

        // read() refuses a busy flash without saying so
        if (flash_->busy()) {
            return Result::kBusy;
        }

        if (!flash_->read(address_, page_, Store::kPageBytes)) {
            return Result::kFailed;
        }

        address_ += Store::kPageBytes;
        position_ = 0;
        loaded_ = check();

        if (!loaded_) {
            skipped_++;
        }
    }
}

const flightlog::PageHeader& flightlog::Reader::page() const {
    return header_;
}

uint32_t flightlog::Reader::skipped() const {
    return skipped_;
}

bool flightlog::Reader::check() {
    memcpy(&header_, page_, sizeof(header_));

    if (header_.used > Store::kPagePayload || pageCrc(page_) != header_.crc) {
        return false;
    }

    uint16_t position = 0;

    while (position < header_.used) {
        const uint16_t length = payloadBytes(static_cast<Record>(page_[sizeof(PageHeader) + position]));

        if (length == 0 || position + kRecordHeaderBytes + length > header_.used) {
            return false;
        }

        position = static_cast<uint16_t>(position + kRecordHeaderBytes + length);
    }

    return true;
}
