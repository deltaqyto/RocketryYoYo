/**
 * @file config_store.cpp
 * @brief Persistent configuration records in flash
 */
#include "config_store.h"

#include <string.h>

#include "clock.h"

namespace {

    /// Datasheet page program maximum
    constexpr uint32_t kProgramTimeoutUs = 3000;

    /// Datasheet sector erase maximum
    constexpr uint32_t kEraseTimeoutUs = 400_000;

    /// Datasheet block erase maximum
    constexpr uint32_t kBlockEraseTimeoutUs = 2_000_000;

    constexpr uint32_t kReadChunkBytes = 64;

    constexpr uint32_t kCrcSeed = 0xFFFFFFFFu;

    static_assert(sizeof(config::ImageHeader) == 16, "ImageHeader must carry no padding");
    static_assert(sizeof(config::RecordHeader) == 12, "RecordHeader must carry no padding");

    /// Reflected 0xEDB88320, as zlib computes it. Start from kCrcSeed and invert the result
    uint32_t crcUpdate(uint32_t crc, const uint8_t* data, uint32_t length) {
        for (uint32_t index = 0; index < length; index++) {
            crc ^= data[index];

            for (uint8_t bit = 0; bit < 8; bit++) {
                crc = (crc >> 1) ^ ((crc & 1u) != 0 ? 0xEDB88320u : 0u);
            }
        }

        return crc;
    }

    /// CRC-32 of the image header with its crc field zeroed
    uint32_t imageCrc(config::ImageHeader header) {
        header.crc = 0;
        return ~crcUpdate(kCrcSeed, reinterpret_cast<const uint8_t*>(&header), sizeof(header));
    }

    /// Running CRC over the record header with its crc field zeroed
    uint32_t recordCrc(config::RecordHeader header) {
        header.crc = 0;
        return crcUpdate(kCrcSeed, reinterpret_cast<const uint8_t*>(&header), sizeof(header));
    }

    bool waitIdle(Flash& flash, uint32_t timeout_us) {
        const uint64_t deadline_us = clock::micros64() + timeout_us;

        while (flash.busy()) {
            if (clock::micros64() >= deadline_us) {
                return false;
            }
        }

        return true;
    }

    /// Program any length, split at the page boundaries a single program cannot cross
    bool programSpan(Flash& flash, uint32_t address, const uint8_t* data, uint32_t length) {
        while (length > 0) {
            const uint32_t room = Flash::kPageBytes - address % Flash::kPageBytes;
            const uint32_t chunk = length < room ? length : room;

            if (!flash.program(address, data, static_cast<uint16_t>(chunk)) || !waitIdle(flash, kProgramTimeoutUs)) {
                return false;
            }

            address += chunk;
            data += chunk;
            length -= chunk;
        }

        return true;
    }

} // namespace

config::Outcome config::Store::load(Flash& flash, Slot* slots, uint8_t count) {
    detach();

    flash_ = &flash;
    slots_ = slots;
    count_ = count;

    for (uint8_t index = 0; index < count_; index++) {
        slots_[index].source = Source::kMissing;
    }

    // A warm restart could find the flash busy with an erase
    if (!waitIdle(flash, kBlockEraseTimeoutUs)) {
        return Outcome::kUnreadable;
    }

    uint16_t live_bytes = 0;
    bool refused = false;

    for (uint32_t copy = 0; copy < kCopies; copy++) {
        const uint32_t address = flashmap::kConfigBase + copy * Flash::kSectorBytes;

        ImageHeader header;

        if (!flash.read(address, reinterpret_cast<uint8_t*>(&header), sizeof(header))) {
            refused = true;
            continue;
        }

        // An erased sector reads as all ones
        if (header.magic != kMagic) {
            continue;
        }

        if (header.crc != imageCrc(header) || header.bytes > kMaxImageBytes) {
            refused = true;
            continue;
        }

        if (!live_ || header.sequence > sequence_) {
            live_ = true;
            live_address_ = address;
            live_bytes = header.bytes;
            sequence_ = header.sequence;
        }
    }

    if (!live_) {
        return refused ? Outcome::kUnreadable : Outcome::kEmpty;
    }

    readRecords(live_address_, live_bytes);

    return Outcome::kLoaded;
}

bool config::Store::save() {
    if (flash_ == nullptr) {
        return false;
    }

    uint32_t image_bytes = 0;

    for (uint8_t index = 0; index < count_; index++) {
        if (slots_[index].source != Source::kMissing) {
            image_bytes += sizeof(RecordHeader) + slots_[index].bytes;
        }
    }

    if (image_bytes > kMaxImageBytes) {
        return false;
    }

    const uint32_t reservation = kCopies * Flash::kSectorBytes;
    const uint32_t target = live_ ? flashmap::kConfigBase + (live_address_ - flashmap::kConfigBase + Flash::kSectorBytes) % reservation : flashmap::kConfigBase;

    if (!waitIdle(*flash_, kBlockEraseTimeoutUs) || !flash_->eraseSector(target) || !waitIdle(*flash_, kEraseTimeoutUs)) {
        return false;
    }

    uint32_t address = target + kImageOffset;

    for (uint8_t index = 0; index < count_; index++) {
        const Slot& slot = slots_[index];

        if (slot.source == Source::kMissing) {
            continue;
        }

        const uint8_t* const figures = static_cast<const uint8_t*>(slot.data);

        RecordHeader header = {};
        header.id = static_cast<uint16_t>(slot.id);
        header.version = slot.version;
        header.bytes = slot.bytes;
        header.source = static_cast<uint8_t>(slot.source);
        header.crc = ~crcUpdate(recordCrc(header), figures, slot.bytes);

        if (!programSpan(*flash_, address, reinterpret_cast<const uint8_t*>(&header), sizeof(header)) || !programSpan(*flash_, address + sizeof(header), figures, slot.bytes)) {
            return false;
        }

        // Read back to ensure the write was accepted before promoting it
        uint32_t crc = recordCrc(header);

        if (!readInto(address + sizeof(header), nullptr, slot.bytes, crc) || ~crc != header.crc) {
            return false;
        }

        address += sizeof(header) + slot.bytes;
    }

    ImageHeader image = {};
    image.magic = kMagic;
    image.sequence = sequence_ + 1;
    image.bytes = static_cast<uint16_t>(image_bytes);
    image.crc = imageCrc(image);

    if (!programSpan(*flash_, target, reinterpret_cast<const uint8_t*>(&image), sizeof(image))) {
        return false;
    }

    ImageHeader stored;

    if (!flash_->read(target, reinterpret_cast<uint8_t*>(&stored), sizeof(stored)) || memcmp(&stored, &image, sizeof(image)) != 0) {
        return false;
    }

    live_address_ = target;
    sequence_ = image.sequence;
    live_ = true;

    return true;
}

void config::Store::detach() {
    flash_ = nullptr;
    slots_ = nullptr;
    count_ = 0;
    live_address_ = 0;
    sequence_ = 0;
    live_ = false;
}

void config::Store::readRecords(uint32_t address, uint16_t image_bytes) {
    uint32_t offset = 0;

    while (offset + sizeof(RecordHeader) <= image_bytes) {
        RecordHeader header;

        // Nothing past a header that will not read can be found
        if (!flash_->read(address + kImageOffset + offset, reinterpret_cast<uint8_t*>(&header), sizeof(header))) {
            return;
        }

        const uint32_t figures = address + kImageOffset + offset + sizeof(header);
        offset += sizeof(header);

        if (header.bytes > image_bytes - offset) {
            return;
        }

        offset += header.bytes;

        Slot* const slot = find(header.id);

        if (slot == nullptr || header.version != slot->version || header.bytes != slot->bytes) {
            continue;
        }

        uint32_t crc = recordCrc(header);

        if (readInto(figures, static_cast<uint8_t*>(slot->data), header.bytes, crc) && ~crc == header.crc) {
            slot->source = static_cast<Source>(header.source);
        }
    }
}

config::Slot* config::Store::find(uint16_t id) const {
    for (uint8_t index = 0; index < count_; index++) {
        if (static_cast<uint16_t>(slots_[index].id) == id) {
            return &slots_[index];
        }
    }

    return nullptr;
}

bool config::Store::readInto(uint32_t address, uint8_t* data, uint32_t length, uint32_t& crc) {
    uint8_t scratch[kReadChunkBytes];

    for (uint32_t offset = 0; offset < length; offset += kReadChunkBytes) {
        const uint32_t remaining = length - offset;
        const uint16_t chunk_bytes = static_cast<uint16_t>(remaining < kReadChunkBytes ? remaining : kReadChunkBytes);
        uint8_t* const chunk = data != nullptr ? data + offset : scratch;

        if (!flash_->read(address + offset, chunk, chunk_bytes)) {
            return false;
        }

        crc = crcUpdate(crc, chunk, chunk_bytes);
    }

    return true;
}
