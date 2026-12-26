/**
 * @file config_access.cpp
 * @brief Record-level access to the live configuration
 */
#include "config_access.h"

#include <string.h>

namespace {

    config::Store* g_store = nullptr;

    constexpr uint32_t kCrcSeed = 0xFFFFFFFFu;

    /// Reflected 0xEDB88320, as per zlib
    uint32_t crcUpdate(uint32_t crc, const uint8_t* data, uint32_t length) {
        for (uint32_t index = 0; index < length; index++) {
            crc ^= data[index];

            for (uint8_t bit = 0; bit < 8; bit++) {
                crc = (crc >> 1) ^ ((crc & 1u) != 0 ? 0xEDB88320u : 0u);
            }
        }

        return crc;
    }

    uint32_t recordHeaderCrc(config::RecordHeader header) {
        header.crc = 0;
        return crcUpdate(kCrcSeed, reinterpret_cast<const uint8_t*>(&header), sizeof(header));
    }

    uint32_t slotCrc(const config::Slot& slot) {
        config::RecordHeader header = {};
        header.id = static_cast<uint16_t>(slot.id);
        header.version = slot.version;
        header.bytes = slot.bytes;
        header.source = static_cast<uint8_t>(slot.source);

        return ~crcUpdate(recordHeaderCrc(header), static_cast<const uint8_t*>(slot.data), slot.bytes);
    }

    /// Slot holding id, or null. Null while unbound
    config::Slot* slotOf(uint16_t id) {
        return g_store != nullptr ? g_store->find(id) : nullptr;
    }

} // namespace

void config::bindStore(Store& store) {
    g_store = &store;
}

uint8_t config::recordCount() {
    return g_store != nullptr ? g_store->slotCount() : 0;
}

config::RecordId config::recordIdAt(uint8_t index) {
    if (g_store == nullptr || index >= g_store->slotCount()) {
        return static_cast<RecordId>(0);
    }

    return g_store->slots()[index].id;
}

bool config::get(RecordId id, RecordInfo& out) {
    config::Slot* const slot = slotOf(static_cast<uint16_t>(id));

    if (slot == nullptr || slot->source == Source::kMissing) {
        return false;
    }

    out.id = static_cast<uint16_t>(slot->id);
    out.version = slot->version;
    out.source = slot->source;
    out.bytes = slot->bytes;
    out.crc = slotCrc(*slot);
    out.data = static_cast<const uint8_t*>(slot->data);

    return true;
}

bool config::setStaged(RecordId id, uint8_t version, Source source, const uint8_t* data, uint16_t bytes, uint32_t& sequenceOut) {
    // Other sources are not useful to set over ground protocol
    if (source != Source::kMeasured && source != Source::kUnity) {
        return false;
    }

    config::Slot* const slot = slotOf(static_cast<uint16_t>(id));

    if (slot == nullptr || data == nullptr || version != slot->version || bytes != slot->bytes) {
        return false;
    }

    memcpy(slot->data, data, bytes);

    slot->source = source;

    if (!g_store->save()) {
        return false;
    }

    sequenceOut = g_store->sequence();

    return true;
}
