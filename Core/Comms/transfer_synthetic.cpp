/**
 * @file transfer_synthetic.cpp
 * @brief Test data for the comms transfer
 */
#include "transfer_synthetic.h"

#include "clock.h"

namespace {

    constexpr uint8_t kErased = 0xFF;

    // Compared a slice at a time
    constexpr uint32_t kCompareBytes = 64;

    // Apply murmur3 finaliser
    uint32_t mix(uint32_t value) {
        value ^= value >> 16;
        value *= 0x85EBCA6Bu;
        value ^= value >> 13;
        value *= 0xC2B2AE35u;
        value ^= value >> 16;
        return value;
    }

    uint32_t word(uint32_t seed, uint64_t index) {
        return mix(static_cast<uint32_t>(index) ^ mix(static_cast<uint32_t>(index >> 32) ^ (seed * 0x9E3779B9u)));
    }

} // namespace

void transfer::Pattern::configure(uint32_t seed, uint32_t blank_every) {
    seed_ = seed;
    blank_every_ = blank_every;
}

void transfer::Pattern::fill(uint64_t offset, uint8_t* data, uint32_t length) const {
    uint64_t cached_index = ~0ull;
    uint32_t cached_word = 0;

    for (uint32_t index = 0; index < length; index++) {
        const uint64_t at = offset + index;

        if (blank(static_cast<uint32_t>(at / kBlockBytes))) {
            data[index] = kErased;
            continue;
        }

        // Each word gives four bytes, low byte first
        const uint64_t word_index = at / 4;

        if (word_index != cached_index) {
            cached_index = word_index;
            cached_word = word(seed_, word_index);
        }

        data[index] = static_cast<uint8_t>(cached_word >> (8 * (at % 4)));
    }
}

bool transfer::Pattern::blank(uint32_t block) const {
    return blank_every_ != 0 && (block + 1) % blank_every_ == 0;
}

transfer::SyntheticSource::SyntheticSource(uint32_t seed, uint64_t size_bytes)
    : size_(size_bytes),
      seed_(seed) {
    pattern_.configure(seed_, 0);
}

void transfer::SyntheticSource::setSize(uint64_t size_bytes) {
    size_ = size_bytes;
}

void transfer::SyntheticSource::setBlankEvery(uint32_t blank_every) {
    pattern_.configure(seed_, blank_every);
}

uint64_t transfer::SyntheticSource::sizeBytes() const {
    return size_;
}

bool transfer::SyntheticSource::read(uint64_t offset, uint8_t* data, uint32_t length) {
    if (offset + length > size_) {
        return false;
    }

    pattern_.fill(offset, data, length);
    return true;
}

void transfer::ValidatingSink::setBlankEvery(uint32_t blank_every) {
    blank_every_ = blank_every;
}

void transfer::ValidatingSink::setBusyUs(uint32_t busy_us) {
    busy_us_ = busy_us;
}

bool transfer::ValidatingSink::begin(uint8_t source, uint64_t size_bytes) {
    pattern_.configure(source, blank_every_);
    stats_ = {};
    size_ = size_bytes;
    next_block_ = 0;
    busy_until_us_ = 0;
    return true;
}

bool transfer::ValidatingSink::busy() {
    return clock::micros64() < busy_until_us_;
}

bool transfer::ValidatingSink::write(uint32_t block, const uint8_t* data, uint32_t length) {
    if (block != next_block_) {
        stats_.out_of_order++;
    }

    next_block_ = block + 1;

    const uint64_t offset = static_cast<uint64_t>(block) * kBlockBytes;
    const uint64_t remaining = offset < size_ ? size_ - offset : 0;
    const uint32_t expected_length = remaining < kBlockBytes ? static_cast<uint32_t>(remaining) : kBlockBytes;

    uint32_t wrong = 0;

    for (uint32_t done = 0; done < length; done += kCompareBytes) {
        const uint32_t slice = length - done < kCompareBytes ? length - done : kCompareBytes;
        uint8_t expected[kCompareBytes];

        pattern_.fill(offset + done, expected, slice);

        for (uint32_t index = 0; index < slice; index++) {
            if (data[done + index] != expected[index]) {
                wrong++;
            }
        }
    }

    if (wrong > 0 || length != expected_length) {
        stats_.mismatched_blocks++;
    }

    stats_.mismatched_bytes += wrong;
    stats_.bytes += length;
    stats_.blocks++;

    busy_until_us_ = clock::micros64() + busy_us_;
    return true;
}

void transfer::ValidatingSink::finish(bool complete) {
    stats_.finished = true;
    stats_.complete = complete;
}

const transfer::ValidatingSink::Stats& transfer::ValidatingSink::stats() const {
    return stats_;
}
