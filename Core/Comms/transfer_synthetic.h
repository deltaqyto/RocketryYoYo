/**
 * @file transfer_synthetic.h
 * @brief Test data for the comms transfer
 */
#pragma once

#include <stdint.h>

#include "transfer.h"

namespace transfer {

    /// Deterministic test pattern: each byte is a hash of its absolute offset and the seed, so independently generated blocks match
    class Pattern {
    public:
        /// blank_every 0 -> no blank blocks
        void configure(uint32_t seed, uint32_t blank_every);

        void fill(uint64_t offset, uint8_t* data, uint32_t length) const;

        /// True when (block + 1) % blank_every == 0
        bool blank(uint32_t block) const;

    private:
        uint32_t seed_ = 0;
        uint32_t blank_every_ = 0;
    };

    class SyntheticSource : public Source {
    public:
        SyntheticSource(uint32_t seed, uint64_t size_bytes);

        void setSize(uint64_t size_bytes);
        void setBlankEvery(uint32_t blank_every);

        uint64_t sizeBytes() const override;
        bool read(uint64_t offset, uint8_t* data, uint32_t length) override;

    private:
        Pattern pattern_;
        uint64_t size_;
        uint32_t seed_;
    };

    /// Checks each block against locally generated blocks
    class ValidatingSink : public Sink {
    public:
        struct Stats {
            uint64_t bytes;
            uint64_t mismatched_bytes;
            uint32_t blocks;
            uint32_t mismatched_blocks; ///< Count of blocks where any byte is wrong / wrong length
            uint32_t out_of_order;
            bool finished;
            bool complete;
        };

        void setBlankEvery(uint32_t blank_every);

        /// Simulate a slow medium, overrides busy() to remain high for specified time
        void setBusyUs(uint32_t busy_us);

        bool begin(uint8_t source, uint64_t size_bytes) override;
        bool busy() override;
        bool write(uint32_t block, const uint8_t* data, uint32_t length) override;
        void finish(bool complete) override;

        const Stats& stats() const;

    private:
        Pattern pattern_;
        Stats stats_ = {};
        uint64_t size_ = 0;
        uint64_t busy_until_us_ = 0;
        uint32_t next_block_ = 0;
        uint32_t blank_every_ = 0;
        uint32_t busy_us_ = 0;
    };

} // namespace transfer
