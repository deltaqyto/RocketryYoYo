/**
 * @file calibration_logger.h
 * @brief Logger to dump calibration records
 */
#pragma once

#include <string.h>

#include "calibration_set.h"
#include "clock.h"
#include "log_head.h"

namespace flightlog {

    /// Write the whole set on every startup
    class CalibrationLogger : public Logger {
    public:
        void begin(Start) override {
            index_ = 0;
            offset_ = 0;
        }

        Result emit(Packet& out) override {
            const uint8_t count = calibration::recordCount();

            while (index_ < count && calibration::recordAt(index_).source == config::Source::kMissing) {
                index_++;
            }

            if (index_ >= count) {
                return Result::kSkipped;
            }

            const config::Slot& slot = calibration::recordAt(index_);
            const uint16_t remaining = static_cast<uint16_t>(slot.bytes - offset_);
            const uint16_t length = remaining < CalibrationChunk::kFigureBytes ? remaining : CalibrationChunk::kFigureBytes;

            CalibrationChunk chunk = {};
            chunk.record = static_cast<uint16_t>(slot.id);
            chunk.version = slot.version;
            chunk.offset = offset_;
            chunk.record_bytes = slot.bytes;
            chunk.source = static_cast<uint8_t>(slot.source);
            memcpy(chunk.figures, static_cast<const uint8_t*>(slot.data) + offset_, length);

            out.set(chunk, clock::ticks64());
            out.missed = 0;

            offset_ = static_cast<uint16_t>(offset_ + length);

            if (offset_ >= slot.bytes) {
                index_++;
                offset_ = 0;
            }

            return index_ < count ? Result::kMore : Result::kEmitted;
        }

    private:
        uint16_t offset_ = 0;
        uint8_t index_ = 0;
    };

} // namespace flightlog
