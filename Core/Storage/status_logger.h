/**
 * @file status_logger.h
 * @brief Logger for device status changes
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "clock.h"
#include "hardware.h"
#include "log_head.h"
#include "log_records.h"

namespace flightlog {

    /// Logs on all status changes for subsystems, as well as once for each on startup
    template <size_t Count>
    class StatusLogger : public Logger {
    public:
        explicit StatusLogger(const hardware::Subsystem (&subsystems)[Count])
            : subsystems_(subsystems) {
        }

        void begin(Start) override {
            for (size_t index = 0; index < Count; index++) {
                logged_[index] = kUnlogged;
            }
        }

        Result emit(Packet& out) override {
            size_t index = 0;

            while (index < Count && current(index) == logged_[index]) {
                index++;
            }

            if (index == Count) {
                return Result::kSkipped;
            }

            DeviceChange change = {};
            change.subsystem = static_cast<uint8_t>(subsystems_[index]);
            change.status = current(index);

            out.set(change, clock::ticks64());
            logged_[index] = change.status;

            for (index++; index < Count; index++) {
                if (current(index) != logged_[index]) {
                    return Result::kMore;
                }
            }

            return Result::kEmitted;
        }

    private:
        // No DeviceStatus has this code, so every subsystem is logged on the first turn
        static constexpr uint8_t kUnlogged = 0xFF;

        uint8_t current(size_t index) const {
            return static_cast<uint8_t>(hardware::status(subsystems_[index]));
        }

        const hardware::Subsystem (&subsystems_)[Count];
        uint8_t logged_[Count] = {};
    };

} // namespace flightlog
