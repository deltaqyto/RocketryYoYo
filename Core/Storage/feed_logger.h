/**
 * @file feed_logger.h
 * @brief Logger variant for packing feeds
 */
#pragma once

#include "feed.h"
#include "log_head.h"
#include "log_packers.h"

namespace flightlog {

    /// Source is any Feed, where the item has pack() and .time_ticks
    template <typename Source>
    class FeedLogger : public Logger {
    public:
        explicit FeedLogger(const Source& source)
            : cursor_(source) {
        }

        void begin(Start start) override {
            if (start == Start::kOldest) {
                cursor_.rewind();
            } else {
                cursor_.skip();
            }
        }

        Result emit(Packet& out) override {
            typename Source::Item item = {};

            if (!cursor_.next(item)) {
                return Result::kSkipped;
            }

            out.set(pack(item), item.time_ticks);
            out.missed = cursor_.takeMissed();

            return cursor_.pending() > 0 ? Result::kMore : Result::kEmitted;
        }

    private:
        Cursor<Source> cursor_;
    };

} // namespace flightlog
