/**
 * @file state_feed_logger.h
 * @brief Logger variant for feeds whose newest item describes the current state
 */
#pragma once

#include "feed.h"
#include "log_head.h"
#include "log_packers.h"

namespace flightlog {

    /// FeedLogger that also logs the newest item held at begin(kNewest). Source is any Feed, where the item has pack() and .time_ticks
    template <typename Source>
    class StateFeedLogger : public Logger {
    public:
        explicit StateFeedLogger(const Source& source)
            : cursor_(source) {
        }

        void begin(Start start) override {
            if (start == Start::kOldest) {
                cursor_.rewind();
                current_pending_ = false;
            } else {
                // kNewest start: current_ holds the feed's latest item and current_pending_ is set when latest() succeeds, so emit() yields that item first
                current_pending_ = cursor_.latest(current_);
            }
        }

        Result emit(Packet& out) override {
            typename Source::Item item = {};

            if (current_pending_) {
                item = current_;
                current_pending_ = false;
            } else if (!cursor_.next(item)) {
                return Result::kSkipped;
            }

            out.set(pack(item), item.time_ticks);
            out.missed = cursor_.takeMissed();

            return cursor_.pending() > 0 ? Result::kMore : Result::kEmitted;
        }

    private:
        Cursor<Source> cursor_;

        typename Source::Item current_ = {};
        bool current_pending_ = false;
    };

} // namespace flightlog
