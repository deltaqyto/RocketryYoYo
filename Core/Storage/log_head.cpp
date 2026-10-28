/**
 * @file log_head.cpp
 * @brief Logging unit manager
 */
#include "log_head.h"

#include "clock.h"

flightlog::Head::Head(Store& store, uint16_t backfill_free_pages)
    : store_(store),
      backfill_free_pages_(backfill_free_pages) {
}

bool flightlog::Head::add(Logger& logger) {
    if (count_ == kMaxLoggers) {
        return false;
    }

    slots_[count_] = {&logger, 0, 0, false};
    count_++;

    if (started_) {
        logger.begin(Logger::Start::kNewest);
    }

    return true;
}

bool flightlog::Head::backfill(Logger& logger, uint32_t count) {
    if (count_ == kMaxLoggers) {
        return false;
    }

    slots_[count_] = {&logger, next_id_, next_id_ + count, true};
    count_++;

    next_id_ += count;
    logger.begin(Logger::Start::kOldest);

    return true;
}

void flightlog::Head::start() {
    if (started_) {
        return;
    }

    for (uint8_t index = 0; index < count_; index++) {
        if (!slots_[index].backfill) {
            slots_[index].logger->begin(Logger::Start::kNewest);
        }
    }

    first_ = 0;
    started_ = true;
}

void flightlog::Head::stop() {
    started_ = false;
}

bool flightlog::Head::started() const {
    return started_;
}

void flightlog::Head::update(const clock::Tick&, uint64_t deadline_ticks) {
    store_.update();

    if (!started_) {
        return;
    }

    bool more[kMaxLoggers] = {};
    bool any_more = false;

    for (uint8_t index = 0; index < count_; index++) {
        more[index] = !slots_[index].backfill;
        any_more = any_more || more[index];
    }

    // Repeat until exhaustion or timeout
    while (any_more) {
        any_more = false;

        for (uint8_t step = 0; step < count_; step++) {
            const uint8_t index = static_cast<uint8_t>((first_ + step) % count_);

            if (!more[index]) {
                continue;
            }

            // Out of pages, so the next pass starts from this logger
            if (!room(false)) {
                first_ = index;
                return;
            }

            // Run turn before deadline check, so at least one turn runs each loop
            const Logger::Result result = turn(slots_[index]);

            more[index] = result == Logger::Result::kMore;
            any_more = any_more || more[index];

            // Check if deadline is exceeded.
            if (result != Logger::Result::kSkipped && clock::ticks64() >= deadline_ticks) {
                first_ = static_cast<uint8_t>((index + 1) % count_);
                return;
            }
        }
    }

    bool backfilling = true;

    while (backfilling && clock::ticks64() < deadline_ticks) {
        backfilling = false;

        for (uint8_t index = 0; index < count_ && room(true); index++) {
            Slot& slot = slots_[index];

            if (slot.backfill && slot.next_id < slot.end_id && turn(slot) != Logger::Result::kSkipped) {
                backfilling = true;
            }
        }
    }
}

uint32_t flightlog::Head::missed() const {
    return missed_;
}

flightlog::Logger::Result flightlog::Head::turn(Slot& slot) {
    packet_.missed = 0;

    const Logger::Result result = slot.logger->emit(packet_);

    if (result == Logger::Result::kSkipped) {
        return result;
    }

    uint32_t& next_id = slot.backfill ? slot.next_id : next_id_;

    // Consume an id for each missed packet to make them evident in the log
    next_id += packet_.missed;
    missed_ += packet_.missed;

    // Past the end of its block the id would collide with a live one
    if (slot.backfill && next_id >= slot.end_id) {
        return Logger::Result::kSkipped;
    }

    const RecordId id = static_cast<RecordId>(next_id);
    next_id++;

    store_.append(packet_.type, id, packet_.payload, packet_.length, packet_.time_ticks);

    return result;
}

bool flightlog::Head::room(bool backfill) const {
    const uint16_t free_pages = store_.freePages();

    // A logger left without a turn keeps its place and catches up later, while a packet the store refuses is gone
    return backfill ? free_pages > backfill_free_pages_ : free_pages > 0;
}
