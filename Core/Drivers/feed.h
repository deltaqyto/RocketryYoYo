/**
 * @file feed.h
 * @brief Memory based ring buffers
 */
#pragma once

#include <stdint.h>

/*
 * Every item is numbered by the push that added it, from 0.
 * Use Cursors to maintain placement on the rings
 * No asynch usage.
 */

/// The latest Depth items pushed
template <typename T, uint16_t Depth>
class Feed {
public:
    static_assert(Depth > 0, "Feed needs room for at least one item");

    using Item = T;

    void push(const T& item) {
        items_[pushed_ % Depth] = item;
        pushed_++;
    }

    /// Number of the oldest item held
    uint32_t oldest() const {
        return pushed_ > Depth ? pushed_ - Depth : 0;
    }

    /// Number the next push takes
    uint32_t end() const {
        return pushed_;
    }

    /// Item by number. Only valid from oldest() up to end()
    const T& at(uint32_t number) const {
        return items_[number % Depth];
    }

private:
    T items_[Depth] = {};

    // Numbers are compared assuming this never wraps, which takes 2^32 pushes
    uint32_t pushed_ = 0;
};

/// Cursor for a Feed
template <typename Source>
class Cursor {
public:
    using Item = typename Source::Item;

    explicit Cursor(const Source& source)
        : source_(source),
          next_(source.end()) {
    }

    /// Oldest unread item. False if none
    bool next(Item& out) {
        catchUp();

        if (next_ >= source_.end()) {
            return false;
        }

        out = source_.at(next_);
        next_++;

        return true;
    }

    /// Newest item, skipping anything unread. False if none
    bool latest(Item& out) {
        if (next_ >= source_.end()) {
            return false;
        }

        // Skipped on purpose, so not counted as missed
        next_ = source_.end();
        out = source_.at(next_ - 1);

        return true;
    }

    /// Unread items still held
    uint32_t pending() const {
        const uint32_t first = next_ > source_.oldest() ? next_ : source_.oldest();

        return source_.end() - first;
    }

    /// Back to the oldest item held
    void rewind() {
        next_ = source_.oldest();
    }

    /// Past every item held, so only later pushes are seen
    void skip() {
        next_ = source_.end();
    }

    /// Items overwritten before this cursor reached them, since the last call
    uint32_t takeMissed() {
        catchUp();

        const uint32_t missed = missed_;
        missed_ = 0;

        return missed;
    }

private:
    /// Move past overwritten items, counting them
    void catchUp() {
        const uint32_t first = source_.oldest();

        if (next_ < first) {
            missed_ += first - next_;
            next_ = first;
        }
    }

    const Source& source_;
    uint32_t next_;
    uint32_t missed_ = 0;
};
