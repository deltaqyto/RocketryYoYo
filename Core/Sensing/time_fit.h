/**
 * @file time_fit.h
 * @brief Straight line fit of the local tick against GPS time
 */
#pragma once

#include <stdint.h>


namespace timefit {

    /// Number of edges to fit on (~= number of seconds in the window)
    inline constexpr uint8_t kWindowEdges = 24;

    /// Edges required to pass
    inline constexpr uint8_t kMinimumEdges = 4;

    /// One named time pulse edge
    struct Edge {
        uint64_t time_ticks; ///< Local tick the edge was captured at
        uint64_t epoch_ns; ///< GPS instant the edge opened, in nanoseconds on whatever epoch the caller carries
    };

    class Fit {
    public:
        /// Add an edge. An edge whose residual against the current line exceeds the gate is refused.
        bool add(const Edge& edge);

        /// Forget every edge. Call whenever the local tick may have stepped
        void reset();

        /// True once enough edges stand behind the line
        bool valid() const;

        /// GPS instant a local tick falls at. Meaningless until valid()
        uint64_t epochAt(uint64_t time_ticks) const;

        /// How far the local tick runs from GPS time, in parts per million, positive when it runs fast
        float ratePpm() const;

        /// RMS of the edges about the line, in nanoseconds, which is the figure a consumer gates on
        float residualNs() const;

        /// Ticks elapsed since the newest edge
        uint64_t age(uint64_t time_ticks) const;

        uint8_t edges() const;

    private:
        /// Retake the line over whatever the window holds
        void refit();

        Edge window_[kWindowEdges] = {};
        uint8_t oldest_ = 0;
        uint8_t held_ = 0;

        Edge origin_ = {};
        double ns_per_tick_ = 0.0;

        float residual_ns_ = 0.0f;
        bool valid_ = false;
    };

} // namespace timefit
