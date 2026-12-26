/**
 * @file time_fit.cpp
 * @brief Straight line fit of the local tick against GPS time
 */
#include "time_fit.h"

#include <math.h>

#include "clock.h"

namespace {

    /// Residual gate on an incoming edge
    constexpr double kGateNs = 100000.0;

} // namespace

namespace timefit {

    bool Fit::add(const Edge& edge) {
        if (valid_) {
            const double predicted_ns = static_cast<double>(origin_.epoch_ns) + ns_per_tick_ * static_cast<double>(edge.time_ticks - origin_.time_ticks);
            const double residual_ns = static_cast<double>(edge.epoch_ns) - predicted_ns;
            if (fabs(residual_ns) > kGateNs) {
                return false;
            }
        }

        const uint8_t slot = (held_ < kWindowEdges) ? static_cast<uint8_t>((oldest_ + held_) % kWindowEdges) : oldest_;
        window_[slot] = edge;

        if (held_ < kWindowEdges) {
            held_++;
        } else {
            oldest_ = static_cast<uint8_t>((oldest_ + 1) % kWindowEdges);
        }

        refit();
        return true;
    }

    void Fit::reset() {
        oldest_ = 0;
        held_ = 0;
        origin_ = {};
        ns_per_tick_ = 0.0;
        residual_ns_ = 0.0f;
        valid_ = false;
    }

    bool Fit::valid() const {
        return valid_;
    }

    uint64_t Fit::epochAt(uint64_t time_ticks) const {
        const double offset_ns = ns_per_tick_ * static_cast<double>(time_ticks - origin_.time_ticks);
        return static_cast<uint64_t>(static_cast<double>(origin_.epoch_ns) + offset_ns);
    }

    float Fit::ratePpm() const {
        if (!valid_) {
            return 0.0f;
        }

        // Ticks accrued per second of GPS time, against the counter's nominal rate
        const double ticks_per_second = 1.0e9 / ns_per_tick_;
        const double nominal = static_cast<double>(clock::kTicksPerSecond);
        return static_cast<float>((ticks_per_second - nominal) / nominal * 1.0e6);
    }

    float Fit::residualNs() const {
        return residual_ns_;
    }

    uint64_t Fit::age(uint64_t time_ticks) const {
        return time_ticks - origin_.time_ticks;
    }

    uint8_t Fit::edges() const {
        return held_;
    }

    void Fit::refit() {
        valid_ = false;

        if (held_ < kMinimumEdges) {
            return;
        }

        const Edge base = window_[oldest_];
        double sum_x = 0.0;
        double sum_y = 0.0;
        double sum_xx = 0.0;
        double sum_xy = 0.0;

        for (uint8_t i = 0; i < held_; i++) {
            const Edge& edge = window_[(oldest_ + i) % kWindowEdges];
            const double x = static_cast<double>(edge.time_ticks - base.time_ticks);
            const double y = static_cast<double>(edge.epoch_ns - base.epoch_ns);
            sum_x += x;
            sum_y += y;
            sum_xx += x * x;
            sum_xy += x * y;
        }

        const double count = static_cast<double>(held_);
        const double cxx = count * sum_xx - sum_x * sum_x;
        const double cxy = count * sum_xy - sum_x * sum_y;

        if (cxx <= 0.0) {
            return;
        }

        const double slope = cxy / cxx;
        if (!(slope > 0.0)) {
            return;
        }

        ns_per_tick_ = slope;

        const double intercept = (sum_y - slope * sum_x) / count;

        const Edge& newest = window_[(oldest_ + held_ - 1) % kWindowEdges];
        const double newest_x = static_cast<double>(newest.time_ticks - base.time_ticks);
        const int64_t newest_delta_ns = static_cast<int64_t>(llround(intercept + slope * newest_x));

        origin_ = newest;
        origin_.epoch_ns = base.epoch_ns + static_cast<uint64_t>(newest_delta_ns);

        double residual_sum = 0.0;

        for (uint8_t i = 0; i < held_; i++) {
            const Edge& edge = window_[(oldest_ + i) % kWindowEdges];
            const double x = static_cast<double>(edge.time_ticks - base.time_ticks);
            const double y = static_cast<double>(edge.epoch_ns - base.epoch_ns);
            const double residual = y - (intercept + slope * x);
            residual_sum += residual * residual;
        }

        residual_ns_ = static_cast<float>(sqrt(residual_sum / count));

        valid_ = true;
    }

} // namespace timefit
