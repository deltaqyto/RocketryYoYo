/**
 * @file line_fit.h
 * @brief Least squares straight lines through measured points
 */
#pragma once

#include <stdint.h>

namespace calibration::fits {

    /// Keeps running sums only
    template <uint8_t Outputs>
    class LineFit {
    public:
        void reset() {
            origin_ = 0.0;
            sum_x_ = 0.0;
            sum_xx_ = 0.0;

            for (uint8_t output = 0; output < Outputs; output++) {
                sum_y_[output] = 0.0;
                sum_xy_[output] = 0.0;
            }

            count_ = 0;
        }

        void add(double x, const double (&y)[Outputs]) {
            // Taken about the first x, to avoid large squares later on
            if (count_ == 0) {
                origin_ = x;
            }

            const double t = x - origin_;

            sum_x_ += t;
            sum_xx_ += t * t;

            for (uint8_t output = 0; output < Outputs; output++) {
                sum_y_[output] += y[output];
                sum_xy_[output] += t * y[output];
            }

            count_++;
        }

        uint32_t count() const {
            return count_;
        }

        /// Zero until a point has been added
        double meanX() const {
            return count_ > 0 ? origin_ + sum_x_ / static_cast<double>(count_) : 0.0;
        }

        /// Zero until a point has been added
        double meanY(uint8_t output) const {
            return count_ > 0 ? sum_y_[output] / static_cast<double>(count_) : 0.0;
        }

        /// The line runs through meanX() and meanY(). False unless x has varied
        bool slope(uint8_t output, double& out) const {
            const double count = static_cast<double>(count_);
            const double denominator = count * sum_xx_ - sum_x_ * sum_x_;

            if (count_ < 2 || !(denominator > 0.0)) {
                return false;
            }

            out = (count * sum_xy_[output] - sum_x_ * sum_y_[output]) / denominator;

            return true;
        }

    private:
        double origin_ = 0.0;
        double sum_x_ = 0.0;
        double sum_xx_ = 0.0;
        double sum_y_[Outputs] = {};
        double sum_xy_[Outputs] = {};
        uint32_t count_ = 0;
    };

} // namespace calibration::fits
