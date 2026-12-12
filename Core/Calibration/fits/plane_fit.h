/**
 * @file plane_fit.h
 * @brief Least squares plane through measured vectors with a free offset from origin
 */
#pragma once

#include <stdint.h>

#include "math_types.h"

namespace calibration::fits {

    /// Keeps running sums only
    class PlaneFit {
    public:
        void reset();

        void add(Vec3 point);

        uint32_t count() const;

        /// Unit normal of the plane, of either sign. False if the points do not spread across a plane
        bool solve(Vec3& normal) const;

        /// RMS distance of the points from the plane, as of the last solve
        float residual() const;

        /// RMS spread of the points along their narrowest direction within the plane, as of the last solve
        float spread() const;

    private:
        double origin_[3] = {};
        double sum_[3] = {};

        // Upper triangle
        double sum_outer_[3][3] = {};

        uint32_t count_ = 0;

        mutable float residual_ = 0.0f;
        mutable float spread_ = 0.0f;
    };

} // namespace calibration::fits
