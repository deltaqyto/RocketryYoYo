/**
 * @file ellipsoid_fit.h
 * @brief Least squares fit of an ellipsoid through measured vectors
 */
#pragma once

#include <stdint.h>

#include "math_types.h"
#include "sensor_calibration.h"

namespace calibration::fits {

    class EllipsoidFit {
    public:
        /// Start again. expected_radius is the rough vector length, in the units of add()
        void reset(float expected_radius);

        void add(Vec3 point);

        uint32_t count() const;

        /// Correction mapping the points onto a sphere of that radius. False if the points do not pin down an ellipsoid
        bool solve(float radius, Axes& out) const;

        /// Like solve(), with the radius that keeps the ellipsoid's volume
        bool solveKeepingVolume(Axes& out) const;

        /// RMS of the algebraic residual left by the last solve. About twice the fractional radial error
        float residual() const;

    private:
        static constexpr uint8_t kTerms = 9;

        /// Fit the quadric and split it into a centre and a symmetric scale mapping onto the unit sphere
        bool fit(double centre[3], double scale[3][3]) const;

        // Upper triangle of the normal equations
        double normal_[kTerms][kTerms] = {};
        double target_[kTerms] = {};
        double target_squared_ = 0.0;

        double point_scale_ = 1.0;
        uint32_t count_ = 0;

        mutable float residual_ = 0.0f;
    };

} // namespace calibration::fits
