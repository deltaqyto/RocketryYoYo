/**
 * @file plane_fit.cpp
 * @brief Least squares plane through measured vectors, with a free offset from origin
 */
#include "plane_fit.h"

#include <math.h>

#include "symmetric_eigen.h"

/*
 * The normal is the direction the points vary least along: the eigenvector of their covariance with the smallest eigenvalue.
 * That eigenvalue is the mean squared distance from the plane, and the middle one is the mean squared spread across its narrowest direction within the plane.
 */

namespace {

    constexpr uint8_t kAxes = 3;

} // namespace

void calibration::fits::PlaneFit::reset() {
    for (uint8_t i = 0; i < kAxes; i++) {
        origin_[i] = 0.0;
        sum_[i] = 0.0;

        for (uint8_t j = 0; j < kAxes; j++) {
            sum_outer_[i][j] = 0.0;
        }
    }

    count_ = 0;
    residual_ = 0.0f;
    spread_ = 0.0f;
}

void calibration::fits::PlaneFit::add(Vec3 point) {
    const double p[kAxes] = {static_cast<double>(point.x), static_cast<double>(point.y), static_cast<double>(point.z)};

    // Taken about the first point to keep squares small
    if (count_ == 0) {
        for (uint8_t i = 0; i < kAxes; i++) {
            origin_[i] = p[i];
        }
    }

    double d[kAxes];

    for (uint8_t i = 0; i < kAxes; i++) {
        d[i] = p[i] - origin_[i];
        sum_[i] += d[i];
    }

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = i; j < kAxes; j++) {
            sum_outer_[i][j] += d[i] * d[j];
        }
    }

    count_++;
}

uint32_t calibration::fits::PlaneFit::count() const {
    return count_;
}

bool calibration::fits::PlaneFit::solve(Vec3& normal) const {
    if (count_ < 3) {
        return false;
    }

    const double count = static_cast<double>(count_);
    double covariance[kAxes][kAxes];

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            const double outer = i <= j ? sum_outer_[i][j] : sum_outer_[j][i];

            covariance[i][j] = outer / count - (sum_[i] / count) * (sum_[j] / count);
        }
    }

    double values[kAxes];
    double vectors[kAxes][kAxes];

    symmetricEigen(covariance, values, vectors);

    uint8_t low = 0;
    uint8_t high = 0;

    for (uint8_t i = 1; i < kAxes; i++) {
        low = values[i] < values[low] ? i : low;
        high = values[i] > values[high] ? i : high;
    }

    if (low == high) {
        return false;
    }

    const uint8_t middle = static_cast<uint8_t>(kAxes - low - high);
    const double off_plane = fmax(values[low], 0.0);
    const double across_plane = values[middle];

    // Points along a line leave the plane free to turn about it
    if (!(across_plane > off_plane)) {
        return false;
    }

    residual_ = static_cast<float>(sqrt(off_plane));
    spread_ = static_cast<float>(sqrt(across_plane));
    normal = {static_cast<float>(vectors[0][low]), static_cast<float>(vectors[1][low]), static_cast<float>(vectors[2][low])};

    return true;
}

float calibration::fits::PlaneFit::residual() const {
    return residual_;
}

float calibration::fits::PlaneFit::spread() const {
    return spread_;
}
