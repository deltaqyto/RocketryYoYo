/**
 * @file ellipsoid_fit.cpp
 * @brief Least squares fit of an ellipsoid through measured vectors
 */
#include "ellipsoid_fit.h"

#include <math.h>

#include "symmetric_eigen.h"

/*
 * Written by claude
 * Points are divided by the expected radius first, then fitted as x'Ax + 2b'x + d = 0 with the trace of A held at 3, which leaves nine terms and is linear in them.
 * Fixing the trace keeps the fit solvable whatever the offset, and hard iron can reach several times the radius.
 * Rearranged about its centre c = -inv(A)b that reads (x - c)'S(x - c) = 1 with S = A / (c'Ac - d), and the symmetric square root of S is what maps the ellipsoid onto the unit sphere.
 * The symmetric root adds no rotation, so a corrected axis stays as close to its sensor axis as the distortion allows.
 */

namespace {

    constexpr uint8_t kAxes = 3;

    // Double throughout. Terms run from fourth powers of the point down to ones, which leaves too little of a float's precision
    constexpr double kPivotFloor = 1e-12;

    // Largest axis over smallest. A real sensor or install is nowhere near this, so anything past it is a fit that went wrong
    constexpr double kMaxAxisRatio = 2.0;

    /// Solve by Cholesky. False if not positive definite. Only the upper triangle of matrix is read
    template <uint8_t N>
    bool choleskySolve(const double (&matrix)[N][N], const double (&right)[N], double (&out)[N]) {
        double lower[N][N] = {};

        for (uint8_t row = 0; row < N; row++) {
            for (uint8_t column = 0; column <= row; column++) {
                double sum = matrix[column][row];

                for (uint8_t k = 0; k < column; k++) {
                    sum -= lower[row][k] * lower[column][k];
                }

                if (row == column) {
                    if (sum <= kPivotFloor * matrix[row][row] || sum <= 0.0) {
                        return false;
                    }

                    lower[row][row] = sqrt(sum);
                } else {
                    lower[row][column] = sum / lower[column][column];
                }
            }
        }

        double middle[N] = {};

        for (uint8_t row = 0; row < N; row++) {
            double sum = right[row];

            for (uint8_t k = 0; k < row; k++) {
                sum -= lower[row][k] * middle[k];
            }

            middle[row] = sum / lower[row][row];
        }

        for (int8_t row = static_cast<int8_t>(N) - 1; row >= 0; row--) {
            double sum = middle[row];

            for (uint8_t k = static_cast<uint8_t>(row) + 1; k < N; k++) {
                sum -= lower[k][row] * out[k];
            }

            out[row] = sum / lower[row][row];
        }

        return true;
    }

} // namespace

void calibration::fits::EllipsoidFit::reset(float expected_radius) {
    for (uint8_t i = 0; i < kTerms; i++) {
        target_[i] = 0.0;

        for (uint8_t j = 0; j < kTerms; j++) {
            normal_[i][j] = 0.0;
        }
    }

    target_squared_ = 0.0;
    point_scale_ = 1.0 / static_cast<double>(expected_radius);
    count_ = 0;
    residual_ = 0.0f;
}

void calibration::fits::EllipsoidFit::add(Vec3 point) {
    const double x = static_cast<double>(point.x) * point_scale_;
    const double y = static_cast<double>(point.y) * point_scale_;
    const double z = static_cast<double>(point.z) * point_scale_;

    const double row[kTerms] = {x * x + y * y - 2.0 * z * z, x * x + z * z - 2.0 * y * y, 2.0 * x * y, 2.0 * x * z, 2.0 * y * z, 2.0 * x, 2.0 * y, 2.0 * z, 1.0};
    const double target = x * x + y * y + z * z;

    for (uint8_t i = 0; i < kTerms; i++) {
        target_[i] += row[i] * target;

        for (uint8_t j = i; j < kTerms; j++) {
            normal_[i][j] += row[i] * row[j];
        }
    }

    target_squared_ += target * target;
    count_++;
}

uint32_t calibration::fits::EllipsoidFit::count() const {
    return count_;
}

bool calibration::fits::EllipsoidFit::solve(float radius, Axes& out) const {
    double centre[kAxes];
    double scale[kAxes][kAxes];

    if (!fit(centre, scale)) {
        return false;
    }

    const double factor = static_cast<double>(radius) * point_scale_;

    out.bias = {static_cast<float>(centre[0] / point_scale_), static_cast<float>(centre[1] / point_scale_), static_cast<float>(centre[2] / point_scale_)};

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            out.scale.m[i][j] = static_cast<float>(scale[i][j] * factor);
        }
    }

    return true;
}

bool calibration::fits::EllipsoidFit::solveKeepingVolume(Axes& out) const {
    double centre[kAxes];
    double scale[kAxes][kAxes];

    if (!fit(centre, scale)) {
        return false;
    }

    const double determinant = scale[0][0] * (scale[1][1] * scale[2][2] - scale[1][2] * scale[2][1]) - scale[0][1] * (scale[1][0] * scale[2][2] - scale[1][2] * scale[2][0]) + scale[0][2] * (scale[1][0] * scale[2][1] - scale[1][1] * scale[2][0]);

    // Scaling by this leaves the determinant of the whole correction at one
    const double unit_volume = cbrt(1.0 / determinant);

    out.bias = {static_cast<float>(centre[0] / point_scale_), static_cast<float>(centre[1] / point_scale_), static_cast<float>(centre[2] / point_scale_)};

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            out.scale.m[i][j] = static_cast<float>(scale[i][j] * unit_volume);
        }
    }

    return true;
}

float calibration::fits::EllipsoidFit::residual() const {
    return residual_;
}

bool calibration::fits::EllipsoidFit::fit(double centre[3], double scale[3][3]) const {
    if (count_ < kTerms) {
        return false;
    }

    double terms[kTerms] = {};

    if (!choleskySolve<kTerms>(normal_, target_, terms)) {
        return false;
    }

    // Sum of (row'terms - target)^2 over the points, from the running sums
    double squared_error = target_squared_;

    for (uint8_t i = 0; i < kTerms; i++) {
        squared_error -= 2.0 * terms[i] * target_[i];
        squared_error += terms[i] * terms[i] * normal_[i][i];

        for (uint8_t j = i + 1; j < kTerms; j++) {
            squared_error += 2.0 * terms[i] * terms[j] * normal_[i][j];
        }
    }

    residual_ = static_cast<float>(sqrt(fabs(squared_error) / static_cast<double>(count_)));

    // Moving the fitted terms across to the left of target = row'terms gives A, b and d
    double quadratic[kAxes][kAxes] = {
        {1.0 - terms[0] - terms[1], -terms[2], -terms[3]},
        {-terms[2], 1.0 - terms[0] + 2.0 * terms[1], -terms[4]},
        {-terms[3], -terms[4], 1.0 + 2.0 * terms[0] - terms[1]},
    };

    const double linear[kAxes] = {-terms[5], -terms[6], -terms[7]};
    const double constant = -terms[8];

    double solved[kAxes] = {};

    if (!choleskySolve<kAxes>(quadratic, linear, solved)) {
        return false;
    }

    // c'Ac - d, where c'Ac is b'inv(A)b
    double norm = -constant;

    for (uint8_t i = 0; i < kAxes; i++) {
        centre[i] = -solved[i];
        norm += linear[i] * solved[i];
    }

    if (norm <= 0.0) {
        return false;
    }

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            quadratic[i][j] /= norm;
        }
    }

    double values[kAxes];
    double vectors[kAxes][kAxes];

    symmetricEigen(quadratic, values, vectors);

    double smallest = values[0];
    double largest = values[0];

    for (uint8_t i = 1; i < kAxes; i++) {
        smallest = values[i] < smallest ? values[i] : smallest;
        largest = values[i] > largest ? values[i] : largest;
    }

    // These are of the squared scale
    if (smallest <= 0.0 || largest > smallest * kMaxAxisRatio * kMaxAxisRatio) {
        return false;
    }

    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            double sum = 0.0;

            for (uint8_t k = 0; k < kAxes; k++) {
                sum += vectors[i][k] * sqrt(values[k]) * vectors[j][k];
            }

            scale[i][j] = sum;
        }
    }

    return true;
}
