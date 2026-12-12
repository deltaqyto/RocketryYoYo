/**
 * @file symmetric_eigen.cpp
 * @brief Eigen decomposition of a symmetric 3x3 matrix
 */
#include "symmetric_eigen.h"

#include <math.h>
#include <stdint.h>

namespace {

    constexpr uint8_t kAxes = 3;
    constexpr uint8_t kJacobiSweeps = 12;

} // namespace

void calibration::fits::symmetricEigen(double matrix[3][3], double values[3], double vectors[3][3]) {
    for (uint8_t i = 0; i < kAxes; i++) {
        for (uint8_t j = 0; j < kAxes; j++) {
            vectors[i][j] = i == j ? 1.0 : 0.0;
        }
    }

    for (uint8_t sweep = 0; sweep < kJacobiSweeps; sweep++) {
        for (uint8_t p = 0; p < kAxes - 1; p++) {
            for (uint8_t q = p + 1; q < kAxes; q++) {
                if (matrix[p][q] == 0.0) {
                    continue;
                }

                const double theta = (matrix[q][q] - matrix[p][p]) / (2.0 * matrix[p][q]);
                const double tangent = (theta >= 0.0 ? 1.0 : -1.0) / (fabs(theta) + sqrt(theta * theta + 1.0));
                const double cosine = 1.0 / sqrt(tangent * tangent + 1.0);
                const double sine = tangent * cosine;

                for (uint8_t k = 0; k < kAxes; k++) {
                    const double kp = matrix[k][p];
                    const double kq = matrix[k][q];

                    matrix[k][p] = cosine * kp - sine * kq;
                    matrix[k][q] = sine * kp + cosine * kq;
                }

                for (uint8_t k = 0; k < kAxes; k++) {
                    const double pk = matrix[p][k];
                    const double qk = matrix[q][k];

                    matrix[p][k] = cosine * pk - sine * qk;
                    matrix[q][k] = sine * pk + cosine * qk;
                }

                for (uint8_t k = 0; k < kAxes; k++) {
                    const double kp = vectors[k][p];
                    const double kq = vectors[k][q];

                    vectors[k][p] = cosine * kp - sine * kq;
                    vectors[k][q] = sine * kp + cosine * kq;
                }
            }
        }
    }

    for (uint8_t i = 0; i < kAxes; i++) {
        values[i] = matrix[i][i];
    }
}
