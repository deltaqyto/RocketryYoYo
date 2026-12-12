/**
 * @file symmetric_eigen.h
 * @brief Eigen decomposition of a symmetric 3x3 matrix
 */
#pragma once

namespace calibration::fits {

    /// Eigenvalues and column eigenvectors, by Jacobi rotation. Destroys matrix. Values are unsorted
    void symmetricEigen(double matrix[3][3], double values[3], double vectors[3][3]);

} // namespace calibration::fits
