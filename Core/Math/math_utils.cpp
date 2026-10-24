/**
 * @file math_utils.cpp
 * @brief Vector and matrix algebra on the primitives in math_types.h
 */
#include "math_utils.h"

float wrapPi(float radians) {
    const float folded = fmodf(radians + kPi, kTwoPi);
    if (folded < 0.0f) {
        return folded + kPi;
    }
    return folded - kPi;
}

Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 out = {};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            out.m[row][col] = a.m[row][0] * b.m[0][col] + a.m[row][1] * b.m[1][col] + a.m[row][2] * b.m[2][col];
        }
    }
    return out;
}

Mat3 mat3::transpose(const Mat3& m) {
    Mat3 out = {};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            out.m[row][col] = m.m[col][row];
        }
    }
    return out;
}

float mat3::determinant(const Mat3& m) {
    return m.m[0][0] * (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1]) - m.m[0][1] * (m.m[1][0] * m.m[2][2] - m.m[1][2] * m.m[2][0]) + m.m[0][2] * (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]);
}

bool mat3::inverse(const Mat3& m, Mat3& out) {
    const float det = determinant(m);
    if (fabsf(det) < 1e-12f) {
        return false;
    }
    const float inv_det = 1.0f / det;

    // Adjugate, transposed in place by writing the cofactor of [row][col] to [col][row]
    out.m[0][0] = (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1]) * inv_det;
    out.m[0][1] = (m.m[0][2] * m.m[2][1] - m.m[0][1] * m.m[2][2]) * inv_det;
    out.m[0][2] = (m.m[0][1] * m.m[1][2] - m.m[0][2] * m.m[1][1]) * inv_det;
    out.m[1][0] = (m.m[1][2] * m.m[2][0] - m.m[1][0] * m.m[2][2]) * inv_det;
    out.m[1][1] = (m.m[0][0] * m.m[2][2] - m.m[0][2] * m.m[2][0]) * inv_det;
    out.m[1][2] = (m.m[0][2] * m.m[1][0] - m.m[0][0] * m.m[1][2]) * inv_det;
    out.m[2][0] = (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]) * inv_det;
    out.m[2][1] = (m.m[0][1] * m.m[2][0] - m.m[0][0] * m.m[2][1]) * inv_det;
    out.m[2][2] = (m.m[0][0] * m.m[1][1] - m.m[0][1] * m.m[1][0]) * inv_det;
    return true;
}

Mat3 mat3::orthonormalise(const Mat3& m) {
    const Vec3 x = vec3::normalise({m.m[0][0], m.m[1][0], m.m[2][0]});

    // Y keeps only the part of itself that X does not already account for, so the error is pushed onto the axes given later
    Vec3 y = {m.m[0][1], m.m[1][1], m.m[2][1]};
    y = vec3::normalise(y - x * vec3::dot(y, x));

    return fromAxes(x, y, vec3::cross(x, y));
}

Mat3 mat3::rotationX(float radians) {
    const float s = sinf(radians);
    const float c = cosf(radians);
    return {{{1.0f, 0.0f, 0.0f}, {0.0f, c, -s}, {0.0f, s, c}}};
}

Mat3 mat3::rotationY(float radians) {
    const float s = sinf(radians);
    const float c = cosf(radians);
    return {{{c, 0.0f, s}, {0.0f, 1.0f, 0.0f}, {-s, 0.0f, c}}};
}

Mat3 mat3::rotationZ(float radians) {
    const float s = sinf(radians);
    const float c = cosf(radians);
    return {{{c, -s, 0.0f}, {s, c, 0.0f}, {0.0f, 0.0f, 1.0f}}};
}

Mat3 mat3::fromAxisAngle(Vec3 axis, float radians) {
    const Vec3 u = vec3::normalise(axis);
    const float s = sinf(radians);
    const float c = cosf(radians);
    const float t = 1.0f - c;
    return {{
        {t * u.x * u.x + c, t * u.x * u.y - s * u.z, t * u.x * u.z + s * u.y},
        {t * u.x * u.y + s * u.z, t * u.y * u.y + c, t * u.y * u.z - s * u.x},
        {t * u.x * u.z - s * u.y, t * u.y * u.z + s * u.x, t * u.z * u.z + c},
    }};
}

Mat3 mat3::fromEuler(float roll_rad, float pitch_rad, float yaw_rad) {
    return rotationZ(yaw_rad) * rotationY(pitch_rad) * rotationX(roll_rad);
}

Mat3 mat3::fromAxes(Vec3 x, Vec3 y, Vec3 z) {
    return {{{x.x, y.x, z.x}, {x.y, y.y, z.y}, {x.z, y.z, z.z}}};
}

Mat3 mat3::diagonal(Vec3 scale) {
    return {{{scale.x, 0.0f, 0.0f}, {0.0f, scale.y, 0.0f}, {0.0f, 0.0f, scale.z}}};
}
