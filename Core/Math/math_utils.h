/**
 * @file math_utils.h
 * @brief Vector and matrix algebra utilities
 */
#pragma once

#include <math.h>

#include "math_types.h"

inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kTwoPi = 6.28318530717959f;
inline constexpr float kMetresPerFoot = 0.3048f;

inline float degToRad(float degrees) {
    return degrees * (kPi / 180.0f);
}

inline float radToDeg(float radians) {
    return radians * (180.0f / kPi);
}

/// Fold an angle into +/- pi
float wrapPi(float radians);

inline Vec3 operator-(Vec3 v) {
    return {-v.x, -v.y, -v.z};
}

inline Vec3 operator+(Vec3 a, Vec3 b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 operator-(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 operator*(Vec3 v, float s) {
    return {v.x * s, v.y * s, v.z * s};
}

inline Vec3 operator*(float s, Vec3 v) {
    return {v.x * s, v.y * s, v.z * s};
}

inline Vec3 operator/(Vec3 v, float s) {
    return {v.x / s, v.y / s, v.z / s};
}

inline Vec3& operator+=(Vec3& a, Vec3 b) {
    a = a + b;
    return a;
}

inline Vec3& operator-=(Vec3& a, Vec3 b) {
    a = a - b;
    return a;
}

inline Vec3& operator*=(Vec3& v, float s) {
    v = v * s;
    return v;
}

inline Vec3 operator*(const Mat3& m, Vec3 v) {
    return {
        m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z,
        m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
        m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z,
    };
}

Mat3 operator*(const Mat3& a, const Mat3& b);

/// a_from_c = a_from_b * b_from_c
Quat operator*(const Quat& a, const Quat& b);

namespace vec3 {

    inline float dot(Vec3 a, Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    inline Vec3 cross(Vec3 a, Vec3 b) {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    }

    /// Squared magnitude, for comparisons that do not need the square root
    inline float lengthSquared(Vec3 v) {
        return dot(v, v);
    }

    inline float length(Vec3 v) {
        return sqrtf(dot(v, v));
    }

    /// Unit vector along v, or zero if v has no length
    inline Vec3 normalise(Vec3 v) {
        const float len = length(v);
        if (len <= 0.0f) {
            return {};
        }
        return v / len;
    }

    /// Per-axis product, for scale factor corrections
    inline Vec3 scale(Vec3 v, Vec3 factors) {
        return {v.x * factors.x, v.y * factors.y, v.z * factors.z};
    }

    /// Straight line blend, t = 0 giving a and t = 1 giving b. t outside that range extrapolates
    inline Vec3 lerp(Vec3 a, Vec3 b, float t) {
        return a + (b - a) * t;
    }

} // namespace vec3

namespace mat3 {

    inline constexpr Mat3 kIdentity{{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};

    /// Rows and columns swapped. For a rotation this is also its inverse, at a fraction of the cost
    Mat3 transpose(const Mat3& m);

    float determinant(const Mat3& m);

    /// False if the matrix is singular, in which case out is left alone
    bool inverse(const Mat3& m, Mat3& out);

    /// Nearest matrix with unit, mutually perpendicular columns. Cleans up a rotation entered by hand or built from measured axes
    Mat3 orthonormalise(const Mat3& m);

    /// Right handed rotation of the given angle about a single axis
    Mat3 rotationX(float radians);
    Mat3 rotationY(float radians);
    Mat3 rotationZ(float radians);

    /// Right handed rotation about an arbitrary axis, which need not be normalised
    Mat3 fromAxisAngle(Vec3 axis, float radians);

    /// Yaw, then pitch, then roll
    Mat3 fromEuler(float roll_rad, float pitch_rad, float yaw_rad);

    /// Built from where a child frame's axes point in its parent, which become the columns. A part sitting at some multiple of a right angle is described by signed unit vectors
    Mat3 fromAxes(Vec3 x, Vec3 y, Vec3 z);

    /// Per-axis scale
    Mat3 diagonal(Vec3 scale);

} // namespace mat3

namespace quat {

    inline constexpr Quat kIdentity{1.0f, 0.0f, 0.0f, 0.0f};

    /// Conjugate
    inline Quat conjugate(const Quat& q) {
        return {q.w, -q.x, -q.y, -q.z};
    }

    /// Unit quaternion along q
    Quat normalise(const Quat& q);

    /// Rotation by a rotation vector, where length is the angle in radians
    Quat fromRotationVector(Vec3 rotation_rad);

    /// Same rotation as a matrix
    Mat3 toMat3(const Quat& q);

    /// Same rotation as a quaternion. The matrix must be orthonormal
    Quat fromMat3(const Mat3& m);

} // namespace quat
