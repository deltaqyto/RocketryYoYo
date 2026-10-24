/**
 * @file math_types.h
 * @brief Small fixed-size vector and matrix primitives
 */
#pragma once

/// A 2-axis quantity
struct Vec2 {
    float x;
    float y;
};

/// A 3-axis quantity
struct Vec3 {
    float x;
    float y;
    float z;
};

/// A 4-axis quantity
struct Vec4 {
    float x;
    float y;
    float z;
    float w;
};

/// A rotation as a quaternion, w = scalar component
struct Quat {
    float w;
    float x;
    float y;
    float z;
};

/// A row-major 2x2 matrix
struct Mat2 {
    float m[2][2];
};

/// A row-major 3x3 matrix
struct Mat3 {
    float m[3][3];
};

/// A row-major 4x4 matrix
struct Mat4 {
    float m[4][4];
};
