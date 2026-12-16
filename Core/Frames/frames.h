/**
 * @file frames.h
 * @brief Rigid transforms for frame conversions
 */
#pragma once

#include <stdint.h>

#include "math_types.h"
#include "math_utils.h"

/*
 * Distance in m, right handed frames (mag frame is left handed)
 *
 * sensor:  Chip frame, taken from datasheet
 * board:   X along the flight direction, Y tangent to the body running clockwise (looking aft from the nose), Z out of the component side of the board (radial out). Origin at the board datum
 * rocket:  X out the nose, with Y and Z matching board. Origin at the airframe datum
 * spin:    Rocket frame with roll component zeroed out (ie, spin stabilised)
 *
 * Roll turns about X, pitch about Y and yaw about Z.
 */

namespace frames {

    /// A child frame's pose in its parent: the child's axes as the columns of the rotation, and the child's origin as the offset
    struct Transform {
        Mat3 rotation = mat3::kIdentity;
        Vec3 offset_m = {};
    };

    /// Pose of the inner frame in the outer, for two transforms that meet at the middle frame
    Transform compose(const Transform& outer_from_middle, const Transform& middle_from_inner);

    /// The pose reversed, carrying readings back down into the child. The rotation must be orthonormal
    Transform inverse(const Transform& t);

    /// A direction expressed in the parent frame. Rates, fields and accelerations already referred to the child origin only need this
    Vec3 rotate(const Transform& t, Vec3 direction);

    /// A position expressed in the parent frame
    Vec3 place(const Transform& t, Vec3 position_m);

    /// Acceleration that a point offset from the frame origin picks up purely from the body turning, in m/s^2. Subtract it from a reading taken at that point to refer the reading to the origin. A zero angular_accel_rps2 will leave only the centripetal term
    Vec3 leverArm(Vec3 offset_m, Vec3 rate_rps, Vec3 angular_accel_rps2);

    /** The board's pose in the airframe and the airframe's roll angle, composed on demand into the transform a given reading needs */
    class Chain {
    public:
        /// Fixed placement of the board in the airframe. The two frames coincide until this is set
        void setRocketFromBoard(const Transform& t);

        /// Advance the roll angle by the airframe's roll rate, taken about the rocket X axis, over a step in clock ticks
        void integrateRoll(float roll_rate_rps, uint32_t dt_ticks);

        /// Pin the spin frame to a known airframe roll, discarding the integrated angle
        void setRoll(float roll_rad);

        /// How far the airframe has rolled away from the spin frame, wrapped to +/- pi
        float roll() const;

        const Transform& rocketFromBoard() const;

        /// Rebuilt whenever the roll angle moves
        const Transform& spinFromRocket() const;

        Transform spinFromBoard() const;

        Transform rocketFromSensor(const Transform& board_from_sensor) const;

        Transform spinFromSensor(const Transform& board_from_sensor) const;

    private:
        Transform rocket_from_board_ = {};
        Transform spin_from_rocket_ = {};
        float roll_rad_ = 0.0f;
    };

} // namespace frames
