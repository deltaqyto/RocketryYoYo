/**
 * @file frames.cpp
 * @brief Rigid transforms for frame conversions
 */
#include "frames.h"

#include "clock.h"

frames::Transform frames::compose(const Transform& outer_from_middle, const Transform& middle_from_inner) {
    return {outer_from_middle.rotation * middle_from_inner.rotation, outer_from_middle.rotation * middle_from_inner.offset_m + outer_from_middle.offset_m};
}

frames::Transform frames::inverse(const Transform& t) {
    const Mat3 rotation = mat3::transpose(t.rotation);
    return {rotation, -(rotation * t.offset_m)};
}

Vec3 frames::rotate(const Transform& t, Vec3 direction) {
    return t.rotation * direction;
}

Vec3 frames::place(const Transform& t, Vec3 position_m) {
    return t.rotation * position_m + t.offset_m;
}

Vec3 frames::leverArm(Vec3 offset_m, Vec3 rate_rps, Vec3 angular_accel_rps2) {
    const Vec3 tangential = vec3::cross(angular_accel_rps2, offset_m);
    const Vec3 centripetal = vec3::cross(rate_rps, vec3::cross(rate_rps, offset_m));
    return tangential + centripetal;
}

void frames::Chain::setRocketFromBoard(const Transform& t) {
    rocket_from_board_ = t;
}

void frames::Chain::integrateRoll(float roll_rate_rps, uint32_t dt_ticks) {
    setRoll(roll_rad_ + roll_rate_rps * (static_cast<float>(dt_ticks) / static_cast<float>(clock::kTicksPerSecond)));
}

void frames::Chain::setRoll(float roll_rad) {
    roll_rad_ = wrapPi(roll_rad);

    // The rocket-to-spin rotation is a single roll by roll_rad_ about the shared X axis - applying it carries a reading from the airframe back into the spin frame
    spin_from_rocket_.rotation = mat3::rotationX(roll_rad_);
}

float frames::Chain::roll() const {
    return roll_rad_;
}

const frames::Transform& frames::Chain::rocketFromBoard() const {
    return rocket_from_board_;
}

const frames::Transform& frames::Chain::spinFromRocket() const {
    return spin_from_rocket_;
}

frames::Transform frames::Chain::spinFromBoard() const {
    return compose(spin_from_rocket_, rocket_from_board_);
}

frames::Transform frames::Chain::rocketFromSensor(const Transform& board_from_sensor) const {
    return compose(rocket_from_board_, board_from_sensor);
}

frames::Transform frames::Chain::spinFromSensor(const Transform& board_from_sensor) const {
    return compose(spin_from_rocket_, rocketFromSensor(board_from_sensor));
}
