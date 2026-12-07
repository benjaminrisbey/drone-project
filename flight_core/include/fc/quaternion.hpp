// Attitude as a unit quaternion (roadmap A1.3), shared by the simulator's physics and the
// attitude estimator (A1.8).
//
// The convention throughout is body-to-world: rotate(q, v) takes a vector written in the body
// frame (Forward-Right-Down) and returns the same vector in the world frame (North-East-Down).
// A rotation about body x (+) puts the right side down, about body y (+) lifts the nose, and about
// body z (+) turns clockwise seen from above.
#pragma once

#include "fc/types.hpp"
#include "fc/vec3.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

// w + xi + yj + zk. The default is the identity: no rotation.
struct Quat {
    float w{1.0F};
    float x{};
    float y{};
    float z{};
};

// Hamilton product. Rotating by b, then by a, is rotating by a * b; so
// q_world_from_body = q_world_from_mid * q_mid_from_body.
constexpr Quat operator*(Quat a, Quat b) noexcept {
    return {.w = (a.w * b.w) - (a.x * b.x) - (a.y * b.y) - (a.z * b.z),
            .x = (a.w * b.x) + (a.x * b.w) + (a.y * b.z) - (a.z * b.y),
            .y = (a.w * b.y) - (a.x * b.z) + (a.y * b.w) + (a.z * b.x),
            .z = (a.w * b.z) + (a.x * b.y) - (a.y * b.x) + (a.z * b.w)};
}

// The inverse rotation, for a unit quaternion.
constexpr Quat conjugate(Quat q) noexcept {
    return {.w = q.w, .x = -q.x, .y = -q.y, .z = -q.z};
}

inline float norm(Quat q) noexcept {
    return std::sqrt((q.w * q.w) + (q.x * q.x) + (q.y * q.y) + (q.z * q.z));
}

// Returns q scaled to length 1, or the identity if q is (nearly) zero. Each integration step
// lets the length drift a little from 1, so the integrators call this every step.
inline Quat normalized(Quat q) noexcept {
    const float n = norm(q);
    if (n < 1e-12F) {
        return Quat{};
    }
    return {.w = q.w / n, .x = q.x / n, .y = q.y / n, .z = q.z / n};
}

// Rotates v by the unit quaternion q: a body-frame vector in, the world-frame vector out.
constexpr Vec3 rotate(Quat q, Vec3 v) noexcept {
    // v' = v + 2w (u x v) + 2 u x (u x v), with u the vector part of q: the expanded form of
    // q (0, v) q*, without building the intermediate quaternions.
    const Vec3 u{.x = q.x, .y = q.y, .z = q.z};
    const Vec3 t = 2.0F * cross(u, v);
    return v + (q.w * t) + cross(u, t);
}

// Rotates v by the inverse of q: a world-frame vector in, the body-frame vector out.
constexpr Vec3 rotate_inverse(Quat q, Vec3 v) noexcept {
    return rotate(conjugate(q), v);
}

// The rotation by angle_rad about `axis` (any length; a zero axis gives the identity).
inline Quat from_axis_angle(Vec3 axis, float angle_rad) noexcept {
    const Vec3 u = normalized(axis);
    const float half = 0.5F * angle_rad;
    const float s = std::sin(half);
    return {.w = std::cos(half), .x = u.x * s, .y = u.y * s, .z = u.z * s};
}

// Euler angles in the aerospace order: yaw about world down, then pitch about the new right
// axis, then roll about the newest forward axis. Radians.
struct Euler {
    float roll_rad{};
    float pitch_rad{};
    float yaw_rad{};
};

inline Quat from_euler(const Euler& e) noexcept {
    const float cr = std::cos(0.5F * e.roll_rad);
    const float sr = std::sin(0.5F * e.roll_rad);
    const float cp = std::cos(0.5F * e.pitch_rad);
    const float sp = std::sin(0.5F * e.pitch_rad);
    const float cy = std::cos(0.5F * e.yaw_rad);
    const float sy = std::sin(0.5F * e.yaw_rad);
    return {.w = (cr * cp * cy) + (sr * sp * sy),
            .x = (sr * cp * cy) - (cr * sp * sy),
            .y = (cr * sp * cy) + (sr * cp * sy),
            .z = (cr * cp * sy) - (sr * sp * cy)};
}

// Roll and yaw come out in -pi .. pi, pitch in -pi/2 .. pi/2.
inline Euler to_euler(Quat q) noexcept {
    Euler e;
    e.roll_rad =
        std::atan2(2.0F * ((q.w * q.x) + (q.y * q.z)), 1.0F - (2.0F * ((q.x * q.x) + (q.y * q.y))));
    // Rounding can push the sine of the pitch a hair past 1, and asin of that is NaN.
    const float sin_pitch = std::clamp(2.0F * ((q.w * q.y) - (q.z * q.x)), -1.0F, 1.0F);
    e.pitch_rad = std::asin(sin_pitch);
    e.yaw_rad =
        std::atan2(2.0F * ((q.w * q.z) + (q.x * q.y)), 1.0F - (2.0F * ((q.y * q.y) + (q.z * q.z))));
    return e;
}

// The angle between the body's down axis and the world's: 0 level, pi/2 on its side, pi
// upside down. Heading doesn't matter.
inline float tilt_rad(Quat q) noexcept {
    // The world z component of the body's z axis, rotate(q, (0, 0, 1)).z, written out.
    const float cos_tilt = 1.0F - (2.0F * ((q.x * q.x) + (q.y * q.y)));
    return std::acos(std::clamp(cos_tilt, -1.0F, 1.0F));
}

// Advances an attitude by a body-frame angular velocity (rad/s) held for dt seconds: the exact
// rotation for the step, applied on the body side, then renormalised.
inline Quat integrate(Quat q, Vec3 rate_rps, float dt) noexcept {
    const float angle_rad = length(rate_rps) * dt;
    if (angle_rad < 1e-12F) {
        return q;
    }
    return normalized(q * from_axis_angle(rate_rps, angle_rad));
}

} // namespace fc
