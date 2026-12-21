// Arithmetic on fc::Vec3 (the struct itself is in types.hpp): what the simulator's physics and,
// later, the attitude estimator need. Header-only, float throughout.
#pragma once

#include "fc/types.hpp"

#include <cmath>

namespace fc {

constexpr Vec3 operator+(Vec3 a, Vec3 b) noexcept {
    return {.x = a.x + b.x, .y = a.y + b.y, .z = a.z + b.z};
}

constexpr Vec3 operator-(Vec3 a, Vec3 b) noexcept {
    return {.x = a.x - b.x, .y = a.y - b.y, .z = a.z - b.z};
}

constexpr Vec3 operator-(Vec3 v) noexcept {
    return {.x = -v.x, .y = -v.y, .z = -v.z};
}

constexpr Vec3 operator*(Vec3 v, float s) noexcept {
    return {.x = v.x * s, .y = v.y * s, .z = v.z * s};
}

constexpr Vec3 operator*(float s, Vec3 v) noexcept {
    return v * s;
}

constexpr Vec3 operator/(Vec3 v, float s) noexcept {
    return {.x = v.x / s, .y = v.y / s, .z = v.z / s};
}

constexpr Vec3& operator+=(Vec3& a, Vec3 b) noexcept {
    a = a + b;
    return a;
}

constexpr Vec3& operator-=(Vec3& a, Vec3 b) noexcept {
    a = a - b;
    return a;
}

constexpr Vec3& operator*=(Vec3& v, float s) noexcept {
    v = v * s;
    return v;
}

constexpr float dot(Vec3 a, Vec3 b) noexcept {
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

// Right-handed: cross(x, y) = z.
constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept {
    return {.x = (a.y * b.z) - (a.z * b.y),
            .y = (a.z * b.x) - (a.x * b.z),
            .z = (a.x * b.y) - (a.y * b.x)};
}

// Multiplies component by component: a diagonal matrix (an inertia, say) times a vector.
constexpr Vec3 elementwise_product(Vec3 a, Vec3 b) noexcept {
    return {.x = a.x * b.x, .y = a.y * b.y, .z = a.z * b.z};
}

// Divides component by component: the inverse of a diagonal matrix times a vector.
constexpr Vec3 elementwise_quotient(Vec3 a, Vec3 b) noexcept {
    return {.x = a.x / b.x, .y = a.y / b.y, .z = a.z / b.z};
}

// No component is a NaN or an infinity.
inline bool finite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline float length(Vec3 v) noexcept {
    return std::sqrt(dot(v, v));
}

// Returns a unit vector in v's direction, or zero when v is (nearly) zero: there is no direction
// to keep, and dividing by a tiny length would give huge or NaN components.
inline Vec3 normalized(Vec3 v) noexcept {
    const float len = length(v);
    return len > 1e-12F ? v / len : Vec3{};
}

} // namespace fc
