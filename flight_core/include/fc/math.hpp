// Small maths helpers. Everything is float: the microcontroller's FPU is single precision.
#pragma once

#include <numbers>

namespace fc {

inline constexpr float kDegPerRad = 180.0F / std::numbers::pi_v<float>;

constexpr float deg_to_rad(float deg) noexcept {
    return deg / kDegPerRad;
}

constexpr float rad_to_deg(float rad) noexcept {
    return rad * kDegPerRad;
}

} // namespace fc
