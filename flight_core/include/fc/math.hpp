// Small maths helpers. Everything is float: the microcontroller's FPU is single precision.
#pragma once

#include <algorithm>
#include <numbers>

namespace fc {

inline constexpr float kDegPerRad = 180.0F / std::numbers::pi_v<float>;

constexpr float deg_to_rad(float deg) noexcept {
    return deg / kDegPerRad;
}

constexpr float rad_to_deg(float rad) noexcept {
    return rad * kDegPerRad;
}

// `value` held within -limit .. +limit. A limit that is 0, below 0 or not a number gives 0:
// std::clamp with its bounds the wrong way round is undefined, and a setting below 0 would hand
// it that.
[[nodiscard]] constexpr float held_within(float value, float limit) noexcept {
    return limit > 0.0F ? std::clamp(value, -limit, limit) : 0.0F;
}

} // namespace fc
