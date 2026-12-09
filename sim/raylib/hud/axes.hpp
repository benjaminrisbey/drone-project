#pragma once

// The three axes, as the numbers show them side by side. No raylib in here.

#include <fc/types.hpp>

#include <array>
#include <cstddef>

namespace sim::hud {

inline constexpr std::array<const char*, 3> kAxes{"roll", "pitch", "yaw"};

// One axis of `v`: 0 roll (x), 1 pitch (y), 2 yaw (z).
[[nodiscard]] constexpr float axis_of(fc::Vec3 v, std::size_t axis) noexcept {
    if (axis == 0) {
        return v.x;
    }
    return axis == 1 ? v.y : v.z;
}

} // namespace sim::hud
