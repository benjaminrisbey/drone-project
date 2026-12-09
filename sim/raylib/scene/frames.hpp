#pragma once

// The simulator's physics is North-East-Down; raylib draws in a Y-up frame. This is the one place
// the two meet, used only when drawing: raylib x = east, y = up, z = south (so north is raylib's
// -z, the way its default camera looks). No raylib in here, so the tests can check it.

#include <fc/types.hpp>

namespace sim {

constexpr fc::Vec3 to_screen(fc::Vec3 ned) noexcept {
    return {.x = ned.y, .y = -ned.z, .z = -ned.x};
}

} // namespace sim
