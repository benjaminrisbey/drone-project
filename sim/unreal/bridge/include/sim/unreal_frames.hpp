#pragma once

// Our frames to Unreal Engine's, for drawing, and back again for what the quad hits in a level's
// own collision (from_unreal). Our physics works in metres, North-East-Down for the world and
// Forward-Right-Down for the body, both right-handed.
// Unreal works in centimetres, X forward, Y right and Z up: a left-handed frame. With north along
// Unreal's +X (in every map the pad is the origin and north is +X) the two differ only in which way
// Z points, so every conversion here is that one mirror:
//   - a position or a velocity: (x, y, z) m -> (100 x, 100 y, -100 z) cm;
//   - an attitude, a quaternion (w, x, y, z): FQuat(-x, -y, z, w). Mirrored, a rotation's axis
//     loses its z and the rotation runs the other way, which is the same as the axis losing its x
//     and y instead;
//   - body rates (x, y, z) -> (-x, -y, z), for the same reason: an angular velocity is an axis.
// Roll, pitch and yaw in degrees need nothing: Unreal's FRotator uses our signs.
//
// The results are plain numbers in Unreal's order, so nothing here needs Unreal: Unreal code makes
// an FVector or an FQuat of them. As frames.hpp is for raylib, this is the one place the two meet.

#include <fc/quaternion.hpp>
#include <fc/types.hpp>

namespace sim {

inline constexpr float kCmPerM = 100.0F;

// A vector in Unreal's frame: X forward (north), Y right (east), Z up. Centimetres for a position,
// cm/s for a velocity, radians per second for body rates.
struct UnrealVector {
    float x{};
    float y{};
    float z{};
};

// A rotation as Unreal's FQuat holds it, to make FQuat(x, y, z, w).
struct UnrealQuat {
    float x{};
    float y{};
    float z{};
    float w{1.0F};
};

// A position (from the take-off pad) or a velocity: metres, North-East-Down in the world or
// Forward-Right-Down on the quad, to Unreal centimetres.
constexpr UnrealVector to_unreal(fc::Vec3 v_m) noexcept {
    return {.x = kCmPerM * v_m.x, .y = kCmPerM * v_m.y, .z = -kCmPerM * v_m.z};
}

// An attitude (body to world) to the rotation of the quad's actor in Unreal.
constexpr UnrealQuat to_unreal(fc::Quat q) noexcept {
    return {.x = -q.x, .y = -q.y, .z = q.z, .w = q.w};
}

// Body rates, Forward-Right-Down, to rates about Unreal's X forward, Y right and Z up, in the same
// units.
constexpr UnrealVector to_unreal_rates(fc::Vec3 rates) noexcept {
    return {.x = -rates.x, .y = -rates.y, .z = rates.z};
}

// Back from Unreal: a position in centimetres (from the pad, Unreal's origin) to metres
// North-East-Down, as to_unreal() undone.
constexpr fc::Vec3 from_unreal(UnrealVector v_cm) noexcept {
    return {.x = v_cm.x / kCmPerM, .y = v_cm.y / kCmPerM, .z = -v_cm.z / kCmPerM};
}

// A direction in Unreal's frame (a unit vector, such as which way is out of a surface) to
// North-East-Down: only which way Z points changes, and it stays a unit vector.
constexpr fc::Vec3 direction_from_unreal(UnrealVector d) noexcept {
    return {.x = d.x, .y = d.y, .z = -d.z};
}

} // namespace sim
