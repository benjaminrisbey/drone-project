#pragma once

// What the quad can hit: anything that can say how deep a ball at a point sits in it, and which way
// is out. collide() (world.hpp) works out what the quad does about it, so the quad behaves the same
// whatever the surfaces are made of: a map's triangles in a World (the raylib window and the tests)
// or a level's own collision in Unreal.
//
// Surfaces can also have floors, which the quad stands on as on the flat ground, and foliage, which
// it pushes through, slowed and shaken (foliage.hpp). A World has neither; Unreal's levels have
// both.

#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include <optional>
#include <span>

namespace sim {

// Where a ball overlaps the surfaces: the way out (a unit vector from the surface towards the
// ball's centre, world frame) and how far it has to go.
struct Contact {
    fc::Vec3 normal;
    float depth_m{};
};

// A floor under the quad: the height the quad stands at there (world z, down is +) and the
// floor's way out.
struct Floor {
    float z_m{};
    fc::Vec3 normal;
};

// A surface is a floor when its way out points within 45 degrees of straight up: its upward part
// (-z) is at least cos 45 degrees.
inline constexpr float kFloorMinUp = 0.70710678F;

// Whether the quad can stand on what it touches.
[[nodiscard]] constexpr bool is_floor(const Contact& c) noexcept {
    return -c.normal.z >= kFloorMinUp;
}

// The deepest of a ball's overlaps that isn't a floor: what deepest_contact() answers for
// surfaces with floors.
[[nodiscard]] constexpr std::optional<Contact>
deepest_wall(std::span<const Contact> overlaps) noexcept {
    std::optional<Contact> deepest;
    for (const Contact& c : overlaps) {
        if (!is_floor(c) && (!deepest || c.depth_m > deepest->depth_m)) {
            deepest = c;
        }
    }
    return deepest;
}

// The highest floor among the overlaps of a ball of radius_m at `centre`: where it touches the
// ball, and its way out. None if no overlap is a floor.
[[nodiscard]] constexpr std::optional<Floor>
highest_floor(fc::Vec3 centre, float radius_m, std::span<const Contact> overlaps) noexcept {
    std::optional<Floor> highest;
    for (const Contact& c : overlaps) {
        if (!is_floor(c)) {
            continue;
        }
        const fc::Vec3 touch = centre - c.normal * (radius_m - c.depth_m);
        if (!highest || touch.z < highest->z_m) {
            highest = Floor{.z_m = touch.z, .normal = c.normal};
        }
    }
    return highest;
}

class Surfaces {
public:
    Surfaces() = default;
    virtual ~Surfaces() = default;

    // The deepest overlap between the surfaces and a ball of radius_m at `centre`, if any.
    // Surfaces with floors leave them out (deepest_wall).
    [[nodiscard]] virtual std::optional<Contact> deepest_contact(fc::Vec3 centre,
                                                                 float radius_m) const = 0;

    // The highest floor a ball of radius_m at `centre` touches, for surfaces with floors
    // (highest_floor). None by default.
    [[nodiscard]] virtual std::optional<Floor> floor_under(fc::Vec3 /*centre*/,
                                                           float /*radius_m*/) const {
        return std::nullopt;
    }

    // How thick the foliage is round a ball of radius_m at `centre`: 0 in the open, up to 1 in the
    // thickest leaves. 0 by default.
    [[nodiscard]] virtual float foliage(fc::Vec3 /*centre*/, float /*radius_m*/) const {
        return 0.0F;
    }

protected:
    // Copied and moved only as part of the whole (a World, say), never sliced down to this.
    Surfaces(const Surfaces&) = default;
    Surfaces& operator=(const Surfaces&) = default;
    Surfaces(Surfaces&&) = default;
    Surfaces& operator=(Surfaces&&) = default;
};

} // namespace sim
