#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/vec3.hpp>

#include "scene/frames.hpp"

using Catch::Matchers::WithinAbs;

// to_screen converts North-East-Down into raylib's Y-up frame: x = east, y = up, z = south.

namespace {

constexpr fc::Vec3 kNorth{.x = 1.0F, .y = 0.0F, .z = 0.0F};
constexpr fc::Vec3 kEast{.x = 0.0F, .y = 1.0F, .z = 0.0F};
constexpr fc::Vec3 kDown{.x = 0.0F, .y = 0.0F, .z = 1.0F};

} // namespace

TEST_CASE("to_screen points north into the screen, east right and down down", "[to_screen]") {
    CHECK(sim::to_screen(kNorth).z == -1.0F);
    CHECK(sim::to_screen(kEast).x == 1.0F);
    CHECK(sim::to_screen(kDown).y == -1.0F);
    CHECK(sim::to_screen(kNorth).x == 0.0F);
    CHECK(sim::to_screen(kNorth).y == 0.0F);
}

TEST_CASE("to_screen turns 2 m of altitude into a raylib height of 2", "[to_screen]") {
    CHECK(sim::to_screen({.x = 0.0F, .y = 0.0F, .z = -2.0F}).y == 2.0F);
}

TEST_CASE("to_screen is a rotation: lengths and handedness are kept", "[to_screen]") {
    const fc::Vec3 v{.x = 1.0F, .y = -2.0F, .z = 2.0F};
    CHECK_THAT(fc::length(sim::to_screen(v)), WithinAbs(3.0, 1e-6));
    // A rotation keeps cross products: north x east = down on both sides of the conversion. A
    // mirror (one axis flipped too many) would give up instead.
    const fc::Vec3 c = fc::cross(sim::to_screen(kNorth), sim::to_screen(kEast));
    const fc::Vec3 d = sim::to_screen(kDown);
    CHECK(c.x == d.x);
    CHECK(c.y == d.y);
    CHECK(c.z == d.z);
}
