#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/quad.hpp>
#include <sim/simulation.hpp>
#include <sim/surfaces.hpp>
#include <sim/world.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

using Catch::Matchers::WithinAbs;

// collide() takes any Surfaces, so the quad does the same whatever finds the contact: a World's
// triangles, as in the raylib window, or a level's own collision in Unreal. These tests check it
// with a wall found with no triangles at all: a plane.

namespace {

constexpr float kDt = 0.001F;
constexpr double kR = sim::kQuadRadiusM;

// An endless wall whose south face is at north_m: everything north of it is solid.
class Wall final : public sim::Surfaces {
public:
    explicit Wall(float north_m) : north_m_(north_m) {}

    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 centre,
                                                              float radius_m) const override {
        const float depth_m = centre.x + radius_m - north_m_;
        if (depth_m <= 0.0F) {
            return std::nullopt;
        }
        return sim::Contact{.normal = {.x = -1.0F, .y = 0.0F, .z = 0.0F}, .depth_m = depth_m};
    }

private:
    float north_m_;
};

// Nothing at all to hit.
class Nothing final : public sim::Surfaces {
public:
    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 /*centre*/,
                                                              float /*radius_m*/) const override {
        return std::nullopt;
    }
};

sim::QuadState flying(fc::Vec3 position, fc::Vec3 velocity) {
    sim::QuadState s;
    s.position_m = position;
    s.velocity_mps = velocity;
    s.on_ground = false;
    return s;
}

// Steps the body at hover thrust, then the collisions, for `seconds`. Returns the hard hits
// collide() reported, in order.
std::vector<sim::HardHit> run(sim::QuadState& s, const sim::Surfaces& surfaces, float seconds) {
    const sim::QuadParams p;
    const float t = sim::hover_thrust_n(p);
    const std::array<float, 4> thrust{t, t, t, t};
    std::vector<sim::HardHit> hits;
    const auto steps = std::lround(seconds / kDt);
    for (long i = 0; i < steps; ++i) {
        sim::step_body(s, p, thrust, kDt);
        if (const std::optional<sim::HardHit> hit = sim::collide(s, p, surfaces, kDt)) {
            hits.push_back(*hit);
        }
    }
    return hits;
}

} // namespace

TEST_CASE("surfaces: through the Surfaces interface a World answers as a map of triangles "
          "should",
          "[surfaces]") {
    // One triangle standing at 10 m north, and a ball 10 cm south of it: 5 cm into it, and the
    // way out is south. A World has no floors and no leaves.
    const sim::World world({{.a = {.x = 10.0F, .y = -5.0F, .z = -4.0F},
                             .b = {.x = 10.0F, .y = 5.0F, .z = -4.0F},
                             .c = {.x = 10.0F, .y = 0.0F, .z = 0.0F}}});
    const sim::Surfaces& surfaces = world;
    const fc::Vec3 centre{.x = 9.9F, .y = 0.0F, .z = -2.0F};
    const std::optional<sim::Contact> contact = surfaces.deepest_contact(centre, sim::kQuadRadiusM);
    REQUIRE(contact);
    CHECK_THAT(contact->depth_m, WithinAbs(kR - 0.1, 1e-6));
    CHECK_THAT(contact->normal.x, WithinAbs(-1.0, 1e-6));
    CHECK_THAT(contact->normal.y, WithinAbs(0.0, 1e-6));
    CHECK_THAT(contact->normal.z, WithinAbs(0.0, 1e-6));
    CHECK_FALSE(surfaces.floor_under(centre, sim::kQuadRadiusM));
    CHECK(surfaces.foliage(centre, sim::kQuadRadiusM) == 0.0F);
}

TEST_CASE("surfaces: collide() bounces a slow quad off any kind of surface", "[surfaces]") {
    // As in test_world.cpp's gentle flight into a wall: pushed out to half a millimetre short of
    // just touching (sim::kContactSlopM), 30 % of its northward speed sent back, and all of its
    // eastward speed taken by friction.
    const Wall wall(10.0F);
    const sim::QuadParams p;
    const float t = sim::hover_thrust_n(p);
    const std::array<float, 4> thrust{t, t, t, t};
    sim::QuadState s =
        flying({.x = 9.0F, .y = 0.0F, .z = -2.0F}, {.x = 2.0F, .y = 1.0F, .z = 0.0F});
    fc::Vec3 before{}; // as it meets the wall
    bool hard_hit = false;
    for (int i = 0; i < 1000 && s.velocity_mps.x > 0.0F; ++i) {
        sim::step_body(s, p, thrust, kDt);
        before = s.velocity_mps;
        hard_hit = sim::collide(s, p, wall, kDt).has_value() || hard_hit;
    }
    REQUIRE(s.velocity_mps.x < 0.0F);
    CHECK_FALSE(hard_hit);
    CHECK_THAT(s.position_m.x,
               WithinAbs(10.0 - kR + static_cast<double>(sim::kContactSlopM), 1e-5));
    CHECK_THAT(s.velocity_mps.x, WithinAbs(-0.3 * static_cast<double>(before.x), 1e-5));
    CHECK_THAT(s.velocity_mps.y, WithinAbs(0.0, 1e-5));
}

TEST_CASE("surfaces: collide() reports a quad flying into any kind of surface faster than 3 m/s, "
          "and bounces it off",
          "[surfaces]") {
    // As against test_world.cpp's wall: it gets there at 5.3 m/s and goes back at 30 % of that.
    const Wall wall(10.0F);
    sim::QuadState s =
        flying({.x = 8.0F, .y = 0.0F, .z = -2.0F}, {.x = 6.0F, .y = 0.0F, .z = 0.0F});
    const std::vector<sim::HardHit> hits = run(s, wall, 0.5F);
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Surface);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(5.3, 0.05));
    CHECK(static_cast<double>(s.position_m.x) < 10.0 - kR);
    CHECK(s.velocity_mps.x < -1.0F);
}

TEST_CASE("surfaces: the same wall as a plane or as triangles does the same to the quad",
          "[surfaces]") {
    // A face of two triangles at 10 m north, 100 m wide and 40 m tall, against the plane there.
    const float speed_mps = GENERATE(1.0F, 2.5F, 6.0F);
    CAPTURE(speed_mps);
    const sim::World world({
        {.a = {.x = 10.0F, .y = -50.0F, .z = -40.0F},
         .b = {.x = 10.0F, .y = 50.0F, .z = -40.0F},
         .c = {.x = 10.0F, .y = 50.0F, .z = 0.0F}},
        {.a = {.x = 10.0F, .y = -50.0F, .z = -40.0F},
         .b = {.x = 10.0F, .y = 50.0F, .z = 0.0F},
         .c = {.x = 10.0F, .y = -50.0F, .z = 0.0F}},
    });
    const Wall wall(10.0F);
    sim::QuadState a =
        flying({.x = 8.0F, .y = 0.0F, .z = -2.0F}, {.x = speed_mps, .y = 0.0F, .z = 0.0F});
    sim::QuadState b = a;
    const std::vector<sim::HardHit> hits_a = run(a, world, 1.5F);
    const std::vector<sim::HardHit> hits_b = run(b, wall, 1.5F);
    REQUIRE(hits_a.size() == hits_b.size());
    CHECK(hits_a.size() == (speed_mps > 3.0F ? 1U : 0U));
    for (std::size_t i = 0; i < hits_a.size(); ++i) {
        CHECK_THAT(hits_a[i].speed_mps, WithinAbs(hits_b[i].speed_mps, 1e-4));
    }
    CHECK_THAT(a.position_m.x, WithinAbs(b.position_m.x, 1e-4));
    CHECK_THAT(a.position_m.z, WithinAbs(b.position_m.z, 1e-4));
    CHECK_THAT(a.velocity_mps.x, WithinAbs(b.velocity_mps.x, 1e-4));
}

TEST_CASE("surfaces: collide() leaves the quad alone when the surfaces touch nothing",
          "[surfaces]") {
    const Nothing nothing;
    sim::QuadState s =
        flying({.x = 1.0F, .y = 2.0F, .z = -3.0F}, {.x = 4.0F, .y = -1.0F, .z = 0.5F});
    const sim::QuadState before = s;
    CHECK_FALSE(sim::collide(s, sim::QuadParams{}, nothing, kDt));
    CHECK(s.position_m.x == before.position_m.x);
    CHECK(s.position_m.y == before.position_m.y);
    CHECK(s.position_m.z == before.position_m.z);
    CHECK(s.velocity_mps.x == before.velocity_mps.x);
    CHECK(s.velocity_mps.y == before.velocity_mps.y);
    CHECK(s.velocity_mps.z == before.velocity_mps.z);
    CHECK(s.specific_force_mps2.z == before.specific_force_mps2.z);
}

TEST_CASE("surfaces: in the simulation the quad collides with whatever surfaces it is given",
          "[surfaces]") {
    // Hovering in angle mode 3 m up, drifting north into the plane at 1.5 m: bounced back at
    // either speed, with a hard hit reported at 6 m/s, as by test_world.cpp's pillar.
    const auto [speed_mps, hard] = GENERATE(table<float, bool>({{1.5F, false}, {6.0F, true}}));
    CAPTURE(speed_mps);
    const Wall wall(1.5F);
    sim::SimState s;
    s.surfaces = &wall;
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 3.0F);
    s.quad.state().position_m.x = 0.0F;
    s.quad.state().velocity_mps = {.x = speed_mps, .y = 0.0F, .z = 0.0F};
    const std::vector<sim::HardHit> hits = flight_test::run(s, rc, 2.0F);
    CHECK(hits.size() == (hard ? 1U : 0U));
    CHECK(s.quad.state().position_m.x < 1.5F - sim::kQuadRadiusM + 1e-3F);
    CHECK(s.quad.state().position_m.z < -2.0F); // still flying
}
