#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/quaternion.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include "flight_helpers.hpp"
#include <sim/quad.hpp>
#include <sim/simulation.hpp>
#include <sim/surfaces.hpp>
#include <sim/world.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <vector>

using Catch::Matchers::WithinAbs;

// Surfaces with floors of their own, as Unreal's levels have. The quad stands on a floor as on the
// flat ground, its centre at the floor's height, and hits everything else, a roof's sides and
// underside included, as it hits a World's triangles.

namespace {

constexpr double kR = sim::kQuadRadiusM;
constexpr double kG = sim::kStandardGravity;

// A solid box from `lo` to `hi` (world frame, metres; lo.z is its top, as z points down), such as
// a roof slab. Its top is a floor; its sides and underside are surfaces to hit.
class Slab final : public sim::Surfaces {
public:
    Slab(fc::Vec3 lo, fc::Vec3 hi) : lo_(lo), hi_(hi) {}

    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 centre,
                                                              float radius_m) const override {
        const std::optional<sim::Contact> c = overlap(centre, radius_m);
        return c ? sim::deepest_wall(std::span(&*c, 1)) : std::nullopt;
    }

    [[nodiscard]] std::optional<sim::Floor> floor_under(fc::Vec3 centre,
                                                        float radius_m) const override {
        const std::optional<sim::Contact> c = overlap(centre, radius_m);
        return c ? sim::highest_floor(centre, radius_m, std::span(&*c, 1)) : std::nullopt;
    }

private:
    // The ball's overlap with the box: away from the box's nearest point, or, with the centre
    // inside, out through the nearest face.
    [[nodiscard]] std::optional<sim::Contact> overlap(fc::Vec3 c, float r) const {
        const fc::Vec3 nearest{.x = std::clamp(c.x, lo_.x, hi_.x),
                               .y = std::clamp(c.y, lo_.y, hi_.y),
                               .z = std::clamp(c.z, lo_.z, hi_.z)};
        const fc::Vec3 away = c - nearest;
        const float distance = fc::length(away);
        if (distance >= r) {
            return std::nullopt;
        }
        if (distance > 0.0F) {
            return sim::Contact{.normal = away / distance, .depth_m = r - distance};
        }
        const std::array<sim::Contact, 6> faces{{
            {.normal = {.x = -1.0F}, .depth_m = c.x - lo_.x},
            {.normal = {.x = 1.0F}, .depth_m = hi_.x - c.x},
            {.normal = {.y = -1.0F}, .depth_m = c.y - lo_.y},
            {.normal = {.y = 1.0F}, .depth_m = hi_.y - c.y},
            {.normal = {.z = -1.0F}, .depth_m = c.z - lo_.z},
            {.normal = {.z = 1.0F}, .depth_m = hi_.z - c.z},
        }};
        sim::Contact out =
            *std::ranges::min_element(faces, [](const sim::Contact& a, const sim::Contact& b) {
                return a.depth_m < b.depth_m;
            });
        out.depth_m += r;
        return out;
    }

    fc::Vec3 lo_;
    fc::Vec3 hi_;
};

// A roof slab 20 cm thick whose top is 4.2 m up, 10 m square round the pad.
Slab roof() {
    return Slab({.x = -5.0F, .y = -5.0F, .z = -4.2F}, {.x = 5.0F, .y = 5.0F, .z = -4.0F});
}

// The simulation with `surfaces`, the quad at `position` moving at `velocity`, in the air.
sim::SimState placed(const sim::Surfaces& surfaces, fc::Vec3 position, fc::Vec3 velocity = {}) {
    sim::SimState s;
    s.surfaces = &surfaces;
    sim::QuadState& q = s.quad.state();
    q.position_m = position;
    q.velocity_mps = velocity;
    q.on_ground = false;
    return s;
}

sim::Contact contact_at(float degrees_from_up, float depth_m) {
    const float a = fc::deg_to_rad(degrees_from_up);
    return {.normal = {.x = -std::sin(a), .y = 0.0F, .z = -std::cos(a)}, .depth_m = depth_m};
}

} // namespace

TEST_CASE("floors: a surface is a floor when its way out points up within 45 degrees", "[floors]") {
    CHECK(sim::is_floor(contact_at(0.0F, 0.1F)));
    CHECK(sim::is_floor(contact_at(44.0F, 0.1F)));
    CHECK_FALSE(sim::is_floor(contact_at(46.0F, 0.1F)));
    CHECK_FALSE(sim::is_floor(contact_at(90.0F, 0.1F)));  // a wall
    CHECK_FALSE(sim::is_floor(contact_at(180.0F, 0.1F))); // a ceiling
}

TEST_CASE("floors: of a ball's overlaps, the walls are hit and the highest floor stood on",
          "[floors]") {
    const fc::Vec3 centre{.x = 1.0F, .y = 2.0F, .z = -5.0F};
    const std::array<sim::Contact, 4> overlaps{
        contact_at(0.0F, 0.05F),   // a floor whose top is 0.10 m below the centre
        contact_at(30.0F, 0.12F),  // a floor sloping 30 degrees
        contact_at(90.0F, 0.08F),  // a wall
        contact_at(180.0F, 0.02F), // a ceiling
    };

    const std::optional<sim::Contact> wall = sim::deepest_wall(overlaps);
    REQUIRE(wall);
    CHECK(wall->depth_m == 0.08F); // the wall, not the deeper sloping floor

    // The slope touches the ball 0.03 m from its centre, 30 degrees from straight down: 2.6 cm
    // below it, higher than the flat floor.
    const std::optional<sim::Floor> floor = sim::highest_floor(centre, sim::kQuadRadiusM, overlaps);
    REQUIRE(floor);
    CHECK_THAT(floor->z_m, WithinAbs(-5.0F + (0.03F * std::cos(fc::deg_to_rad(30.0F))), 1e-6));
    CHECK(floor->normal.x < 0.0F);

    CHECK_FALSE(sim::deepest_wall(std::span(overlaps.data(), 2)));
    CHECK_FALSE(sim::highest_floor(centre, sim::kQuadRadiusM, std::span(overlaps.data() + 2, 2)));
}

TEST_CASE("floors: a World has no floors of its own: its only floor is the flat ground",
          "[floors]") {
    const sim::World world({{.a = {.x = -5.0F, .y = -5.0F, .z = -4.0F},
                             .b = {.x = 5.0F, .y = -5.0F, .z = -4.0F},
                             .c = {.x = 0.0F, .y = 5.0F, .z = -4.0F}}});
    CHECK_FALSE(world.floor_under({.x = 0.0F, .y = 0.0F, .z = -4.1F}, sim::kQuadRadiusM));
}

TEST_CASE("floors: a quad dropped gently onto a roof lands on it as on the ground", "[floors]") {
    // 0.4 m above the roof, the motors off: it meets the roof at sqrt(2 g 0.4) = 2.8 m/s, not a
    // hard hit. It bounces up at 30 % of that, 0.84 m/s, then at 0.25 m/s, too slowly to bounce
    // again, and rests there with its centre at the roof's height, as it does on the ground.
    const Slab slab = roof();
    sim::SimState s = placed(slab, {.x = 1.0F, .y = -2.0F, .z = -4.6F});
    const std::vector<sim::HardHit> hits = flight_test::run(s, flight_test::idle(), 2.0F);
    const sim::QuadState& q = s.quad.state();
    CHECK(hits.empty());
    CHECK(q.on_ground);
    CHECK_THAT(q.position_m.z, WithinAbs(-4.2, 1e-6));
    CHECK_THAT(q.position_m.x, WithinAbs(1.0, 1e-6));
    CHECK(q.velocity_mps.z == 0.0F);
    CHECK_THAT(fc::tilt_rad(q.attitude), WithinAbs(0.0, 1e-6));
    CHECK_THAT(q.specific_force_mps2.z, WithinAbs(-kG, 1e-4));
}

TEST_CASE("floors: a quad dropped onto a roof from 2 m would have crashed a real quad: it's "
          "reported, and the quad bounces and lies on the roof",
          "[floors]") {
    // Falling 2 m against the drag of its top, k = 1/2 rho CdA / m, its centre comes down to the
    // roof at sqrt(g / k (1 - exp(-2 k 2))) = 6.17 m/s, a hard hit on a floor. It bounces up at
    // 1.8, 0.54 and 0.16 m/s, the last too slowly to bounce again.
    const Slab slab = roof();
    sim::SimState s = placed(slab, {.x = 0.0F, .y = 0.0F, .z = -6.2F});
    const std::vector<sim::HardHit> hits = flight_test::run(s, flight_test::idle(), 2.0F);
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Floor);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(6.17, 0.02));
    const sim::QuadState& q = s.quad.state();
    CHECK(q.on_ground);
    CHECK_THAT(q.position_m.z, WithinAbs(-4.2, 1e-6));
}

TEST_CASE("floors: from a roof the quad arms, takes off and lands again", "[floors]") {
    const Slab slab = roof();
    sim::SimState s = placed(slab, {.x = 0.0F, .y = 0.0F, .z = -4.2F});
    s.quad.state().on_ground = true;
    fc::RcInput rc = flight_test::idle(fc::Mode::Angle);
    flight_test::run(s, rc, 1.5F); // the gyro calibrates
    rc.arm_switch = true;
    flight_test::run(s, rc, 0.1F);
    REQUIRE(s.controller.state().arm_state == fc::ArmState::Armed);
    CHECK_THAT(s.quad.state().position_m.z, WithinAbs(-4.2, 1e-6)); // still on the roof

    rc.throttle = flight_test::hover_throttle(s) + 0.1F;
    flight_test::run(s, rc, 0.5F);
    CHECK_FALSE(s.quad.state().on_ground);
    CHECK(s.quad.state().position_m.z < -4.6F); // climbing off the roof

    // 1 m above the roof, still, and a little under hover throttle: it sinks onto the roof,
    // too slowly for a hard hit, and stays there.
    s.quad.state().position_m.z = -5.2F;
    s.quad.state().velocity_mps = {};
    rc.throttle = flight_test::hover_throttle(s) - 0.03F;
    CHECK(flight_test::run(s, rc, 3.0F).empty());
    CHECK(s.quad.state().on_ground);
    CHECK_THAT(s.quad.state().position_m.z, WithinAbs(-4.2, 1e-6));
}

TEST_CASE("floors: a roof's side and underside bounce the quad off, and report a fast hit",
          "[floors]") {
    const float speed_mps = GENERATE(2.0F, 4.0F);
    CAPTURE(speed_mps);
    const bool hard = speed_mps > 3.0F;
    const Slab slab = roof();
    SECTION("flying north into its side") {
        sim::SimState s = placed(slab, {.x = -5.3F, .y = 0.0F, .z = -4.1F},
                                 {.x = speed_mps, .y = 0.0F, .z = 0.0F});
        const std::vector<sim::HardHit> hits = flight_test::run(s, flight_test::idle(), 0.2F);
        CHECK(hits.size() == (hard ? 1U : 0U));
        for (const sim::HardHit& hit : hits) {
            CHECK(hit.what == sim::HardHit::What::Surface);
            CHECK_THAT(hit.speed_mps, WithinAbs(4.0, 0.05));
        }
        CHECK(static_cast<double>(s.quad.state().position_m.x) <= -5.0 - kR + 1e-3);
    }
    SECTION("climbing into its underside") {
        // Slowed a little by gravity on the way: 1.7 or 3.9 m/s when it gets there.
        sim::SimState s = placed(slab, {.x = 0.0F, .y = 0.0F, .z = -3.8F},
                                 {.x = 0.0F, .y = 0.0F, .z = -speed_mps});
        const std::vector<sim::HardHit> hits = flight_test::run(s, flight_test::idle(), 0.1F);
        CHECK(hits.size() == (hard ? 1U : 0U));
        for (const sim::HardHit& hit : hits) {
            CHECK(hit.what == sim::HardHit::What::Surface);
            CHECK_THAT(hit.speed_mps, WithinAbs(3.9, 0.05));
        }
        CHECK(static_cast<double>(s.quad.state().position_m.z) >= -4.0 + kR - 1e-3);
    }
}

TEST_CASE("floors: clipping a roof's edge isn't a hit: the quad stands on a floor at its centre, "
          "and flies on over the roof",
          "[floors]") {
    // 12 cm above the roof's top, flying north at 10 m/s: where its ball meets the edge, the way
    // out points within 45 degrees of straight up, so the edge is a floor, and the quad's centre
    // is still 12 cm above it. Nothing hits the quad, and it flies on over the roof.
    const Slab slab = roof();
    sim::SimState s =
        placed(slab, {.x = -5.5F, .y = 0.0F, .z = -4.32F}, {.x = 10.0F, .y = 0.0F, .z = 0.0F});
    CHECK(flight_test::run(s, flight_test::idle(), 0.1F).empty());
    const sim::QuadState& q = s.quad.state();
    CHECK(q.position_m.x > -4.6F);
    CHECK(q.velocity_mps.x > 9.0F);
    CHECK(q.position_m.z < -4.2F); // above the roof
    CHECK_FALSE(q.on_ground);
}

TEST_CASE("floors: beside a roof the quad falls past it to the flat ground, wherever that is",
          "[floors]") {
    // Falling from 4.5 m up just north of the roof: the flat ground is at the pad's height unless
    // the map puts it lower, as one with floors of its own does.
    const float ground_z = GENERATE(0.0F, 3.0F);
    CAPTURE(ground_z);
    const Slab slab = roof();
    sim::SimState s = placed(slab, {.x = 5.3F, .y = 0.0F, .z = -4.5F}, {.x = 1.0F});
    s.ground_z_m = ground_z;
    flight_test::run(s, flight_test::idle(), 3.0F);
    const sim::QuadState& q = s.quad.state();
    CHECK(q.on_ground);
    CHECK(q.position_m.z == ground_z);
    CHECK(q.position_m.x > 5.3F);
}

TEST_CASE("floors: a floor below the flat ground is no ground: the flat ground stays solid",
          "[floors]") {
    // A slab whose top is 5 cm below the pad: the quad on the pad stays on the flat ground.
    const Slab below({.x = -5.0F, .y = -5.0F, .z = 0.05F}, {.x = 5.0F, .y = 5.0F, .z = 1.0F});
    sim::SimState s = placed(below, {});
    s.quad.state().on_ground = true;
    flight_test::run(s, flight_test::idle(), 1.0F);
    CHECK(s.quad.state().position_m.z == 0.0F);
    CHECK(s.quad.state().on_ground);
}
