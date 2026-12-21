#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include "flight_helpers.hpp"
#include <sim/foliage.hpp>
#include <sim/quad.hpp>
#include <sim/simulation.hpp>
#include <sim/surfaces.hpp>
#include <sim/world.hpp>

#include <cmath>
#include <optional>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

// The quad pushing through foliage, here a slab with nothing in it to hit.

namespace {

constexpr float kDt = 0.001F;

// Foliage `thickness` thick between north_from_m and north_to_m, and open air everywhere else.
class Slab final : public sim::Surfaces {
public:
    Slab(float north_from_m, float north_to_m, float thickness)
        : from_m_(north_from_m), to_m_(north_to_m), thickness_(thickness) {}

    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 /*centre*/,
                                                              float /*radius_m*/) const override {
        return std::nullopt;
    }

    [[nodiscard]] float foliage(fc::Vec3 centre, float /*radius_m*/) const override {
        return centre.x >= from_m_ && centre.x <= to_m_ ? thickness_ : 0.0F;
    }

private:
    float from_m_;
    float to_m_;
    float thickness_;
};

// Foliage everywhere.
Slab everywhere(float thickness) {
    return {-1e6F, 1e6F, thickness};
}

sim::QuadState flying(fc::Vec3 position, fc::Vec3 velocity) {
    sim::QuadState s;
    s.position_m = position;
    s.velocity_mps = velocity;
    s.on_ground = false;
    return s;
}

// The spread of the twist foliage gives a quad held at `velocity` for `seconds`: the root mean
// square of each body axis's twist, sampled every step after the 0.1 s it takes to build up.
fc::Vec3 twist_spread(float thickness, fc::Vec3 velocity, float seconds = 20.0F) {
    const Slab foliage = everywhere(thickness);
    sim::Foliage f;
    fc::Vec3 sum{};
    int n = 0;
    const auto steps = std::lround(seconds / kDt);
    for (long i = 0; i < steps; ++i) {
        sim::QuadState s = flying({}, velocity);
        f.push_through(s, &foliage, kDt);
        if (i >= 100) {
            const fc::Vec3 t = f.twist_rps2();
            sum += fc::elementwise_product(t, t);
            ++n;
        }
    }
    const fc::Vec3 mean = sum / static_cast<float>(n);
    return {.x = std::sqrt(mean.x), .y = std::sqrt(mean.y), .z = std::sqrt(mean.z)};
}

// What fly_north() saw.
struct Crossing {
    sim::QuadState at_end;
    float speed_in_mps{-1.0F}; // as it reached 10 m north
    float max_tilt_off_deg{};  // the most it leaned other than as the stick asked, from there on
    int hard_hits{};           // steps with a hit that would have crashed a real quad
};

// An armed quad in angle mode, 3 m up, flying north from the pad at 6 m/s, the pitch stick holding
// a 16.5 degree lean (0.3 of angle mode's 55 degrees), into whatever foliage `surfaces` has from
// 10 m north, which acts as `params` say. Flown until it passes north_m, or for 4 s.
Crossing fly_north(const sim::Surfaces& surfaces, float north_m,
                   const sim::FoliageParams& params = {}) {
    // Angle mode reads the stick through the rates: 0.3 of the full lean is the stick that asks
    // for 0.3 of the full-stick rate.
    constexpr float kLean = 0.3F;
    const fc::RateConfig rates;
    const float stick = flight_test::stick_for_rate(
        kLean * rates.max_rate_dps.y, rates.center_dps.y, rates.max_rate_dps.y, rates.expo.y);
    sim::SimState s;
    s.surfaces = &surfaces;
    s.foliage = sim::Foliage(params);
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 3.0F);
    sim::QuadState& q = s.quad.state();
    q.position_m.x = 0.0F;
    q.velocity_mps = {.x = 6.0F, .y = 0.0F, .z = 0.0F};
    rc.pitch = stick;
    Crossing c;
    // Pitch forward is nose down.
    const float asked_pitch_rad = -kLean * fc::deg_to_rad(55.0F);
    // The whole simulation, at its own step (the foliage alone, below, is pushed through at
    // kDt, a millisecond: it is given its step and doesn't mind which).
    const int most_steps = flight_test::steps_in(4.0F);
    for (int i = 0; i < most_steps && q.position_m.x < north_m; ++i) {
        c.hard_hits += sim::step(s, rc, flight_test::kDt) ? 1 : 0;
        if (q.position_m.x >= 10.0F) {
            if (c.speed_in_mps < 0.0F) {
                c.speed_in_mps = fc::length(q.velocity_mps);
            }
            const fc::Euler e = fc::to_euler(q.attitude);
            const float off_rad = std::hypot(e.roll_rad, e.pitch_rad - asked_pitch_rad);
            c.max_tilt_off_deg = std::fmax(c.max_tilt_off_deg, off_rad * 57.29578F);
        }
    }
    c.at_end = q;
    return c;
}

} // namespace

TEST_CASE("foliage: a World has none, and the quad in it never feels foliage", "[foliage]") {
    // A World, as in the raylib window: fierce foliage settings change nothing, step for step.
    const sim::World world({{.a = {.x = 10.0F, .y = -5.0F, .z = -4.0F},
                             .b = {.x = 10.0F, .y = 5.0F, .z = -4.0F},
                             .c = {.x = 10.0F, .y = 0.0F, .z = 0.0F}}});
    CHECK(world.foliage({.x = 9.9F, .y = 0.0F, .z = -2.0F}, sim::kQuadRadiusM) == 0.0F);

    sim::SimState plain;
    sim::SimState fierce;
    plain.surfaces = &world;
    fierce.surfaces = &world;
    fierce.foliage =
        sim::Foliage(sim::FoliageParams{.drag_per_s = 1000.0F, .shake_rps2_per_mps = 1000.0F}, 99);
    fc::RcInput rc = flight_test::take_off(plain, fc::Mode::Angle, 3.0F);
    flight_test::take_off(fierce, fc::Mode::Angle, 3.0F);
    rc.pitch = 0.3F;
    rc.roll = 0.2F;
    flight_test::run(plain, rc, 2.0F);
    flight_test::run(fierce, rc, 2.0F);
    const sim::QuadState& a = plain.quad.state();
    const sim::QuadState& b = fierce.quad.state();
    CHECK(a.position_m.x == b.position_m.x);
    CHECK(a.position_m.y == b.position_m.y);
    CHECK(a.position_m.z == b.position_m.z);
    CHECK(a.velocity_mps.x == b.velocity_mps.x);
    CHECK(a.rate_rps.x == b.rate_rps.x);
    CHECK(a.rate_rps.z == b.rate_rps.z);
    CHECK(fierce.foliage.twist_rps2().x == 0.0F);
}

TEST_CASE("foliage: it slows the quad in proportion to its speed, and the accelerometer feels it",
          "[foliage]") {
    // Half the thickest foliage: a slowing of drag_per_s / 2 = 1 per second, so 1 m/s^2 for each
    // m/s, against the way it moves.
    const Slab foliage = everywhere(0.5F);
    const float speed_mps = GENERATE(2.0F, 8.0F);
    CAPTURE(speed_mps);
    sim::Foliage f;
    const fc::Vec3 velocity{.x = speed_mps * 0.6F, .y = 0.0F, .z = -speed_mps * 0.8F};
    sim::QuadState s = flying({}, velocity);
    s.specific_force_mps2 = {};
    f.push_through(s, &foliage, kDt);
    const fc::Vec3 slowing_mps2 = (s.velocity_mps - velocity) / kDt;
    CHECK_THAT(fc::length(slowing_mps2), WithinRel(static_cast<double>(speed_mps), 1e-3));
    CHECK_THAT(fc::dot(slowing_mps2, velocity) / (fc::length(slowing_mps2) * speed_mps),
               WithinAbs(-1.0, 1e-5));
    // Level, so the body frame is the world's: the accelerometer reads the slowing.
    CHECK_THAT(s.specific_force_mps2.x, WithinAbs(slowing_mps2.x, 1e-3));
    CHECK_THAT(s.specific_force_mps2.z, WithinAbs(slowing_mps2.z, 1e-3));
}

TEST_CASE("foliage: flown straight through, the quad loses the same speed per metre at any speed",
          "[foliage]") {
    // 2 m of the thickest foliage, nothing else acting: dv/dx = -2 per second, so 4 m/s off,
    // whether it comes in at 10 m/s or at 5.
    const float speed_mps = GENERATE(5.0F, 10.0F);
    CAPTURE(speed_mps);
    const Slab foliage(0.0F, 2.0F, 1.0F);
    sim::Foliage f;
    sim::QuadState s = flying({.x = -0.5F, .y = 0.0F, .z = -3.0F}, {.x = speed_mps});
    while (s.position_m.x < 3.0F) {
        f.push_through(s, &foliage, kDt);
        s.position_m += s.velocity_mps * kDt;
    }
    CHECK_THAT(s.velocity_mps.x, WithinAbs(static_cast<double>(speed_mps) - 4.0, 0.02));
}

TEST_CASE("foliage: the shake grows with speed and thickness, mostly in roll and pitch, and "
          "never comes when still",
          "[foliage]") {
    const sim::FoliageParams p;
    const auto shake = static_cast<double>(p.shake_rps2_per_mps);
    const auto yaw_share = static_cast<double>(p.shake_yaw_share);
    const fc::Vec3 slow = twist_spread(1.0F, {.x = 3.0F});
    const fc::Vec3 fast = twist_spread(1.0F, {.x = 0.0F, .y = 6.0F, .z = 0.0F});
    const fc::Vec3 thin = twist_spread(0.5F, {.x = 0.0F, .y = 6.0F, .z = 0.0F});
    // Its spread is shake_rps2_per_mps for each m/s, times the thickness, whichever way the quad
    // goes; a tenth of that in yaw (shake_yaw_share).
    CHECK_THAT(slow.x, WithinRel(shake * 3.0, 0.1));
    CHECK_THAT(slow.y, WithinRel(shake * 3.0, 0.1));
    CHECK_THAT(fast.x, WithinRel(shake * 6.0, 0.1));
    CHECK_THAT(fast.z, WithinRel(yaw_share * shake * 6.0, 0.1));
    CHECK_THAT(thin.y, WithinRel(shake * 3.0, 0.1));
    // Still in the thickest foliage: neither slowed nor turned.
    const Slab foliage = everywhere(1.0F);
    sim::Foliage f;
    sim::QuadState s = flying({}, {});
    for (int i = 0; i < 1000; ++i) {
        f.push_through(s, &foliage, kDt);
    }
    CHECK(s.rate_rps.x == 0.0F);
    CHECK(s.rate_rps.y == 0.0F);
    CHECK(s.rate_rps.z == 0.0F);
}

TEST_CASE("foliage: the shake stops as the quad leaves it, and a quad on the ground is left alone",
          "[foliage]") {
    const Slab foliage(0.0F, 1.0F, 1.0F);
    sim::Foliage f;
    sim::QuadState s = flying({.x = 0.5F}, {.x = 5.0F});
    for (int i = 0; i < 50; ++i) {
        f.push_through(s, &foliage, kDt);
    }
    CHECK(fc::length(f.twist_rps2()) > 0.0F);
    s.position_m.x = 1.5F;
    const fc::Vec3 rate = s.rate_rps;
    const fc::Vec3 velocity = s.velocity_mps;
    f.push_through(s, &foliage, kDt);
    CHECK(fc::length(f.twist_rps2()) == 0.0F);
    CHECK(s.rate_rps.x == rate.x);
    CHECK(s.velocity_mps.x == velocity.x);

    const Slab thick = everywhere(1.0F);
    sim::QuadState resting = flying({}, {.x = 5.0F});
    resting.on_ground = true;
    f.push_through(resting, &thick, kDt);
    CHECK(resting.velocity_mps.x == 5.0F);
    CHECK(resting.rate_rps.x == 0.0F);
}

TEST_CASE("foliage: in the simulation the quad pushes through it, slowed and shaken but on course",
          "[foliage]") {
    // 3 m of the thickest foliage from 10 m north: the quad comes out the far side slower than
    // through open air, having hit nothing, its lean shaken by a few degrees. How many is the
    // luck of the shake: over twelve different ones it was 3 to 8 degrees (and 3 to 9 with the
    // simulation stepping at 1 kHz, where this one's draw happened to come out under 5).
    const Slab open(0.0F, 0.0F, 0.0F);
    const Slab crown(10.0F, 13.0F, 1.0F);
    const Crossing through_air = fly_north(open, 13.0F);
    const Crossing through_crown = fly_north(crown, 13.0F);
    REQUIRE(through_air.at_end.position_m.x >= 13.0F);
    REQUIRE(through_crown.at_end.position_m.x >= 13.0F);
    CHECK(through_crown.hard_hits == 0);
    CHECK(through_crown.speed_in_mps > 6.0F);
    const float lost_mps = through_air.at_end.velocity_mps.x - through_crown.at_end.velocity_mps.x;
    CHECK(lost_mps > 2.0F);
    CHECK(fc::length(through_crown.at_end.velocity_mps) > 1.0F);
    CHECK(through_crown.max_tilt_off_deg > 0.3F);
    CHECK(through_crown.max_tilt_off_deg < 10.0F);
    CHECK(through_air.max_tilt_off_deg < 0.3F);
    // The drag slows its sink as well as its way forward, so it comes out higher than through open
    // air; but no higher than the drag alone would leave it, give or take 35 cm: the props,
    // fighting the shake, don't lift it away. They do lift it a little: when the fight takes a
    // motor down to the motor idle, the mixer raises the others instead (27 cm in all with
    // Betaflight's gains, which fight harder than our first ones did: those made it 20).
    const Crossing drag_alone = fly_north(crown, 13.0F, {.shake_rps2_per_mps = 0.0F});
    CHECK(drag_alone.max_tilt_off_deg < 0.3F);
    CHECK_THAT(through_crown.at_end.position_m.z, WithinAbs(drag_alone.at_end.position_m.z, 0.35));
}

TEST_CASE("foliage: the same flight shakes the same way every time, another seed differently",
          "[foliage]") {
    const Slab crown(10.0F, 13.0F, 1.0F);
    const Crossing a = fly_north(crown, 13.0F);
    const Crossing b = fly_north(crown, 13.0F);
    CHECK(a.at_end.position_m.x == b.at_end.position_m.x);
    CHECK(a.at_end.position_m.y == b.at_end.position_m.y);
    CHECK(a.at_end.rate_rps.x == b.at_end.rate_rps.x);
    CHECK(a.at_end.rate_rps.y == b.at_end.rate_rps.y);

    // The shake alone, held at 6 m/s for a tenth of a second: seeds 1 and 2 twist differently.
    const Slab thick = everywhere(1.0F);
    sim::Foliage one(sim::FoliageParams{}, 1);
    sim::Foliage two(sim::FoliageParams{}, 2);
    sim::QuadState s1 = flying({}, {.x = 6.0F});
    sim::QuadState s2 = s1;
    for (int i = 0; i < 100; ++i) {
        s1.velocity_mps = {.x = 6.0F};
        s2.velocity_mps = {.x = 6.0F};
        one.push_through(s1, &thick, kDt);
        two.push_through(s2, &thick, kDt);
    }
    CHECK(s1.rate_rps.x != s2.rate_rps.x);
}
