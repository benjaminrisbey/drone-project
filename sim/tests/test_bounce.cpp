#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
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
#include <numbers>
#include <optional>
#include <vector>

using Catch::Matchers::WithinAbs;

// The quad bouncing off what it hits, however hard: a map's surfaces (collide()) and the ground
// (step_body). A hit that would have crashed a real quad is only reported (HardHit).
//
// The expected values are worked out by hand from quad.hpp's constants: a hit sends 30 % of the
// speed into a surface back (kRestitution); friction takes at most half the push off the slide
// along it (kFriction); and friction's torque over the quad's inertia sets it turning, up to
// 1 rad/s (kMaxHitSpinRps). The surfaces are planes, so the geometry is exact.

namespace {

constexpr float kDt = 0.001F;
constexpr double kDtS = kDt; // the same, for working out expected values
constexpr double kR = sim::kQuadRadiusM;
constexpr double kG = sim::kStandardGravity;
// Where a collision leaves the quad: this far short of just touching (sim::kContactSlopM), so
// that it is still touching at the next step.
constexpr double kSlop = sim::kContactSlopM;

// Everything beyond the plane through `point` is solid; `normal` is its way out.
class Plane final : public sim::Surfaces {
public:
    Plane(fc::Vec3 point, fc::Vec3 normal) : point_(point), normal_(fc::normalized(normal)) {}

    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 centre,
                                                              float radius_m) const override {
        const float depth_m = radius_m - fc::dot(centre - point_, normal_);
        if (depth_m <= 0.0F) {
            return std::nullopt;
        }
        return sim::Contact{.normal = normal_, .depth_m = depth_m};
    }

private:
    fc::Vec3 point_;
    fc::Vec3 normal_;
};

// A wall whose south face is 10 m north: its way out is south.
Plane wall_ahead() {
    return {{.x = 10.0F, .y = 0.0F, .z = 0.0F}, {.x = -1.0F, .y = 0.0F, .z = 0.0F}};
}

// A roof whose top is 4 m up: its way out is up.
Plane roof() {
    return {{.x = 0.0F, .y = 0.0F, .z = -4.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}};
}

// A level quad, 1 mm into the wall ahead, moving at `velocity`.
sim::QuadState at_the_wall(fc::Vec3 velocity) {
    sim::QuadState s;
    s.position_m = {.x = static_cast<float>(10.0 - kR) + 0.001F, .y = 0.0F, .z = -2.0F};
    s.velocity_mps = velocity;
    s.on_ground = false;
    return s;
}

// A level quad, 1 mm into the roof, moving at `velocity`.
sim::QuadState on_the_roof(fc::Vec3 velocity) {
    sim::QuadState s;
    s.position_m = {.x = 0.0F, .y = 0.0F, .z = static_cast<float>(-4.0 - kR) + 0.001F};
    s.velocity_mps = velocity;
    s.on_ground = false;
    return s;
}

// A quad with no air drag, so its speeds before and after a hit can be worked out exactly.
sim::QuadParams no_drag() {
    sim::QuadParams p;
    p.drag_area_m2 = {};
    p.rotor_drag_ns_per_m = 0.0F;
    return p;
}

void check_vec(fc::Vec3 v, double x, double y, double z, double margin) {
    CHECK_THAT(v.x, WithinAbs(x, margin));
    CHECK_THAT(v.y, WithinAbs(y, margin));
    CHECK_THAT(v.z, WithinAbs(z, margin));
}

} // namespace

// ---------------------------------------------------------------------------
// One hit: the rebound, friction, the turn
// ---------------------------------------------------------------------------

TEST_CASE("bounce: a hit sends 30 % of the speed into a surface back, a touch under 0.5 m/s none",
          "[bounce]") {
    const auto [into_mps, back_mps] = GENERATE(table<float, double>({
        {2.0F, 0.6},
        {10.0F, 3.0},
        {0.6F, 0.18},
        {0.4F, 0.0}, // a touch: it just stops against the wall
    }));
    CAPTURE(into_mps);
    const Plane wall = wall_ahead();
    sim::QuadState s = at_the_wall({.x = into_mps, .y = 0.0F, .z = 0.0F});
    const std::optional<sim::HardHit> hit = sim::collide(s, sim::QuadParams{}, wall, kDt);
    CHECK_THAT(s.velocity_mps.x, WithinAbs(-back_mps, 1e-5));
    // Pushed back out, to half a millimetre short of just touching.
    CHECK_THAT(s.position_m.x, WithinAbs(10.0 - kR + kSlop, 1e-5));
    CHECK(fc::length(s.rate_rps) == 0.0F);       // head-on: nothing turns it
    CHECK(hit.has_value() == (into_mps > 3.0F)); // only 10 m/s is a hard hit
}

TEST_CASE("bounce: friction slows the slide along a surface by half the push, at most",
          "[bounce]") {
    // A hit at 2 m/s pushes 2.6 m/s, stopping the 2 and sending 30 % back, so friction takes up
    // to 1.3 m/s off the slide, never more than the slide. A touch at 0.4 m/s pushes 0.4 m/s, so
    // friction takes 0.2 off.
    const auto [into_mps, along_mps, after_x, after_y] =
        GENERATE(table<float, float, double, double>({
            {2.0F, 3.0F, -0.6, 1.7},
            {2.0F, 1.0F, -0.6, 0.0},
            {0.4F, 3.0F, 0.0, 2.8},
        }));
    CAPTURE(into_mps, along_mps);
    const Plane wall = wall_ahead();
    sim::QuadState s = at_the_wall({.x = into_mps, .y = along_mps, .z = 0.0F});
    sim::collide(s, sim::QuadParams{}, wall, kDt);
    check_vec(s.velocity_mps, after_x, after_y, 0.0, 1e-5);
}

TEST_CASE("bounce: a hit's friction turns the quad through its lever arm, as its inertia says",
          "[bounce]") {
    // A hit at 0.6 m/s, sliding at 1 cm/s: friction stops the slide, an impulse of m x 0.01 m/s
    // at the ball's surface, 0.15 m from the centre. Torque = r x F.
    const sim::QuadParams p;
    const double impulse_ns = static_cast<double>(p.mass_kg) * 0.01;
    SECTION("sliding east along a wall: its north side is held back, and it yaws anticlockwise") {
        const Plane wall = wall_ahead();
        sim::QuadState s = at_the_wall({.x = 0.6F, .y = 0.01F, .z = 0.0F});
        sim::collide(s, p, wall, kDt);
        check_vec(s.rate_rps, 0.0, 0.0, -kR * impulse_ns / static_cast<double>(p.inertia_kgm2.z),
                  1e-5);
    }
    SECTION("sliding north across a roof: its underside is held back, and it pitches nose down") {
        const Plane top = roof();
        sim::QuadState s = on_the_roof({.x = 0.01F, .y = 0.0F, .z = 0.6F});
        sim::collide(s, p, top, kDt);
        check_vec(s.rate_rps, 0.0, -kR * impulse_ns / static_cast<double>(p.inertia_kgm2.y), 0.0,
                  1e-5);
    }
}

TEST_CASE(
    "bounce: however hard the hit, it never turns the quad faster than 1 rad/s about that axis",
    "[bounce]") {
    // 10 m/s at 45 degrees into the wall: friction takes 4.6 m/s off the slide, which on its own
    // would yaw the quad anticlockwise at 81 rad/s.
    const Plane wall = wall_ahead();
    const fc::Vec3 glancing{.x = 7.07F, .y = 7.07F, .z = 0.0F};
    const double decay = std::exp(-kDt / sim::kTouchSpinDecayS); // the touch's own damping
    SECTION("from still: 1 rad/s") {
        sim::QuadState s = at_the_wall(glancing);
        sim::collide(s, sim::QuadParams{}, wall, kDt);
        check_vec(s.rate_rps, 0.0, 0.0, -sim::kMaxHitSpinRps, 1e-5);
    }
    SECTION("turning that way already: still 1 rad/s") {
        sim::QuadState s = at_the_wall(glancing);
        s.rate_rps.z = -1.0F;
        sim::collide(s, sim::QuadParams{}, wall, kDt);
        CHECK_THAT(s.rate_rps.z, WithinAbs(-sim::kMaxHitSpinRps, 1e-5));
    }
    SECTION("turning the other way: turned round, to 1 rad/s") {
        sim::QuadState s = at_the_wall(glancing);
        s.rate_rps.z = 0.5F;
        sim::collide(s, sim::QuadParams{}, wall, kDt);
        CHECK_THAT(s.rate_rps.z, WithinAbs(-sim::kMaxHitSpinRps, 1e-5));
    }
    SECTION("turning that way faster: the hit adds nothing") {
        sim::QuadState s = at_the_wall(glancing);
        s.rate_rps.z = -3.0F;
        sim::collide(s, sim::QuadParams{}, wall, kDt);
        CHECK_THAT(s.rate_rps.z, WithinAbs(-3.0 * decay, 1e-5));
    }
}

TEST_CASE("bounce: the accelerometer feels a hit's push, as a force over the step", "[bounce]") {
    // Head-on at 2 m/s, hovering: the push changes the velocity by 2.6 m/s south in 1 ms, so
    // 2600 m/s^2 along the level quad's -x (its tail), on top of the thrust's 1 g up.
    const Plane wall = wall_ahead();
    sim::QuadState s = at_the_wall({.x = 2.0F, .y = 0.0F, .z = 0.0F});
    s.specific_force_mps2 = {.x = 0.0F, .y = 0.0F, .z = static_cast<float>(-kG)};
    sim::collide(s, sim::QuadParams{}, wall, kDt);
    check_vec(s.specific_force_mps2, -2.6 / kDtS, 0.0, -kG, 1e-2);
}

TEST_CASE("bounce: a quad moving away from a surface is left alone", "[bounce]") {
    sim::QuadState s = at_the_wall({.x = -1.0F, .y = 2.0F, .z = 0.5F});
    s.rate_rps = {.x = 0.3F, .y = -0.2F, .z = 0.1F};
    const sim::QuadState before = s;
    sim::bounce(s, sim::QuadParams{}, {.x = -1.0F, .y = 0.0F, .z = 0.0F}, sim::kQuadRadiusM, kDt);
    for (const auto field : {&sim::QuadState::velocity_mps, &sim::QuadState::rate_rps,
                             &sim::QuadState::specific_force_mps2}) {
        CHECK((s.*field).x == (before.*field).x);
        CHECK((s.*field).y == (before.*field).y);
        CHECK((s.*field).z == (before.*field).z);
    }
}

// ---------------------------------------------------------------------------
// Staying in touch: scraping, resting, a spin dying away
// ---------------------------------------------------------------------------

TEST_CASE("bounce: scraping along a wall, friction slows the quad but doesn't turn it",
          "[bounce]") {
    // Pitched 20 degrees into the wall with the thrust that holds it up, sliding east at 2 m/s:
    // the thrust presses it into the wall at g tan 20 degrees, so friction slows the slide at half
    // that. Each step's push is only a touch, and a touch turns nothing.
    const sim::QuadParams p = no_drag();
    const Plane wall = wall_ahead();
    const float lean = fc::deg_to_rad(20.0F);
    sim::QuadState s = at_the_wall({.x = 0.0F, .y = 2.0F, .z = 0.0F});
    s.position_m.x = static_cast<float>(10.0 - kR);
    s.attitude = fc::from_euler({.roll_rad = 0.0F, .pitch_rad = -lean, .yaw_rad = 0.0F});
    const float t = sim::hover_thrust_n(p) / std::cos(lean);
    const std::array<float, 4> thrust{t, t, t, t};
    double off_the_wall_m = 0.0;  // the furthest it got from touching the wall
    double into_the_wall_m = 0.0; // and the furthest past touching it
    float fastest_mps = 0.0F;     // across the wall, into it or away
    for (int i = 0; i < 1000; ++i) {
        sim::step_body(s, p, thrust, kDt);
        sim::collide(s, p, wall, kDt);
        const double past_touching_m = static_cast<double>(s.position_m.x) - (10.0 - kR);
        off_the_wall_m = std::max(off_the_wall_m, -past_touching_m);
        into_the_wall_m = std::max(into_the_wall_m, past_touching_m);
        fastest_mps = std::max(fastest_mps, std::fabs(s.velocity_mps.x));
    }
    CHECK_THAT(s.velocity_mps.y,
               WithinAbs(2.0 - (0.5 * kG * std::tan(20.0 * std::numbers::pi / 180.0)), 1e-3));
    // Against the wall all along, no rebound and no jitter: never off it, never further in than
    // a collision leaves it, and never moving across it at all.
    CHECK(off_the_wall_m < 1e-5);
    CHECK(into_the_wall_m < kSlop + 1e-5);
    CHECK(fastest_mps == 0.0F);
    CHECK(fc::length(s.rate_rps) == 0.0F);
    CHECK_THAT(s.velocity_mps.z, WithinAbs(0.0, 1e-4));
}

TEST_CASE("bounce: resting against a wall in angle mode, the quad doesn't jitter", "[bounce]") {
    // Hovering 3 m up, 5 cm short of the wall, then leaning into it at half pitch stick: it meets
    // the wall and leans there. Over the next second it stays touching.
    const Plane wall({.x = 1.5F, .y = 0.0F, .z = 0.0F}, {.x = -1.0F, .y = 0.0F, .z = 0.0F});
    sim::SimState s;
    s.surfaces = &wall;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 3.0F);
    sim::QuadState& q = s.quad.state();
    q.position_m.x = static_cast<float>(1.5 - kR) - 0.05F;
    rc.pitch = 0.5F;
    flight_test::run(s, rc, 1.0F);
    const float height_m = -q.position_m.z;
    double off_the_wall_m = 0.0;  // the furthest it got from touching the wall
    double into_the_wall_m = 0.0; // and the furthest past touching it
    float fastest_mps = 0.0F;
    int hard_hits = 0;
    const int steps = flight_test::steps_in(1.0F);
    for (int i = 0; i < steps; ++i) {
        hard_hits += sim::step(s, rc, flight_test::kDt) ? 1 : 0;
        const double past_touching_m = static_cast<double>(q.position_m.x) - (1.5 - kR);
        off_the_wall_m = std::max(off_the_wall_m, -past_touching_m);
        into_the_wall_m = std::max(into_the_wall_m, past_touching_m);
        fastest_mps = std::max(fastest_mps, std::fabs(q.velocity_mps.x));
    }
    // Never off the wall, and never further into it than a collision leaves it.
    CHECK(off_the_wall_m < 1e-5);
    CHECK(into_the_wall_m < kSlop + 1e-5);
    CHECK(fastest_mps < 1e-3F);
    CHECK_THAT(-q.position_m.z, WithinAbs(height_m, 0.05));
    CHECK(hard_hits == 0);
}

TEST_CASE("bounce: resting on a roof, a spinning quad stops turning, and doesn't roll",
          "[bounce]") {
    // Disarmed on a roof (a map's surface, not a floor), turning on all three axes: each step it
    // touches the roof, and its turning dies away with a 0.1 s time constant (kTouchSpinDecayS).
    const sim::QuadParams p;
    const Plane top = roof();
    sim::QuadState s = on_the_roof({});
    s.rate_rps = {.x = 2.0F, .y = -1.0F, .z = 1.5F};
    const double spin_rps = fc::length(s.rate_rps);
    const std::array<float, 4> off{};
    for (int i = 0; i < 500; ++i) {
        sim::step_body(s, p, off, kDt);
        sim::collide(s, p, top, kDt);
    }
    CHECK(static_cast<double>(fc::length(s.rate_rps)) < spin_rps * std::exp(-0.5 / 0.1) * 1.1);
    CHECK_THAT(s.position_m.x, WithinAbs(0.0, 1e-6)); // the spin doesn't roll it along
    CHECK_THAT(s.position_m.y, WithinAbs(0.0, 1e-6));
    CHECK_THAT(-s.position_m.z, WithinAbs(4.0 + kR, 1e-3));
}

// ---------------------------------------------------------------------------
// The ground
// ---------------------------------------------------------------------------

TEST_CASE("bounce: coming down hard, the quad bounces off the ground, and the hit is reported",
          "[bounce]") {
    // 1 mm up, coming down at 5 m/s and flying north at 8 m/s, the motors off: one step's gravity
    // later it touches down at 5.0098 m/s, over 3 m/s. 30 % of that comes back, and friction takes
    // half of the 1.3 x 5.0098 m/s push off its speed north. The ground touches it at its centre,
    // so nothing turns it.
    const sim::QuadParams p = no_drag();
    sim::QuadState s;
    s.position_m.z = -0.001F;
    s.velocity_mps = {.x = 8.0F, .y = 0.0F, .z = 5.0F};
    s.on_ground = false;
    const std::optional<sim::HardHit> hit = sim::step_body(s, p, {}, kDt);
    const double into = 5.0 + (kG * kDtS);
    check_vec(s.velocity_mps, 8.0 - (0.5 * 1.3 * into), 0.0, -0.3 * into, 1e-4);
    CHECK(s.position_m.z == 0.0F);
    CHECK_FALSE(s.on_ground); // in the air again
    CHECK(fc::length(s.rate_rps) == 0.0F);
    REQUIRE(hit);
    CHECK(hit->what == sim::HardHit::What::Ground);
    CHECK_THAT(hit->speed_mps, WithinAbs(into, 1e-4));
    CHECK(hit->tilt_rad == 0.0F);
}

TEST_CASE("bounce: off a sloping floor, the quad bounces back along the floor's way out",
          "[bounce]") {
    // Coming down at 5 m/s onto a floor sloping 30 degrees, rising to the north: 4.34 m/s into it,
    // and 2.50 m/s along it, which friction stops (half the push is 2.82 m/s). So it leaves along
    // the floor's way out, up and south, at 30 % of 4.34 m/s.
    const sim::QuadParams p = no_drag();
    const float slope = fc::deg_to_rad(30.0F);
    const sim::Ground floor{.z_m = 0.0F,
                            .normal = {.x = -std::sin(slope), .y = 0.0F, .z = -std::cos(slope)},
                            .floor = true};
    sim::QuadState s;
    s.position_m.z = -0.001F;
    s.velocity_mps = {.x = 0.0F, .y = 0.0F, .z = 5.0F};
    s.on_ground = false;
    const std::optional<sim::HardHit> hit = sim::step_body(s, p, {}, kDt, floor);
    const double into = (5.0 + (kG * kDtS)) * std::cos(30.0 * std::numbers::pi / 180.0);
    check_vec(s.velocity_mps, 0.3 * into * static_cast<double>(floor.normal.x), 0.0,
              0.3 * into * static_cast<double>(floor.normal.z), 1e-4);
    CHECK_FALSE(s.on_ground);
    // Over 3 m/s into a floor: reported, as a floor, at the speed along its way out.
    REQUIRE(hit);
    CHECK(hit->what == sim::HardHit::What::Floor);
    CHECK_THAT(hit->speed_mps, WithinAbs(into, 1e-4));
}

TEST_CASE("bounce: touching down slower than 0.5 m/s, the quad just lands", "[bounce]") {
    sim::QuadState s;
    s.position_m.z = -0.0001F;
    s.velocity_mps = {.x = 0.0F, .y = 0.0F, .z = 0.4F};
    s.on_ground = false;
    CHECK_FALSE(sim::step_body(s, sim::QuadParams{}, {}, kDt));
    CHECK(s.on_ground);
    CHECK(fc::length(s.velocity_mps) == 0.0F);
}

// ---------------------------------------------------------------------------
// Hard hits, in the simulation
// ---------------------------------------------------------------------------

TEST_CASE("bounce: a fast hit is reported, bounces the quad, and angle mode flies on level",
          "[bounce]") {
    // Hovering in angle mode 3 m up, hitting a wall at 8 m/s, 45 degrees off head-on: over 5 m/s
    // into the wall, which would have crashed a real quad. The wall bounces it back and turns it,
    // and the controller levels it and stops the turn.
    const Plane wall({.x = 1.5F, .y = 0.0F, .z = 0.0F}, {.x = -1.0F, .y = 0.0F, .z = 0.0F});
    sim::SimState s;
    s.surfaces = &wall;
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 3.0F);
    sim::QuadState& q = s.quad.state();
    q.position_m.x = 0.5F;
    q.velocity_mps = {.x = 5.66F, .y = 5.66F, .z = 0.0F};
    const std::vector<sim::HardHit> hits = flight_test::run(s, rc, 0.3F); // the hit: 0.15 s in
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Surface);
    CHECK(hits[0].speed_mps > 5.0F);
    CHECK(hits[0].speed_mps < 5.66F);
    CHECK(q.velocity_mps.x < -1.0F); // on its way back from the wall
    CHECK(flight_test::run(s, rc, 1.0F).empty());
    CHECK(fc::tilt_rad(q.attitude) < fc::deg_to_rad(2.0F));
    CHECK(fc::length(q.rate_rps) < 0.05F);
    CHECK(-q.position_m.z > 2.5F); // still flying, near where it was
    CHECK(-q.position_m.z < 4.0F);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("bounce: a disarmed quad dropped from 10 m bounces, then lies still, its first two "
          "touchdowns reported",
          "[bounce]") {
    // Slowed a little by drag, it lands at 13 m/s: up again at 3.9, 1.2 and 0.35 m/s, then it
    // comes down too slowly to bounce. Only the first two touchdowns are faster than 3 m/s.
    sim::SimState s;
    sim::QuadState& q = s.quad.state();
    q.position_m.z = -10.0F;
    q.on_ground = false;
    int touchdowns = 0;
    bool was_up = true;
    std::vector<sim::HardHit> hits;
    const int steps = flight_test::steps_in(4.0F);
    for (int i = 0; i < steps; ++i) {
        const std::optional<sim::HardHit> hit = sim::step(s, flight_test::idle(), flight_test::kDt);
        touchdowns += (was_up && q.position_m.z == 0.0F) ? 1 : 0;
        was_up = q.position_m.z < 0.0F;
        if (hit) {
            hits.push_back(*hit);
        }
    }
    CHECK(q.on_ground);
    CHECK(fc::length(q.velocity_mps) == 0.0F);
    CHECK(touchdowns == 4);
    REQUIRE(hits.size() == 2);
    CHECK(hits[0].what == sim::HardHit::What::Ground);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(13.0, 0.1));
    CHECK_THAT(hits[1].speed_mps, WithinAbs(3.9, 0.1));
}
