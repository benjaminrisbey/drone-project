#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quad_layout.hpp>
#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <sim/quad.hpp>
#include <sim/step_clock.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

using Catch::Matchers::WithinAbs;

// Expected values come from the physics worked out by hand (a free fall covers g t^2 / 2; torque =
// force x lever arm), never from what the code returns. The world frame is North-East-Down, so
// height is -position_m.z.

namespace {

constexpr float kDt = 0.001F;
constexpr double kG = 9.80665;

// A quad 10 m up, still and level.
sim::QuadState airborne() {
    sim::QuadState s;
    s.position_m.z = -10.0F;
    s.on_ground = false;
    return s;
}

std::array<float, 4> equal(float thrust_n) {
    return {thrust_n, thrust_n, thrust_n, thrust_n};
}

// Hover thrust on every motor, plus `delta_n` on the motors marked in `more` and minus `delta_n`
// on the others. With two marked, the total still equals the weight.
std::array<float, 4> hover_plus(const sim::QuadParams& p, const std::array<bool, 4>& more,
                                float delta_n) {
    std::array<float, 4> t = equal(sim::hover_thrust_n(p));
    for (std::size_t i = 0; i < t.size(); ++i) {
        t[i] += more[i] ? delta_n : -delta_n;
    }
    return t;
}

// Steps the body for `seconds`. Returns the hard hits step_body reported, in order.
std::vector<sim::HardHit> run(sim::QuadState& s, const sim::QuadParams& p,
                              const std::array<float, 4>& thrust_n, float seconds) {
    std::vector<sim::HardHit> hits;
    const int steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < steps; ++i) {
        if (const std::optional<sim::HardHit> hit = sim::step_body(s, p, thrust_n, kDt)) {
            hits.push_back(*hit);
        }
    }
    return hits;
}

sim::QuadParams no_drag() {
    sim::QuadParams p;
    p.drag_area_m2 = {};
    p.rotor_drag_ns_per_m = 0.0F;
    return p;
}

// Only the body's drag, or only the props' (rotor) drag.
sim::QuadParams body_drag_only() {
    sim::QuadParams p;
    p.rotor_drag_ns_per_m = 0.0F;
    return p;
}

sim::QuadParams rotor_drag_only() {
    sim::QuadParams p;
    p.drag_area_m2 = {};
    return p;
}

// A quad high enough up to fall for a long time.
sim::QuadState very_high(const fc::Euler& attitude) {
    sim::QuadState s;
    s.position_m.z = -5000.0F;
    s.on_ground = false;
    s.attitude = fc::from_euler(attitude);
    return s;
}

// 1/2 rho, for drag = 1/2 rho CdA v^2.
constexpr double kHalfRho = 0.5 * 1.225;

} // namespace

// ---------------------------------------------------------------------------
// Forces: gravity, thrust, drag
// ---------------------------------------------------------------------------

TEST_CASE("a free-falling quad drops 4.9 m in 1 s", "[quad]") {
    sim::QuadState s = airborne();
    run(s, no_drag(), equal(0.0F), 1.0F);
    // g t^2 / 2 = 4.903 m. Stepping at 1 ms adds about 5 mm (velocity is updated first).
    CHECK_THAT(-s.position_m.z, WithinAbs(10.0 - (kG / 2.0), 0.01));
    CHECK_THAT(s.velocity_mps.z, WithinAbs(kG, 1e-3));
}

TEST_CASE("a free-falling quad's accelerometer reads zero", "[quad]") {
    sim::QuadState s = airborne();
    run(s, no_drag(), equal(0.0F), 0.1F);
    CHECK_THAT(fc::length(s.specific_force_mps2), WithinAbs(0.0, 1e-5));
}

TEST_CASE("a quad whose total thrust equals its weight doesn't accelerate", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, equal(sim::hover_thrust_n(p)), 2.0F);
    CHECK_THAT(s.position_m.z, WithinAbs(-10.0, 1e-3));
    CHECK_THAT(fc::length(s.velocity_mps), WithinAbs(0.0, 1e-3));
    CHECK_THAT(fc::length(s.rate_rps), WithinAbs(0.0, 1e-6));
}

TEST_CASE("far from the take-off point, a quad still covers the distance its speed says",
          "[quad]") {
    // At the simulator's own step, 125 us, where a float runs short. 100 m out, the smallest
    // change a position can show is 7.6 um, and a quad drifting at 2 cm/s moves 2.5 um a step:
    // added a step at a time, that rounded to no movement at all, and at 1 km 0.3 m/s rounded
    // up to 0.49 m/s. What it should cover is its velocity summed over the steps, added up here
    // in doubles.
    const float start_m = GENERATE(100.0F, 300.0F, 1000.0F, 4000.0F);
    const float speed_mps = GENERATE(0.02F, 0.1F, 0.3F, 3.0F);
    CAPTURE(start_m, speed_mps);
    const sim::QuadParams p = no_drag();
    sim::QuadState s = airborne();
    s.position_m.x = start_m;
    s.position_m.y = -start_m;
    s.velocity_mps = {.x = speed_mps, .y = -speed_mps / 2.0F, .z = 0.0F};

    double north_m = 0.0;
    double east_m = 0.0;
    const int steps = 10 * sim::kStepHz; // 10 s
    for (int i = 0; i < steps; ++i) {
        sim::step_body(s, p, equal(sim::hover_thrust_n(p)), sim::kStepDt);
        north_m += static_cast<double>(s.velocity_mps.x) * static_cast<double>(sim::kStepDt);
        east_m += static_cast<double>(s.velocity_mps.y) * static_cast<double>(sim::kStepDt);
    }

    // To within two of the smallest changes a position that far out can show.
    const float furthest_m = std::max(std::fabs(s.position_m.x), std::fabs(s.position_m.y));
    const double grain_m =
        2.0 * static_cast<double>(std::nextafter(furthest_m, 1.0e9F) - furthest_m);
    CHECK_THAT(static_cast<double>(s.position_m.x) - static_cast<double>(start_m),
               WithinAbs(north_m, grain_m));
    CHECK_THAT(static_cast<double>(s.position_m.y) + static_cast<double>(start_m),
               WithinAbs(east_m, grain_m));
}

TEST_CASE("a hovering quad's accelerometer reads 1 g up", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, equal(sim::hover_thrust_n(p)), 0.1F);
    CHECK_THAT(s.specific_force_mps2.x, WithinAbs(0.0, 1e-5));
    CHECK_THAT(s.specific_force_mps2.y, WithinAbs(0.0, 1e-5));
    CHECK_THAT(s.specific_force_mps2.z, WithinAbs(-kG, 1e-4));
}

TEST_CASE("a quad with more thrust than weight climbs", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, equal(sim::hover_thrust_n(p) * 1.5F), 0.5F);
    CHECK(s.position_m.z < -10.0F);
    CHECK(s.velocity_mps.z < 0.0F);
}

TEST_CASE("a rolled quad's thrust pushes it sideways, towards the low side", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.attitude =
        fc::from_euler({.roll_rad = fc::deg_to_rad(20.0F), .pitch_rad = 0.0F, .yaw_rad = 0.0F});
    run(s, p, equal(sim::hover_thrust_n(p)), 0.5F);
    CHECK(s.velocity_mps.y > 0.5F); // east: the right side is down
    CHECK(s.velocity_mps.z > 0.0F); // and it sinks: only cos 20 of the thrust holds it up
    CHECK_THAT(s.velocity_mps.x, WithinAbs(0.0, 1e-4));
}

TEST_CASE("the body's drag grows with the square of its speed", "[quad]") {
    // No thrust, so no rotor drag: the accelerometer feels only the body's drag, 1/2 rho CdA v^2 /
    // m, worked out from the velocity before the step.
    const float speed = GENERATE(5.0F, 10.0F, 20.0F);
    CAPTURE(speed);
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.velocity_mps = {.x = speed, .y = 0.0F, .z = 0.0F};
    sim::step_body(s, p, equal(0.0F), kDt);
    const double v = speed;
    const double expected = -kHalfRho * 0.0065 * v * v / 0.59;
    CHECK_THAT(s.specific_force_mps2.x, WithinAbs(expected, 1e-4));
}

TEST_CASE("a falling quad reaches the speed where its drag equals its weight", "[quad]") {
    // m g = 1/2 rho CdA v^2, so v = sqrt(2 m g / (rho CdA)), with the area the air meets: the top
    // falling flat, the front nose-down, the side rolled onto its side. Falling, it feels no force
    // but drag, so at that speed its accelerometer reads 1 g, as if resting.
    const auto [roll_deg, pitch_deg, area_m2] = GENERATE(table<float, float, double>({
        {0.0F, 0.0F, 0.015},    // flat
        {0.0F, -90.0F, 0.0065}, // nose-down
        {90.0F, 0.0F, 0.008},   // on its side
    }));
    CAPTURE(roll_deg, pitch_deg);
    sim::QuadState s = very_high({.roll_rad = fc::deg_to_rad(roll_deg),
                                  .pitch_rad = fc::deg_to_rad(pitch_deg),
                                  .yaw_rad = 0.0F});
    run(s, sim::QuadParams{}, equal(0.0F), 40.0F);
    const double terminal = std::sqrt(2.0 * 0.59 * kG / (2.0 * kHalfRho * area_m2));
    CHECK_THAT(s.velocity_mps.z, WithinAbs(terminal, 0.01 * terminal));
    CHECK_THAT(fc::length(s.specific_force_mps2), WithinAbs(kG, 0.01));
}

TEST_CASE("the props' drag against sideways motion grows with the square root of thrust",
          "[quad]") {
    // k sqrt(T / W) v: 0.2 N per m/s at hover thrust, twice that at four times hover thrust, and
    // none with the props stopped.
    const float times_hover = GENERATE(0.0F, 1.0F, 4.0F);
    CAPTURE(times_hover);
    const sim::QuadParams p = rotor_drag_only();
    sim::QuadState s = airborne();
    s.velocity_mps = {.x = 5.0F, .y = 0.0F, .z = 0.0F};
    sim::step_body(s, p, equal(sim::hover_thrust_n(p) * times_hover), kDt);
    const double expected = -0.2 * std::sqrt(static_cast<double>(times_hover)) * 5.0 / 0.59;
    CHECK_THAT(s.specific_force_mps2.x, WithinAbs(expected, 1e-4));
}

TEST_CASE("the props' drag doesn't act along the thrust axis", "[quad]") {
    const sim::QuadParams p = rotor_drag_only();
    sim::QuadState s = airborne();
    s.velocity_mps = {.x = 0.0F, .y = 0.0F, .z = 5.0F}; // sinking
    sim::step_body(s, p, equal(sim::hover_thrust_n(p)), kDt);
    CHECK_THAT(s.specific_force_mps2.z, WithinAbs(-kG, 1e-4)); // thrust alone
}

TEST_CASE("a level quad coasting at hover thrust slows down", "[quad]") {
    // m dv/dt = -(k v + c v^2), with k the rotor drag at hover thrust and c = 1/2 rho CdA_x:
    //   v(t) = k v0 e^(-k t / m) / (k + c v0 (1 - e^(-k t / m)))
    // From 5 m/s that's 3.463 m/s after 1 s.
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.velocity_mps = {.x = 5.0F, .y = 0.0F, .z = 0.0F};
    run(s, p, equal(sim::hover_thrust_n(p)), 1.0F);
    const double k = 0.2;
    const double c = kHalfRho * 0.0065;
    const double decay = std::exp(-k * 1.0 / 0.59);
    const double expected = k * 5.0 * decay / (k + (c * 5.0 * (1.0 - decay)));
    CHECK_THAT(s.velocity_mps.x, WithinAbs(expected, 0.01));
}

TEST_CASE("slow, the props' drag is most of the drag, and it grows only in proportion to speed",
          "[quad]") {
    // At 2 m/s and hover thrust the props' drag, 0.2 x 2 = 0.4 N, is 25 times the body's
    // (1/2 rho CdA_x v^2 = 0.016 N): it's what stops a slow quad. From 2 to 30 m/s the props' drag
    // grows 15 times, the body's 15^2 = 225 times.
    const sim::QuadParams body = body_drag_only();
    const sim::QuadParams rotor = rotor_drag_only();
    const auto deceleration = [](const sim::QuadParams& p, float speed) {
        sim::QuadState s = airborne();
        s.velocity_mps = {.x = speed, .y = 0.0F, .z = 0.0F};
        sim::step_body(s, p, equal(sim::hover_thrust_n(p)), kDt);
        return -s.specific_force_mps2.x;
    };
    CHECK(deceleration(rotor, 2.0F) > 10.0F * deceleration(body, 2.0F));
    CHECK_THAT(deceleration(rotor, 30.0F) / deceleration(rotor, 2.0F), WithinAbs(15.0, 0.05));
    CHECK_THAT(deceleration(body, 30.0F) / deceleration(body, 2.0F), WithinAbs(225.0, 0.5));
}

TEST_CASE("negative thrust on a quad counts as zero: a prop can't pull", "[quad]") {
    sim::QuadState pulled = airborne();
    sim::QuadState falling = airborne();
    run(pulled, no_drag(), equal(-5.0F), 0.5F);
    run(falling, no_drag(), equal(0.0F), 0.5F);
    CHECK(pulled.position_m.z == falling.position_m.z);
}

// ---------------------------------------------------------------------------
// Torques: which way unequal thrusts turn the quad
// ---------------------------------------------------------------------------

TEST_CASE("more thrust on the quad's left motors rolls it right", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, hover_plus(p, {false, false, true, true}, 0.1F), 0.2F); // motors 3 and 4 are left
    CHECK(s.rate_rps.x > 0.0F);
    CHECK(fc::to_euler(s.attitude).roll_rad > 0.0F);
    CHECK_THAT(s.rate_rps.y, WithinAbs(0.0, 1e-4));
    CHECK_THAT(s.rate_rps.z, WithinAbs(0.0, 1e-4));
}

TEST_CASE("more thrust on the quad's front motors lifts its nose", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, hover_plus(p, {false, true, false, true}, 0.1F), 0.2F); // motors 2 and 4 are front
    CHECK(s.rate_rps.y > 0.0F);
    CHECK(fc::to_euler(s.attitude).pitch_rad > 0.0F);
    CHECK_THAT(s.rate_rps.x, WithinAbs(0.0, 1e-4));
    CHECK_THAT(s.rate_rps.z, WithinAbs(0.0, 1e-4));
}

TEST_CASE("more thrust on the quad's anticlockwise props yaws it clockwise", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    run(s, p, hover_plus(p, {false, true, true, false}, 0.1F), 0.2F); // motors 2 and 3
    CHECK(s.rate_rps.z > 0.0F);
    CHECK(fc::to_euler(s.attitude).yaw_rad > 0.0F);
    CHECK_THAT(s.rate_rps.x, WithinAbs(0.0, 1e-4));
    CHECK_THAT(s.rate_rps.y, WithinAbs(0.0, 1e-4));
}

TEST_CASE("the quad's roll torque matches the arm geometry", "[quad]") {
    // Left pair +1 N, right pair -1 N: torque = 4 x 1 N x (0.11 / sqrt 2) m about body x.
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    sim::step_body(s, p, hover_plus(p, {false, false, true, true}, 1.0F), kDt);
    const double torque_nm = 4.0 * 1.0 * (0.11 / std::numbers::sqrt2);
    CHECK_THAT(s.rate_rps.x, WithinAbs(torque_nm / 0.003 * 0.001, 1e-6));
}

TEST_CASE("the quad's yaw torque is its props' drag, against their spin", "[quad]") {
    // Anticlockwise pair +1 N, clockwise pair -1 N: each changes its drag torque by 0.016 N m, all
    // four towards clockwise, so 0.064 N m about body z.
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    sim::step_body(s, p, hover_plus(p, {false, true, true, false}, 1.0F), kDt);
    CHECK_THAT(s.rate_rps.z, WithinAbs(0.064 / 0.005 * 0.001, 1e-6));
}

TEST_CASE("a quad spinning about one principal axis keeps spinning", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.rate_rps = {.x = 0.0F, .y = 0.0F, .z = 5.0F};
    run(s, p, equal(sim::hover_thrust_n(p)), 1.0F);
    CHECK_THAT(s.rate_rps.z, WithinAbs(5.0, 1e-4));
    CHECK_THAT(s.rate_rps.x, WithinAbs(0.0, 1e-6));
}

TEST_CASE("a quad turning about two axes at once feels the gyroscopic term", "[quad]") {
    // w = (1, 0, 1) rad/s: w x Jw = (0, 0.003 - 0.005, 0), so dw_y/dt = +0.002 / 0.003.
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.rate_rps = {.x = 1.0F, .y = 0.0F, .z = 1.0F};
    sim::step_body(s, p, equal(sim::hover_thrust_n(p)), kDt);
    CHECK_THAT(s.rate_rps.y, WithinAbs(0.002 / 0.003 * 0.001, 1e-7));
}

TEST_CASE("the quad's attitude quaternion keeps length 1 through a long tumble", "[quad]") {
    sim::QuadState s = airborne();
    s.position_m.z = -100000.0F; // far from the ground for the whole test
    s.rate_rps = {.x = 7.0F, .y = -3.0F, .z = 11.0F};
    run(s, no_drag(), equal(0.0F), 30.0F);
    CHECK_THAT(fc::norm(s.attitude), WithinAbs(1.0, 1e-5));
}

// ---------------------------------------------------------------------------
// The ground
// ---------------------------------------------------------------------------

TEST_CASE("a new quad state rests on the ground with its accelerometer reading 1 g up", "[quad]") {
    const sim::QuadState s;
    CHECK(s.on_ground);
    CHECK(s.position_m.z == 0.0F);
    CHECK_THAT(s.specific_force_mps2.z, WithinAbs(-kG, 1e-5));
}

TEST_CASE("a quad dropped from low down comes to rest on the ground", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.position_m.z = -0.2F; // lands at about 2 m/s: not a hard hit
    const std::vector<sim::HardHit> hits = run(s, p, equal(0.0F), 1.0F);
    CHECK(s.position_m.z == 0.0F);
    CHECK(fc::length(s.velocity_mps) == 0.0F);
    CHECK(s.on_ground);
    CHECK(hits.empty());
}

TEST_CASE("a quad resting on the ground sits level at its heading, reading 1 g up", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.position_m.z = -0.01F;
    s.attitude = fc::from_euler({.roll_rad = 0.3F, .pitch_rad = -0.2F, .yaw_rad = 1.0F});
    run(s, p, equal(0.0F), 0.2F);
    const fc::Euler e = fc::to_euler(s.attitude);
    CHECK_THAT(e.roll_rad, WithinAbs(0.0, 1e-5));
    CHECK_THAT(e.pitch_rad, WithinAbs(0.0, 1e-5));
    CHECK_THAT(e.yaw_rad, WithinAbs(1.0, 1e-4));
    CHECK(fc::length(s.rate_rps) == 0.0F);
    CHECK_THAT(s.specific_force_mps2.z, WithinAbs(-kG, 1e-4));
}

TEST_CASE("a quad on the ground stays there with a little less thrust than its weight", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s;
    run(s, p, equal(sim::hover_thrust_n(p) * 0.99F), 1.0F);
    CHECK(s.position_m.z == 0.0F);
    CHECK(s.on_ground);
}

TEST_CASE("coming down gently with enough thrust to fly, the quad stops at the ground and "
          "doesn't sink into it",
          "[quad]") {
    // 1 cm up, coming down at 0.3 m/s, too slowly to bounce, with 1 % more thrust than its
    // weight: it reaches the ground in 33 ms, and the ground has to stop it. It isn't resting
    // there, because its thrust can lift it: half a second later it is on its way up again.
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.position_m.z = -0.01F;
    s.velocity_mps.z = 0.3F;
    float lowest_z_m = s.position_m.z; // z points down: the most is the lowest
    const int steps = sim::kStepHz / 2;
    for (int i = 0; i < steps; ++i) {
        CHECK_FALSE(sim::step_body(s, p, equal(sim::hover_thrust_n(p) * 1.01F), sim::kStepDt));
        lowest_z_m = std::max(lowest_z_m, s.position_m.z);
    }
    CHECK(lowest_z_m == 0.0F); // it touched the ground, and never went below it
    CHECK(s.velocity_mps.z < 0.0F);
    CHECK(s.position_m.z < 0.0F);
    CHECK_FALSE(s.on_ground);
}

TEST_CASE("enough thrust lifts a quad off the ground", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s;
    run(s, p, equal(sim::hover_thrust_n(p) * 1.3F), 0.5F);
    CHECK(s.position_m.z < -0.1F);
    CHECK_FALSE(s.on_ground);
}

TEST_CASE("a hit is hard faster than 3 m/s or, touching down, tilted over 45 degrees", "[quad]") {
    using What = sim::HardHit::What;
    CHECK_FALSE(sim::hard_hit(What::Ground, 3.0F, fc::deg_to_rad(45.0F))); // at the limits
    CHECK(sim::hard_hit(What::Ground, 3.01F));
    CHECK(sim::hard_hit(What::Floor, 0.0F, fc::deg_to_rad(46.0F)));
    const std::optional<sim::HardHit> hit = sim::hard_hit(What::Surface, 5.0F);
    REQUIRE(hit);
    CHECK(hit->what == What::Surface);
    CHECK(hit->speed_mps == 5.0F);
    CHECK(hit->tilt_rad == 0.0F);
}

TEST_CASE("the harder of two hits is the one further over its limit, in speed or tilt", "[quad]") {
    using What = sim::HardHit::What;
    const sim::HardHit fast{.what = What::Surface, .speed_mps = 6.0F}; // twice the limit
    const sim::HardHit tilted{
        .what = What::Ground, .speed_mps = 1.0F, .tilt_rad = fc::deg_to_rad(80.0F)}; // 1.8 times
    CHECK(sim::severity(fast) == 2.0F);
    CHECK_THAT(sim::severity(tilted), WithinAbs(80.0 / 45.0, 1e-6));
    CHECK(sim::harder(fast, tilted)->what == What::Surface);
    CHECK(sim::harder(tilted, fast)->what == What::Surface);
    CHECK(sim::harder(std::nullopt, tilted)->what == What::Ground);
    CHECK(sim::harder(tilted, std::nullopt)->what == What::Ground);
    CHECK_FALSE(sim::harder(std::nullopt, std::nullopt));
}

TEST_CASE("a hard landing would have crashed a real quad: it's reported, and the quad bounces "
          "and flies on",
          "[quad]") {
    // Without drag, dropped from 10 m it lands at sqrt(2 g 10) = 14.0 m/s, bounces up at 30 % of
    // that, 4.2 m/s, and lands again at 4.2 m/s: both over 3 m/s. It bounces up at 1.26 m/s,
    // then 0.38 m/s, too slowly to bounce again, and rests.
    const sim::QuadParams p = no_drag();
    sim::QuadState s = airborne();
    const std::vector<sim::HardHit> hits = run(s, p, equal(0.0F), 4.0F);
    REQUIRE(hits.size() == 2);
    CHECK(hits[0].what == sim::HardHit::What::Ground);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(std::sqrt(2.0 * kG * 10.0), 0.02));
    CHECK_THAT(hits[1].speed_mps, WithinAbs(0.3 * std::sqrt(2.0 * kG * 10.0), 0.02));
    CHECK(s.on_ground);
    CHECK(s.position_m.z == 0.0F);

    // Unharmed: full thrust lifts it off again.
    run(s, p, equal(p.max_thrust_n), 0.5F);
    CHECK(s.position_m.z < -1.0F);
}

TEST_CASE("touching down tilted over 45 degrees would have crashed a real quad, and the quad "
          "lands all the same",
          "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.position_m.z = -0.001F;
    s.attitude =
        fc::from_euler({.roll_rad = fc::deg_to_rad(60.0F), .pitch_rad = 0.0F, .yaw_rad = 0.0F});
    const std::vector<sim::HardHit> hits = run(s, p, equal(0.0F), 0.1F);
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Ground);
    CHECK_THAT(hits[0].tilt_rad, WithinAbs(static_cast<double>(fc::deg_to_rad(60.0F)), 1e-5));
    CHECK(hits[0].speed_mps < 0.2F); // from 1 mm up: the tilt, not the speed
    CHECK(s.on_ground);
    CHECK_THAT(fc::tilt_rad(s.attitude), WithinAbs(0.0, 1e-5)); // resting level
}

TEST_CASE("touching down gently and nearly level isn't a hard hit", "[quad]") {
    const sim::QuadParams p;
    sim::QuadState s = airborne();
    s.position_m.z = -0.05F;
    s.velocity_mps.z = 1.0F;
    s.attitude =
        fc::from_euler({.roll_rad = fc::deg_to_rad(30.0F), .pitch_rad = 0.0F, .yaw_rad = 0.0F});
    const std::vector<sim::HardHit> hits = run(s, p, equal(0.0F), 0.2F);
    CHECK(s.on_ground);
    CHECK(hits.empty());
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

TEST_CASE("the quad's motor positions sit at the arm length, in the layout's corners", "[quad]") {
    const sim::QuadParams p;
    for (std::size_t i = 0; i < fc::kQuadX.size(); ++i) {
        CAPTURE(i);
        const fc::Vec3 r = sim::motor_position_m(p, i);
        CHECK_THAT(fc::length(r), WithinAbs(0.11, 1e-6));
        CHECK(r.x * fc::kQuadX[i].forward > 0.0F);
        CHECK(r.y * fc::kQuadX[i].right > 0.0F);
        CHECK(r.z == 0.0F);
    }
}

TEST_CASE("the quad's weight and hover thrust come from its mass", "[quad]") {
    const sim::QuadParams p;
    CHECK_THAT(sim::weight_n(p), WithinAbs(0.59 * kG, 1e-5));
    CHECK_THAT(sim::hover_thrust_n(p), WithinAbs(0.59 * kG / 4.0, 1e-5));
}
