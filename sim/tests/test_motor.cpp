#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/types.hpp>

#include <sim/motor.hpp>
#include <sim/quad.hpp>

#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// Expected values come from the model in motor.hpp, worked out by hand. After one time constant a
// lag has covered 1 - 1/e = 63.2 % of a step.

namespace {

constexpr float kDt = 0.001F;
constexpr float kTau = 0.030F;
constexpr double kOneTau = 0.6321205588; // 1 - e^-1
constexpr double kG = 9.80665;

// The drone's hover speed: a quarter of its weight from each motor, sqrt(W / 4 / T_max).
const double kHoverSpeed = std::sqrt(0.59 * kG / 4.0 / 14.7);

// The thrust of one of the drone's props at rotor speed s with inflow u, worked out by hand.
double prop_thrust(double s, double u) {
    return 14.7 * s * (s - (u / 60.0));
}

// Runs a motor at `command` for `steps` steps of 1 ms.
void run(sim::Motor& m, float command, int steps, float tau = kTau) {
    for (int i = 0; i < steps; ++i) {
        m.update(command, tau, kDt);
    }
}

fc::MotorOutputs all(float command) {
    fc::MotorOutputs out;
    out.m = {command, command, command, command};
    return out;
}

// The drone 100 m up, still and level, its motors spun up to the hover command (on the ground,
// where thrust only approaches the weight, so it stays put).
sim::Quad hovering() {
    const sim::QuadParams p;
    sim::Quad q(p);
    for (int i = 0; i < 1000; ++i) {
        q.step(all(sim::hover_command(p)), kDt);
    }
    q.state().position_m.z = -100.0F;
    q.state().on_ground = false;
    return q;
}

} // namespace

// ---------------------------------------------------------------------------
// Motor: speed lag and thrust
// ---------------------------------------------------------------------------

TEST_CASE("a motor starts stopped", "[motor]") {
    const sim::Motor m;
    CHECK(m.speed() == 0.0F);
    CHECK(m.thrust_n(13.0F) == 0.0F);
}

TEST_CASE("a motor's speed reaches 63 % of a step command after one time constant", "[motor]") {
    sim::Motor m;
    run(m, 1.0F, 30); // 30 ms
    CHECK_THAT(m.speed(), WithinAbs(kOneTau, 1e-5));
}

TEST_CASE("a motor's thrust from standstill reaches only 40 % after one time constant", "[motor]") {
    // Thrust goes as speed squared, so 0.632^2 = 0.40 of full thrust.
    sim::Motor m;
    run(m, 1.0F, 30);
    CHECK_THAT(static_cast<double>(m.thrust_n(13.0F)) / 13.0, WithinAbs(kOneTau * kOneTau, 1e-5));
}

TEST_CASE("a motor's thrust follows a small step near hover with the same 63 %", "[motor]") {
    // Near a steady speed, thrust changes almost in proportion to speed, so a small step behaves
    // like the lag itself: 63 % after one time constant (62.9 % for this step).
    sim::Motor m;
    run(m, 0.31F, 1000);
    const auto before_n = static_cast<double>(m.thrust_n(13.0F));
    run(m, 0.32F, 30);
    const auto after_n = static_cast<double>(m.thrust_n(13.0F));
    const double fraction = (after_n - before_n) / ((13.0 * 0.32 * 0.32) - before_n);
    CHECK_THAT(fraction, WithinAbs(kOneTau, 0.005));
}

TEST_CASE("a motor spins down with the same lag", "[motor]") {
    sim::Motor m;
    run(m, 1.0F, 1000); // up to full speed
    run(m, 0.0F, 30);
    CHECK_THAT(m.speed(), WithinAbs(1.0 - kOneTau, 1e-4));
}

TEST_CASE("a motor's speed settles at its command", "[motor]") {
    const float command = GENERATE(0.0F, 0.2F, 0.35F, 0.8F, 1.0F);
    sim::Motor m;
    run(m, command, 1000); // 33 time constants
    CHECK_THAT(m.speed(), WithinAbs(static_cast<double>(command), 1e-6));
}

TEST_CASE("a motor clamps its command to 0 .. 1", "[motor]") {
    sim::Motor m;
    run(m, 1.7F, 1000);
    CHECK_THAT(m.speed(), WithinAbs(1.0, 1e-6));
    run(m, -0.5F, 1000);
    CHECK_THAT(m.speed(), WithinAbs(0.0, 1e-6));
}

TEST_CASE("a motor with no time constant follows its command at once", "[motor]") {
    sim::Motor m;
    m.update(0.6F, 0.0F, kDt);
    CHECK(m.speed() == 0.6F);
}

TEST_CASE("a stopped motor has no speed left", "[motor]") {
    sim::Motor m;
    run(m, 1.0F, 100);
    m.stop();
    CHECK(m.speed() == 0.0F);
}

TEST_CASE("a motor's steady thrust is max thrust times command squared, command clamped",
          "[motor]") {
    CHECK(sim::steady_thrust_n(0.0F, 13.0F) == 0.0F);
    CHECK_THAT(sim::steady_thrust_n(0.5F, 13.0F), WithinAbs(3.25, 1e-5));
    CHECK_THAT(sim::steady_thrust_n(1.0F, 13.0F), WithinAbs(13.0, 1e-5));
    CHECK_THAT(sim::steady_thrust_n(1.4F, 13.0F), WithinAbs(13.0, 1e-5));
    CHECK(sim::steady_thrust_n(-0.3F, 13.0F) == 0.0F);
}

TEST_CASE("the hover command puts a quarter of the weight on each motor, about 0.31", "[motor]") {
    const sim::QuadParams p;
    CHECK_THAT(sim::hover_command(p), WithinAbs(kHoverSpeed, 1e-6));
    CHECK_THAT(sim::hover_command(p), WithinAbs(0.31, 0.005));
}

// ---------------------------------------------------------------------------
// Props: thrust and the air flowing through them
// ---------------------------------------------------------------------------

TEST_CASE("a prop's thrust falls in a straight line with the air flowing into it", "[motor]") {
    const sim::QuadParams p; // 14.7 N in still air, none left at 60 m/s
    CHECK_THAT(sim::prop_thrust_n(1.0F, 0.0F, p), WithinAbs(14.7, 1e-4));
    CHECK_THAT(sim::prop_thrust_n(1.0F, 30.0F, p), WithinAbs(7.35, 1e-4));
    CHECK_THAT(sim::prop_thrust_n(1.0F, 60.0F, p), WithinAbs(0.0, 1e-4));
    // At half speed the prop gives up at half the inflow.
    CHECK_THAT(sim::prop_thrust_n(0.5F, 30.0F, p), WithinAbs(0.0, 1e-4));
}

TEST_CASE("a prop's thrust is never negative: it can't pull", "[motor]") {
    const sim::QuadParams p;
    CHECK(sim::prop_thrust_n(0.2F, 40.0F, p) == 0.0F);
}

TEST_CASE("sinking adds a little thrust, but no more beyond 3 m/s", "[motor]") {
    // 14.7 x (1 + 3 / 60) = 15.435 N, sinking at 3 m/s or faster.
    const sim::QuadParams p;
    CHECK_THAT(sim::prop_thrust_n(1.0F, -3.0F, p), WithinAbs(15.435, 1e-4));
    CHECK_THAT(sim::prop_thrust_n(1.0F, -20.0F, p), WithinAbs(15.435, 1e-4));
}

TEST_CASE("with no zero-thrust speed set, inflow changes nothing", "[motor]") {
    sim::QuadParams p;
    p.prop_zero_thrust_speed_mps = 0.0F;
    CHECK_THAT(sim::prop_thrust_n(0.5F, 30.0F, p), WithinAbs(14.7 * 0.25, 1e-5));
}

// ---------------------------------------------------------------------------
// Quad: the body driven through its motors
// ---------------------------------------------------------------------------

TEST_CASE("a motor-driven quad takes commands, so thrust lags them", "[motor]") {
    sim::Quad q;
    q.step(all(1.0F), kDt);
    // 1 ms in, the rotors are at 3 % of full speed: thrust is 0.1 % of 14.7 N.
    const float thrust_n = q.thrusts_n()[0];
    CHECK(thrust_n > 0.0F);
    CHECK(thrust_n < 0.05F);
}

TEST_CASE("a motor-driven quad at full command climbs off the ground", "[motor]") {
    sim::Quad q;
    for (int i = 0; i < 500; ++i) {
        q.step(all(1.0F), kDt);
    }
    CHECK(q.state().position_m.z < -0.5F);
}

TEST_CASE("a motor-driven quad holds its height at the hover command", "[motor]") {
    const sim::QuadParams p;
    sim::Quad q(p);
    // Spin up on the ground, as hovering() does, then lift the quad 10 m up.
    for (int i = 0; i < 1000; ++i) {
        q.step(all(sim::hover_command(p)), kDt);
    }
    REQUIRE(q.state().on_ground);
    q.state().position_m.z = -10.0F;
    q.state().on_ground = false;
    for (int i = 0; i < 2000; ++i) {
        q.step(all(sim::hover_command(p)), kDt);
    }
    CHECK_THAT(q.state().position_m.z, WithinAbs(-10.0, 0.01));
}

TEST_CASE("a motor-driven quad sends each command to its own motor", "[motor]") {
    // Motors 3 and 4 are on the left: commanding them harder must roll the quad right.
    sim::Quad q;
    q.state().position_m.z = -10.0F;
    q.state().on_ground = false;
    fc::MotorOutputs cmd;
    cmd.m = {0.3F, 0.3F, 0.4F, 0.4F};
    for (int i = 0; i < 200; ++i) {
        q.step(cmd, kDt);
    }
    CHECK(fc::to_euler(q.state().attitude).roll_rad > 0.0F);
    CHECK(q.motors()[2].speed() > q.motors()[0].speed());
}

TEST_CASE("a climbing quad's props push less, a sinking one's a little more", "[motor]") {
    // At hover speed: still air gives each prop a quarter of the weight, 1.4465 N; climbing at
    // 5 m/s only 1.0622 N (73 %); sinking at 10 m/s counts as 3 m/s, 1.6770 N.
    const auto [climb_mps, inflow_mps] =
        GENERATE(table<float, double>({{0.0F, 0.0}, {5.0F, 5.0}, {-10.0F, -3.0}}));
    CAPTURE(climb_mps);
    sim::Quad q = hovering();
    q.state().velocity_mps = {.x = 0.0F, .y = 0.0F, .z = -climb_mps};
    for (const float t : q.thrusts_n()) {
        CHECK_THAT(t, WithinAbs(prop_thrust(kHoverSpeed, inflow_mps), 1e-4));
    }
}

TEST_CASE("the inflow is the air along the quad's own thrust axis", "[motor]") {
    // Rolled 60 degrees right and moving 10 m/s east, towards its low side, the quad meets the air
    // partly along its thrust axis: 10 sin 60 = 8.66 m/s of inflow, so 0.7809 N per prop.
    sim::Quad q = hovering();
    q.state().attitude =
        fc::from_euler({.roll_rad = fc::deg_to_rad(60.0F), .pitch_rad = 0.0F, .yaw_rad = 0.0F});
    q.state().velocity_mps = {.x = 0.0F, .y = 10.0F, .z = 0.0F};
    const double inflow = 10.0 * std::sin(60.0 * std::numbers::pi / 180.0);
    for (const float t : q.thrusts_n()) {
        CHECK_THAT(t, WithinAbs(prop_thrust(kHoverSpeed, inflow), 1e-4));
    }
}

TEST_CASE("at full throttle the quad climbs no faster than 39.5 m/s", "[motor]") {
    // Climbing steadily at v, thrust balances weight and drag:
    //   4 T_max (1 - v / 60) = W + 1/2 rho CdA_z v^2
    // a quadratic in v with the root 39.48 m/s. There the forces balance, so the accelerometer
    // reads 1 g.
    sim::Quad q = hovering();
    for (int i = 0; i < 10000; ++i) {
        q.step(all(1.0F), kDt);
    }
    const double a = 0.5 * 1.225 * 0.015;
    const double b = 4.0 * 14.7 / 60.0;
    const double c = -((4.0 * 14.7) - (0.59 * kG));
    const double top = (-b + std::sqrt((b * b) - (4.0 * a * c))) / (2.0 * a);
    CHECK_THAT(-q.state().velocity_mps.z, WithinAbs(top, 0.01));
    CHECK_THAT(q.state().specific_force_mps2.z, WithinAbs(-kG, 0.01));
}

TEST_CASE("a 1 s punch-out from hover tops out like a real 5-inch quad's", "[motor]") {
    // Real 6S 5-inch quads reach about 35 m/s after a second of full throttle, and coast up a few
    // seconds more once it is cut.
    sim::Quad q = hovering();
    const float start_m = -q.state().position_m.z;
    for (int i = 0; i < 1000; ++i) {
        q.step(all(1.0F), kDt);
    }
    const float climb_mps = -q.state().velocity_mps.z;
    for (int i = 0; i < 10000 && q.state().velocity_mps.z < 0.0F; ++i) {
        q.step(all(0.0F), kDt);
    }
    const float gained_m = -q.state().position_m.z - start_m;
    CAPTURE(climb_mps, gained_m);
    CHECK(climb_mps > 33.0F);
    CHECK(climb_mps < 40.0F);
    CHECK(gained_m > 50.0F);
    CHECK(gained_m < 70.0F);
}

TEST_CASE("resetting a motor-driven quad stops its motors and puts it back", "[motor]") {
    sim::Quad q;
    for (int i = 0; i < 300; ++i) {
        q.step(all(1.0F), kDt);
    }
    sim::QuadState start;
    start.position_m.x = 3.0F;
    q.reset(start);
    for (const sim::Motor& m : q.motors()) {
        CHECK(m.speed() == 0.0F);
    }
    CHECK(q.state().position_m.x == 3.0F);
    CHECK(q.state().position_m.z == 0.0F);
}
