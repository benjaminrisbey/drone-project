#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/mixer.hpp>
#include <fc/quaternion.hpp>
#include <fc/sticks.hpp>

#include <sim/motor.hpp>
#include <sim/quad.hpp>

#include <array>
#include <cstddef>

using Catch::Matchers::WithinAbs;

// The mixer and the simulated quad are both built from fc::kQuadX, so a demand on each axis must
// turn the simulated body that way, and the sticks must fly it the way a pilot expects.

namespace {

constexpr float kDt = 0.001F;

sim::QuadState airborne() {
    sim::QuadState s;
    s.position_m.z = -10.0F;
    s.on_ground = false;
    return s;
}

// The part of `v` about body axis `axis`: 0 is x, 1 is y, anything else z.
float about_axis(const fc::Vec3& v, int axis) {
    if (axis == 0) {
        return v.x;
    }
    return axis == 1 ? v.y : v.z;
}

} // namespace

TEST_CASE("each mixer axis turns the simulated quad the same way", "[mixer on quad]") {
    const int axis = GENERATE(0, 1, 2);
    const float sign = GENERATE(-1.0F, 1.0F);
    CAPTURE(axis, sign);
    const sim::QuadParams p;
    fc::MixerInput in{.throttle = 0.4F};
    if (axis == 0) {
        in.roll = 0.1F * sign;
    } else if (axis == 1) {
        in.pitch = 0.1F * sign;
    } else {
        in.yaw = 0.1F * sign;
    }
    const fc::MotorOutputs cmd = fc::mix(in);
    std::array<float, 4> thrust_n{};
    for (std::size_t i = 0; i < thrust_n.size(); ++i) {
        thrust_n[i] = sim::steady_thrust_n(cmd.m[i], p.max_thrust_n);
    }
    sim::QuadState s = airborne();
    sim::step_body(s, p, thrust_n, kDt);
    const float rate = about_axis(s.rate_rps, axis);
    CHECK(rate * sign > 0.0F);
}

TEST_CASE("the sticks through the mixer fly the simulated quad the way the pilot expects",
          "[mixer on quad]") {
    const int stick = GENERATE(0, 1, 2);
    CAPTURE(stick);
    const sim::QuadParams p;
    sim::Quad q(p);
    q.reset(airborne());
    fc::RcInput rc;
    rc.throttle = sim::hover_command(p);
    if (stick == 0) {
        rc.roll = 0.5F; // right
    } else if (stick == 1) {
        rc.pitch = 0.5F; // forward
    } else {
        rc.yaw = 0.5F; // right
    }
    const fc::Vec3 demand = fc::stick_demand(rc) * 0.05F;
    const fc::MotorOutputs cmd =
        fc::mix({.throttle = rc.throttle, .roll = demand.x, .pitch = demand.y, .yaw = demand.z});
    for (int i = 0; i < 300; ++i) {
        q.step(cmd, kDt);
    }
    const fc::Euler e = fc::to_euler(q.state().attitude);
    if (stick == 0) {
        CHECK(e.roll_rad > 0.05F); // right side down
    } else if (stick == 1) {
        CHECK(e.pitch_rad < -0.05F); // nose down
    } else {
        CHECK(e.yaw_rad > 0.05F); // clockwise seen from above
    }
}

TEST_CASE("the mixer's throttle alone lifts the simulated quad straight up", "[mixer on quad]") {
    sim::Quad q;
    const fc::MotorOutputs cmd = fc::mix({.throttle = 0.6F});
    for (int i = 0; i < 1000; ++i) {
        q.step(cmd, kDt);
    }
    CHECK(q.state().position_m.z < -1.0F);
    CHECK_THAT(fc::tilt_rad(q.state().attitude), WithinAbs(0.0, 1e-5));
    CHECK_THAT(q.state().position_m.x, WithinAbs(0.0, 1e-4));
}
