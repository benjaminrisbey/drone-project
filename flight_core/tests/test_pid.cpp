#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/pid.hpp>

#include <limits>

using Catch::Matchers::WithinAbs;

// The rules in pid.hpp: P = kp x error; I accumulates ki x error x dt, held within +-i_limit;
// D = -kd x (change in measurement) / dt; the sum held within +-output_limit.

namespace {

constexpr float kDt = 0.001F;

fc::PidGains p_only(float kp) {
    return {.kp = kp};
}

fc::PidGains i_only(float ki, float i_limit) {
    return {.ki = ki, .i_limit = i_limit};
}

fc::PidGains d_only(float kd) {
    return {.kd = kd};
}

} // namespace

// ---------------------------------------------------------------------------
// P
// ---------------------------------------------------------------------------

TEST_CASE("pid P alone gives an output proportional to the error", "[pid]") {
    fc::Pid pid(p_only(0.01F));
    CHECK_THAT(pid.update(100.0F, 0.0F, kDt), WithinAbs(1.0, 1e-6));
    CHECK_THAT(pid.update(100.0F, 50.0F, kDt), WithinAbs(0.5, 1e-6));
    CHECK_THAT(pid.update(0.0F, 20.0F, kDt), WithinAbs(-0.2, 1e-6));
    CHECK(pid.update(30.0F, 30.0F, kDt) == 0.0F);
}

TEST_CASE("pid reports the terms of its last update", "[pid]") {
    fc::Pid pid(p_only(0.01F));
    pid.update(100.0F, 40.0F, kDt);
    CHECK_THAT(pid.terms().p, WithinAbs(0.6, 1e-6));
    CHECK(pid.terms().i == 0.0F);
    CHECK(pid.terms().d == 0.0F);
    CHECK_THAT(pid.terms().output, WithinAbs(0.6, 1e-6));
}

// ---------------------------------------------------------------------------
// I
// ---------------------------------------------------------------------------

TEST_CASE("pid I accumulates ki x error x dt each step", "[pid]") {
    fc::Pid pid(i_only(2.0F, 100.0F));
    for (int i = 0; i < 100; ++i) {
        pid.update(10.0F, 0.0F, kDt);
    }
    // 100 steps x 2 x 10 x 0.001 = 2.
    CHECK_THAT(pid.terms().i, WithinAbs(2.0, 1e-4));
    CHECK_THAT(pid.terms().output, WithinAbs(2.0, 1e-4));
}

TEST_CASE("pid I is held within plus or minus i_limit", "[pid]") {
    fc::Pid pid(i_only(10.0F, 0.3F));
    for (int i = 0; i < 1000; ++i) {
        pid.update(100.0F, 0.0F, kDt);
    }
    CHECK_THAT(pid.terms().i, WithinAbs(0.3, 1e-6));
    for (int i = 0; i < 2000; ++i) {
        pid.update(-100.0F, 0.0F, kDt);
    }
    CHECK_THAT(pid.terms().i, WithinAbs(-0.3, 1e-6));
}

TEST_CASE("pid with an I limit below 0 gathers no I term", "[pid]") {
    // As with a limit of 0. Its sign isn't taken off and used: a setting that is wrong does
    // nothing.
    fc::Pid pid(i_only(10.0F, -0.3F));
    for (int i = 0; i < 1000; ++i) {
        pid.update(100.0F, 0.0F, kDt);
        REQUIRE(pid.terms().i == 0.0F);
    }
    for (int i = 0; i < 1000; ++i) {
        pid.update(-100.0F, 0.0F, kDt);
        REQUIRE(pid.terms().i == 0.0F);
    }
    // And set_gains with one clears what was gathered.
    fc::Pid gathered(i_only(10.0F, 0.3F));
    for (int i = 0; i < 1000; ++i) {
        gathered.update(100.0F, 0.0F, kDt);
    }
    REQUIRE(gathered.terms().i > 0.2F);
    gathered.set_gains(i_only(10.0F, -0.3F));
    gathered.update(0.0F, 0.0F, kDt);
    CHECK(gathered.terms().i == 0.0F);
}

TEST_CASE("pid I starts unwinding as soon as the error changes sign (no windup)", "[pid]") {
    fc::Pid pid(i_only(10.0F, 0.3F));
    for (int i = 0; i < 10000; ++i) {
        pid.update(100.0F, 0.0F, kDt); // would be 10 by now without the limit
    }
    pid.update(-10.0F, 0.0F, kDt);
    CHECK_THAT(pid.terms().i, WithinAbs(0.3 - 0.1, 1e-6)); // one step of 10 x -10 x 0.001
}

TEST_CASE("pid clear_i forgets the I term alone: D still compares with the last measurement",
          "[pid]") {
    fc::Pid pid({.ki = 10.0F, .kd = 0.01F, .i_limit = 1.0F}); // D unfiltered
    for (int i = 0; i < 100; ++i) {
        pid.update(10.0F, 0.0F, kDt);
    }
    REQUIRE(pid.terms().i > 0.0F);
    pid.clear_i();
    CHECK(pid.terms().i == 0.0F);
    // The measurement moves by 1 in a step: D is -0.01 x 1 / 0.001. After reset() it would be 0.
    pid.update(10.0F, 1.0F, kDt, {.i_share = 0.0F});
    CHECK(pid.terms().i == 0.0F);
    CHECK_THAT(pid.terms().d, WithinAbs(-10.0, 1e-3));
}

TEST_CASE("pid with integrate off holds its I term rather than clearing it", "[pid]") {
    fc::Pid pid(i_only(1.0F, 10.0F));
    for (int i = 0; i < 100; ++i) {
        pid.update(10.0F, 0.0F, kDt);
    }
    const float held = pid.terms().i;
    for (int i = 0; i < 100; ++i) {
        pid.update(10.0F, 0.0F, kDt, {.i_share = 0.0F});
    }
    CHECK(pid.terms().i == held);
    CHECK(held > 0.0F);
}

// ---------------------------------------------------------------------------
// D
// ---------------------------------------------------------------------------

TEST_CASE("pid D reacts to the measurement changing", "[pid]") {
    fc::Pid pid(d_only(0.01F));
    pid.update(0.0F, 0.0F, kDt);
    // The measurement rises by 1 in 1 ms: 1000 per second, so D = -0.01 x 1000 = -10.
    CHECK_THAT(pid.update(0.0F, 1.0F, kDt), WithinAbs(-10.0, 1e-3));
    // Falling just as fast pushes the other way.
    CHECK_THAT(pid.update(0.0F, 0.0F, kDt), WithinAbs(10.0, 1e-3));
}

TEST_CASE("pid D ignores the setpoint jumping: no derivative kick", "[pid]") {
    fc::Pid pid(d_only(0.01F));
    pid.update(0.0F, 5.0F, kDt);
    pid.update(500.0F, 5.0F, kDt); // the stick flicked over, the quad hasn't moved yet
    CHECK(pid.terms().d == 0.0F);
}

TEST_CASE("pid's first update has no D: there is no earlier measurement", "[pid]") {
    fc::Pid pid(d_only(1.0F));
    CHECK(pid.update(0.0F, 123.0F, kDt) == 0.0F);
}

TEST_CASE("pid gives no D for a zero time step instead of dividing by zero", "[pid]") {
    fc::Pid pid(d_only(1.0F));
    pid.update(0.0F, 0.0F, kDt);
    CHECK(pid.update(0.0F, 5.0F, 0.0F) == 0.0F);
}

// ---------------------------------------------------------------------------
// The sum, gains and reset
// ---------------------------------------------------------------------------

TEST_CASE("pid adds its three terms", "[pid]") {
    fc::Pid pid({.kp = 0.01F, .ki = 1.0F, .kd = 0.001F, .i_limit = 10.0F});
    pid.update(0.0F, 0.0F, kDt);
    pid.update(10.0F, 2.0F, kDt); // error 8, measurement up 2 in 1 ms
    const double p = 0.01 * 8.0;
    const double i = 1.0 * 8.0 * 0.001; // the first step's error was 0, so it added nothing
    const double d = -0.001 * 2.0 / 0.001;
    CHECK_THAT(pid.terms().output, WithinAbs(p + i + d, 1e-5));
}

TEST_CASE("pid output is held within plus or minus output_limit", "[pid]") {
    fc::PidGains g = p_only(1.0F);
    g.output_limit = 0.5F;
    fc::Pid pid(g);
    CHECK(pid.update(10.0F, 0.0F, kDt) == 0.5F);
    CHECK(pid.update(-10.0F, 0.0F, kDt) == -0.5F);
    CHECK_THAT(pid.terms().p, WithinAbs(-10.0, 1e-6)); // the term itself isn't clipped
}

TEST_CASE("pid with an output limit of 0 has no limit", "[pid]") {
    fc::Pid pid(p_only(1.0F));
    CHECK(pid.update(10.0F, 0.0F, kDt) == 10.0F);
}

TEST_CASE("pid reset forgets the I term and the last measurement", "[pid]") {
    fc::Pid pid({.kp = 0.0F, .ki = 1.0F, .kd = 1.0F, .i_limit = 10.0F});
    for (int i = 0; i < 100; ++i) {
        pid.update(10.0F, static_cast<float>(i), kDt);
    }
    pid.reset();
    CHECK(pid.terms().i == 0.0F);
    CHECK(pid.terms().output == 0.0F);
    // A big measurement straight after a reset gives no D kick.
    pid.update(0.0F, 1000.0F, kDt, {.i_share = 0.0F});
    CHECK(pid.terms().d == 0.0F);
    CHECK(pid.terms().i == 0.0F);
}

TEST_CASE("pid set_gains keeps the I term, held within the new limit", "[pid]") {
    fc::Pid pid(i_only(10.0F, 1.0F));
    for (int i = 0; i < 1000; ++i) {
        pid.update(100.0F, 0.0F, kDt);
    }
    REQUIRE(pid.terms().i == 1.0F);
    pid.set_gains(i_only(10.0F, 0.25F));
    pid.update(0.0F, 0.0F, kDt,
               {.i_share = 0.0F}); // not integrating: only set_gains can have cut it
    CHECK_THAT(pid.terms().i, WithinAbs(0.25, 1e-6));
    CHECK(pid.gains().i_limit == 0.25F);
}

// ---------------------------------------------------------------------------
// What a step may change: the I term's share, D's scale, and the feedforward term
// ---------------------------------------------------------------------------

TEST_CASE("pid takes only the step's share of the error into its I term", "[pid]") {
    fc::Pid whole(i_only(1.0F, 10.0F));
    fc::Pid quarter(i_only(1.0F, 10.0F));
    for (int i = 0; i < 100; ++i) {
        whole.update(10.0F, 0.0F, kDt);
        quarter.update(10.0F, 0.0F, kDt, {.i_share = 0.25F});
    }
    // 1 x 10 x 0.1 s = 1, and a quarter of it.
    CHECK_THAT(whole.terms().i, WithinAbs(1.0, 1e-4));
    CHECK_THAT(quarter.terms().i, WithinAbs(0.25, 1e-4));
}

TEST_CASE("pid treats a share above 1, below 0 or not a number as 1, 0 and 0", "[pid]") {
    fc::Pid over(i_only(1.0F, 10.0F));
    fc::Pid under(i_only(1.0F, 10.0F));
    fc::Pid nan(i_only(1.0F, 10.0F));
    for (int i = 0; i < 100; ++i) {
        over.update(10.0F, 0.0F, kDt, {.i_share = 3.0F});
        under.update(10.0F, 0.0F, kDt, {.i_share = -1.0F});
        nan.update(10.0F, 0.0F, kDt, {.i_share = std::numeric_limits<float>::quiet_NaN()});
    }
    CHECK_THAT(over.terms().i, WithinAbs(1.0, 1e-4));
    CHECK(under.terms().i == 0.0F);
    CHECK(nan.terms().i == 0.0F);
}

TEST_CASE("pid multiplies D by the step's scale, and nothing else", "[pid]") {
    fc::Pid pid({.kp = 0.1F, .kd = 0.01F, .i_limit = 1.0F}); // D unfiltered
    pid.update(0.0F, 0.0F, kDt);
    // The measurement moves by 1 in a step: D is -0.01 x 1 / 0.001 = -10, and 0.35 of it.
    pid.update(0.0F, 1.0F, kDt, {.d_scale = 0.35F});
    CHECK_THAT(pid.terms().d, WithinAbs(-3.5, 1e-3));
    CHECK_THAT(pid.terms().p, WithinAbs(-0.1, 1e-6));
    CHECK_THAT(pid.terms().output, WithinAbs(-3.6, 1e-3));
}

TEST_CASE("pid's feedforward term is kf times how fast the setpoint moves", "[pid]") {
    fc::Pid pid({.kp = 0.0F, .kf = 0.002F, .i_limit = 1.0F});
    // A setpoint moving at 150 a second: 0.3, whatever the measurement is doing.
    CHECK_THAT(pid.update(40.0F, 40.0F, kDt, {.setpoint_rate = 150.0F}), WithinAbs(0.3, 1e-6));
    CHECK_THAT(pid.terms().f, WithinAbs(0.3, 1e-6));
    CHECK_THAT(pid.update(40.0F, 40.0F, kDt, {.setpoint_rate = -150.0F}), WithinAbs(-0.3, 1e-6));
    // A setpoint that is held adds nothing.
    CHECK(pid.update(40.0F, 40.0F, kDt) == 0.0F);
    CHECK(pid.terms().f == 0.0F);
}

TEST_CASE("pid's feedforward is inside the output limit, and reset forgets it", "[pid]") {
    fc::Pid pid({.kp = 0.0F, .kf = 0.01F, .i_limit = 1.0F, .output_limit = 0.5F});
    CHECK(pid.update(0.0F, 0.0F, kDt, {.setpoint_rate = 1000.0F}) == 0.5F);
    CHECK_THAT(pid.terms().f, WithinAbs(10.0, 1e-4)); // the term as worked out, before the limit
    pid.reset();
    CHECK(pid.terms().f == 0.0F);
}
