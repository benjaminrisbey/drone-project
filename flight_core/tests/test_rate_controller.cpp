#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/rate_controller.hpp>
#include <fc/types.hpp>

#include <utility>

using Catch::Matchers::WithinAbs;

// The rate loop on its own: the sticks' setpoint, and three PIDs. The tests use their own gains,
// so retuning the defaults never breaks them.

namespace {

constexpr float kDt = 0.001F;

// P only, 0.01 per dps on every axis, no limits that get in the way.
fc::RateConfig p_only() {
    fc::RateConfig cfg;
    cfg.roll = {.kp = 0.01F, .i_limit = 1.0F};
    cfg.pitch = cfg.roll;
    cfg.yaw = cfg.roll;
    return cfg;
}

fc::RateConfig i_only() {
    fc::RateConfig cfg;
    cfg.roll = {.ki = 1.0F, .i_limit = 1.0F};
    cfg.pitch = cfg.roll;
    cfg.yaw = cfg.roll;
    return cfg;
}

// Rates that are a straight line: the centre as fast as full stick.
fc::RateConfig linear(fc::Vec3 max_dps) {
    fc::RateConfig cfg;
    cfg.max_rate_dps = max_dps;
    cfg.center_dps = max_dps;
    return cfg;
}

} // namespace

TEST_CASE("with straight-line rates, the setpoint is each stick times its axis's rate",
          "[rate controller]") {
    fc::RcInput rc;
    rc.roll = 0.5F;
    rc.yaw = -1.0F;
    const fc::Vec3 sp = fc::rate_setpoint_dps(rc, linear({.x = 360.0F, .y = 300.0F, .z = 270.0F}));
    CHECK_THAT(sp.x, WithinAbs(180.0, 1e-4));
    CHECK(sp.y == 0.0F);
    CHECK_THAT(sp.z, WithinAbs(-270.0, 1e-4));
}

TEST_CASE("rate setpoint for pitch forward is nose down, a negative pitch rate",
          "[rate controller]") {
    fc::RcInput rc;
    rc.pitch = 0.5F;
    CHECK_THAT(fc::rate_setpoint_dps(rc, linear({.x = 360.0F, .y = 360.0F, .z = 270.0F})).y,
               WithinAbs(-180.0, 1e-4));
}

TEST_CASE("the default rates are Betaflight's: 70 at the centre, 670 at full stick, no expo",
          "[rate controller]") {
    // 70 x + 600 x |x|: a quarter stick 17.5 + 37.5, half 35 + 150.
    const fc::RateConfig defaults;
    fc::RcInput rc;
    for (const auto& [stick, dps] : {std::pair{0.25F, 55.0}, {0.5F, 185.0}, {1.0F, 670.0}}) {
        CAPTURE(stick);
        rc.roll = stick;
        rc.yaw = -stick;
        CHECK_THAT(fc::rate_setpoint_dps(rc, defaults).x, WithinAbs(dps, 1e-3));
        CHECK_THAT(fc::rate_setpoint_dps(rc, defaults).z, WithinAbs(-dps, 1e-3));
    }
    const fc::Vec3 full = fc::full_stick_rate_dps(defaults);
    CHECK(full.x == 670.0F);
    CHECK(full.y == 670.0F);
    CHECK(full.z == 670.0F);
}

TEST_CASE("rate controller drives each axis towards its setpoint", "[rate controller]") {
    fc::RateController rates(p_only());
    const fc::Vec3 demand = rates.update({.x = 100.0F, .y = -50.0F, .z = 20.0F}, {}, 0.5F, kDt);
    CHECK_THAT(demand.x, WithinAbs(1.0, 1e-6));
    CHECK_THAT(demand.y, WithinAbs(-0.5, 1e-6));
    CHECK_THAT(demand.z, WithinAbs(0.2, 1e-6));
}

TEST_CASE("rate controller asks for nothing once the rates match", "[rate controller]") {
    fc::RateController rates(p_only());
    const fc::Vec3 rate{.x = 30.0F, .y = -10.0F, .z = 5.0F};
    const fc::Vec3 demand = rates.update(rate, rate, 0.5F, kDt);
    CHECK(demand.x == 0.0F);
    CHECK(demand.y == 0.0F);
    CHECK(demand.z == 0.0F);
}

TEST_CASE("rate controller integrates only at or above the throttle floor", "[rate controller]") {
    fc::RateConfig cfg = i_only();
    cfg.i_throttle_min = 0.05F;
    fc::RateController rates(cfg);
    for (int i = 0; i < 100; ++i) {
        rates.update({.x = 10.0F, .y = 0.0F, .z = 0.0F}, {}, 0.04F, kDt);
    }
    CHECK(rates.terms()[0].i == 0.0F);
    for (int i = 0; i < 100; ++i) {
        rates.update({.x = 10.0F, .y = 0.0F, .z = 0.0F}, {}, 0.05F, kDt);
    }
    CHECK_THAT(rates.terms()[0].i, WithinAbs(100 * 1.0 * 10.0 * 0.001, 1e-4));
}

TEST_CASE("rate controller reports each axis's terms", "[rate controller]") {
    fc::RateController rates(p_only());
    rates.update({.x = 10.0F, .y = 20.0F, .z = 30.0F}, {}, 0.5F, kDt);
    CHECK_THAT(rates.terms()[0].p, WithinAbs(0.1, 1e-6));
    CHECK_THAT(rates.terms()[1].p, WithinAbs(0.2, 1e-6));
    CHECK_THAT(rates.terms()[2].p, WithinAbs(0.3, 1e-6));
}

TEST_CASE("rate controller reset clears the I terms", "[rate controller]") {
    fc::RateController rates(i_only());
    for (int i = 0; i < 100; ++i) {
        rates.update({.x = 10.0F, .y = 10.0F, .z = 10.0F}, {}, 0.5F, kDt);
    }
    rates.reset();
    for (const fc::PidTerms& t : rates.terms()) {
        CHECK(t.i == 0.0F);
    }
}

TEST_CASE("rate controller clear_i clears the I terms", "[rate controller]") {
    fc::RateController rates(i_only());
    for (int i = 0; i < 100; ++i) {
        rates.update({.x = 10.0F, .y = 10.0F, .z = 10.0F}, {}, 0.5F, kDt);
    }
    rates.clear_i();
    for (const fc::PidTerms& t : rates.terms()) {
        CHECK(t.i == 0.0F);
    }
}

TEST_CASE("rate controller set_config changes gains in flight and keeps the I terms",
          "[rate controller]") {
    fc::RateController rates(i_only());
    for (int i = 0; i < 50; ++i) {
        rates.update({.x = 10.0F, .y = 0.0F, .z = 0.0F}, {}, 0.5F, kDt);
    }
    fc::RateConfig stiffer = i_only();
    stiffer.roll.kp = 0.02F;
    rates.set_config(stiffer);
    const fc::Vec3 demand = rates.update({.x = 10.0F, .y = 0.0F, .z = 0.0F}, {}, 0.5F, kDt);
    // P 0.02 x 10, plus the I term carried over (50 steps of 0.01) and one more step of it.
    CHECK_THAT(demand.x, WithinAbs(0.2 + 0.5 + 0.01, 1e-4));
    CHECK(rates.config().roll.kp == 0.02F);
}

TEST_CASE("rate controller defaults give full stick 670 dps on every axis", "[rate controller]") {
    // Betaflight's and the FPV simulators' usual full-stick rate; the gains themselves are free to
    // be retuned.
    const fc::RateController rates;
    CHECK(rates.config().max_rate_dps.x == 670.0F);
    CHECK(rates.config().max_rate_dps.y == 670.0F);
    CHECK(rates.config().max_rate_dps.z == 670.0F);
}
