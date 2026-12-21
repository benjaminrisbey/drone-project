#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/filter.hpp>
#include <fc/pid.hpp>
#include <fc/rate_controller.hpp>
#include <fc/types.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

using Catch::Matchers::WithinAbs;

// The rate loop on its own: the sticks' setpoint, and three PIDs. The tests use their own gains,
// so retuning the defaults never breaks them.

namespace {

constexpr float kDt = 0.001F;

// The three PIDs alone: no I-term relax and no throttle PID attenuation.
fc::RateConfig pids_alone(const fc::PidGains& gains) {
    fc::RateConfig cfg;
    cfg.roll = gains;
    cfg.pitch = gains;
    cfg.yaw = gains;
    cfg.iterm_relax_cutoff_hz = 0.0F;
    cfg.tpa_rate = 0.0F;
    return cfg;
}

// P only, 0.01 per dps on every axis, no limits that get in the way.
fc::RateConfig p_only() {
    return pids_alone({.kp = 0.01F, .i_limit = 1.0F});
}

fc::RateConfig i_only() {
    return pids_alone({.ki = 1.0F, .i_limit = 1.0F});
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
    const fc::Vec3 demand = rates.update(
        {.setpoint_dps = {.x = 100.0F, .y = -50.0F, .z = 20.0F}, .throttle = 0.5F}, kDt);
    CHECK_THAT(demand.x, WithinAbs(1.0, 1e-6));
    CHECK_THAT(demand.y, WithinAbs(-0.5, 1e-6));
    CHECK_THAT(demand.z, WithinAbs(0.2, 1e-6));
}

TEST_CASE("rate controller asks for nothing once the rates match", "[rate controller]") {
    fc::RateController rates(p_only());
    const fc::Vec3 rate{.x = 30.0F, .y = -10.0F, .z = 5.0F};
    const fc::Vec3 demand =
        rates.update({.setpoint_dps = rate, .measured_dps = rate, .throttle = 0.5F}, kDt);
    CHECK(demand.x == 0.0F);
    CHECK(demand.y == 0.0F);
    CHECK(demand.z == 0.0F);
}

TEST_CASE("rate controller integrates only at or above the throttle floor", "[rate controller]") {
    fc::RateConfig cfg = i_only();
    cfg.i_throttle_min = 0.05F;
    fc::RateController rates(cfg);
    for (int i = 0; i < 100; ++i) {
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.04F}, kDt);
    }
    CHECK(rates.terms()[0].i == 0.0F);
    for (int i = 0; i < 100; ++i) {
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.05F}, kDt);
    }
    CHECK_THAT(rates.terms()[0].i, WithinAbs(100 * 1.0 * 10.0 * 0.001, 1e-4));
}

TEST_CASE("rate controller reports each axis's terms", "[rate controller]") {
    fc::RateController rates(p_only());
    rates.update({.setpoint_dps = {.x = 10.0F, .y = 20.0F, .z = 30.0F}, .throttle = 0.5F}, kDt);
    CHECK_THAT(rates.terms()[0].p, WithinAbs(0.1, 1e-6));
    CHECK_THAT(rates.terms()[1].p, WithinAbs(0.2, 1e-6));
    CHECK_THAT(rates.terms()[2].p, WithinAbs(0.3, 1e-6));
}

TEST_CASE("rate controller reset clears the I terms", "[rate controller]") {
    fc::RateController rates(i_only());
    for (int i = 0; i < 100; ++i) {
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 10.0F, .z = 10.0F}, .throttle = 0.5F}, kDt);
    }
    rates.reset();
    for (const fc::PidTerms& t : rates.terms()) {
        CHECK(t.i == 0.0F);
    }
}

TEST_CASE("rate controller clear_i clears the I terms", "[rate controller]") {
    fc::RateController rates(i_only());
    for (int i = 0; i < 100; ++i) {
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 10.0F, .z = 10.0F}, .throttle = 0.5F}, kDt);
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
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F}, kDt);
    }
    fc::RateConfig stiffer = i_only();
    stiffer.roll.kp = 0.02F;
    rates.set_config(stiffer);
    const fc::Vec3 demand =
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F}, kDt);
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

// ---------------------------------------------------------------------------
// Feedforward
// ---------------------------------------------------------------------------

TEST_CASE("rate controller adds feedforward for a moving setpoint on every axis in acro",
          "[rate controller]") {
    fc::RateController rates(pids_alone({.kf = 0.0001F, .i_limit = 1.0F}));
    const fc::Vec3 demand = rates.update(
        {.setpoint_rate_dps_per_s = {.x = 1000.0F, .y = -2000.0F, .z = 500.0F}, .throttle = 0.5F},
        kDt);
    CHECK_THAT(demand.x, WithinAbs(0.1, 1e-6));
    CHECK_THAT(demand.y, WithinAbs(-0.2, 1e-6));
    CHECK_THAT(demand.z, WithinAbs(0.05, 1e-6));
    CHECK_THAT(rates.terms()[0].f, WithinAbs(0.1, 1e-6));
}

TEST_CASE("rate controller gives roll and pitch no feedforward while levelling, and yaw its own",
          "[rate controller]") {
    // In angle mode the sticks set a tilt: how fast they move isn't how fast the quad should
    // turn. Yaw is still a rate.
    fc::RateController rates(pids_alone({.kf = 0.0001F, .i_limit = 1.0F}));
    const fc::Vec3 demand =
        rates.update({.setpoint_rate_dps_per_s = {.x = 1000.0F, .y = -2000.0F, .z = 500.0F},
                      .throttle = 0.5F,
                      .levelling = true},
                     kDt);
    CHECK(demand.x == 0.0F);
    CHECK(demand.y == 0.0F);
    CHECK_THAT(demand.z, WithinAbs(0.05, 1e-6));
}

// ---------------------------------------------------------------------------
// I-term relax
// ---------------------------------------------------------------------------

namespace {

// I only on every axis, with I-term relax at Betaflight's 15 Hz.
fc::RateConfig i_relaxed() {
    fc::RateConfig cfg = i_only();
    cfg.iterm_relax_cutoff_hz = 15.0F;
    return cfg;
}

} // namespace

TEST_CASE("i-term relax: a setpoint that jumps 40 dps or more stops roll's and pitch's I terms",
          "[rate controller]") {
    fc::RateController rates(i_relaxed());
    // The first step after a jump of 200: the setpoint is 200 x (1 - k) from its low-passed
    // self, far past the 40 dps threshold. Yaw has no relax, and takes it all in.
    rates.update({.setpoint_dps = {.x = 200.0F, .y = -200.0F, .z = 200.0F}, .throttle = 0.5F}, kDt);
    CHECK(rates.i_share()[0] == 0.0F);
    CHECK(rates.i_share()[1] == 0.0F);
    CHECK(rates.terms()[0].i == 0.0F);
    CHECK(rates.terms()[1].i == 0.0F);
    CHECK_THAT(rates.terms()[2].i, WithinAbs(1.0 * 200.0 * 0.001, 1e-6));
}

TEST_CASE("i-term relax: the share comes back as the setpoint is held", "[rate controller]") {
    // The low-pass closes on a held setpoint with a time constant of 1 / (2 pi 15) = 10.6 ms.
    // The share is 1 - (distance / 40): after a jump of 200 it leaves 0 when the distance is
    // back to 40, which is ln 5 time constants on, 17 ms; and it is 0.5 at ln 10 of them, 24 ms.
    fc::RateController rates(i_relaxed());
    const fc::RateStep held{.setpoint_dps = {.x = 200.0F, .y = 0.0F, .z = 0.0F},
                            .measured_dps = {.x = 200.0F, .y = 0.0F, .z = 0.0F},
                            .throttle = 0.5F};
    int first_above_zero = -1;
    int first_above_half = -1;
    for (int i = 0; i < 200; ++i) {
        rates.update(held, kDt);
        const float share = rates.i_share()[0];
        if (first_above_zero < 0 && share > 0.0F) {
            first_above_zero = i + 1;
        }
        if (first_above_half < 0 && share > 0.5F) {
            first_above_half = i + 1;
        }
    }
    CHECK(first_above_zero >= 16);
    CHECK(first_above_zero <= 19);
    CHECK(first_above_half >= 23);
    CHECK(first_above_half <= 26);
    CHECK(rates.i_share()[0] > 0.99F);
    // Pitch's setpoint never moved: it took everything in throughout.
    CHECK(rates.i_share()[1] == 1.0F);
}

TEST_CASE("i-term relax: through a quick move, the I term gathers a third of what it would",
          "[rate controller]") {
    // A flick: 300 dps asked for 0.1 s, the quad getting there late (the measured rate lags the
    // setpoint through a 30 ms low-pass, as the motors make it), then back to 0 for 0.1 s. The
    // error through it is only lag. Without relax the I term takes it all in on the way up and
    // gives it back on the way down; what matters is how far it swings meanwhile.
    const auto biggest_i = [](const fc::RateConfig& cfg) {
        fc::RateController rates(cfg);
        fc::Pt1Filter quad(1.0F / (2.0F * std::numbers::pi_v<float> * 0.030F), kDt);
        float biggest = 0.0F;
        for (int i = 0; i < 200; ++i) {
            const float setpoint = i < 100 ? 300.0F : 0.0F;
            const float measured = quad.apply(setpoint);
            rates.update({.setpoint_dps = {.x = setpoint, .y = 0.0F, .z = 0.0F},
                          .measured_dps = {.x = measured, .y = 0.0F, .z = 0.0F},
                          .throttle = 0.5F},
                         kDt);
            biggest = std::max(biggest, std::fabs(rates.terms()[0].i));
        }
        return biggest;
    };
    // Room for the I term to show how far it goes: a limit far above the 9 it reaches.
    const fc::RateConfig plain = pids_alone({.ki = 1.0F, .i_limit = 100.0F});
    fc::RateConfig relaxed = plain;
    relaxed.iterm_relax_cutoff_hz = 15.0F;
    const float without = biggest_i(plain);
    const float with = biggest_i(relaxed);
    INFO("biggest I term: " << without << " without relax, " << with << " with");
    // Without: the lag's area, 300 dps x 30 ms = 9 degrees, times ki 1 (a little less in 0.1 s).
    CHECK_THAT(without, WithinAbs(9.0, 0.5));
    // With: nothing for the first 21 ms (until the setpoint's low-pass, 10.6 ms, is within 40
    // of the 300: ln 7.5 time constants), by when the error is down to 147; then a growing
    // share of what is left. The integral of 300 e^(-t/30) (1 - 7.5 e^(-t/10.6)) from there is
    // 3.3, in steps of 1 ms 2.9.
    CHECK_THAT(with, WithinAbs(3.1, 0.4));
}

TEST_CASE("i-term relax: a slowly moving setpoint is left alone", "[rate controller]") {
    // A setpoint rising at 100 dps a second sits 100 x 10.6 ms = 1.06 dps from its low-passed
    // self: the share is 1 - 1.06 / 40 = 0.973.
    fc::RateController rates(i_relaxed());
    for (int i = 0; i < 500; ++i) {
        rates.update({.setpoint_dps = {.x = static_cast<float>(i) * 0.1F, .y = 0.0F, .z = 0.0F},
                      .throttle = 0.5F},
                     kDt);
    }
    CHECK_THAT(rates.i_share()[0], WithinAbs(0.973, 0.005));
}

TEST_CASE("i-term relax: while levelling, a fifth of the movement is enough", "[rate controller]") {
    // The angle loop's setpoints move less than the sticks' do, so Betaflight counts 8 dps
    // there where acro counts 40. A jump of 20: acro leaves 1 - 20/40 at first, levelling 0.
    fc::RateController acro(i_relaxed());
    fc::RateController level(i_relaxed());
    const fc::Vec3 setpoint{.x = 20.0F, .y = 0.0F, .z = 0.0F};
    acro.update({.setpoint_dps = setpoint, .throttle = 0.5F}, kDt);
    level.update({.setpoint_dps = setpoint, .throttle = 0.5F, .levelling = true}, kDt);
    CHECK(acro.i_share()[0] > 0.5F);
    CHECK(acro.i_share()[0] < 0.6F);
    CHECK(level.i_share()[0] == 0.0F);
}

TEST_CASE("i-term relax: a cut-off of 0 turns it off, and below the throttle floor nothing is "
          "taken in whatever the share",
          "[rate controller]") {
    fc::RateController off(i_only());
    off.update({.setpoint_dps = {.x = 200.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F}, kDt);
    CHECK(off.i_share()[0] == 1.0F);
    CHECK_THAT(off.terms()[0].i, WithinAbs(0.2, 1e-6));

    fc::RateController low(i_relaxed());
    for (int i = 0; i < 300; ++i) {
        low.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.0F}, kDt);
    }
    CHECK(low.i_share()[0] > 0.99F); // the setpoint is still: relax would let it all in
    CHECK(low.terms()[0].i == 0.0F);
}

TEST_CASE("i-term relax: reset forgets where the setpoints were", "[rate controller]") {
    fc::RateController rates(i_relaxed());
    for (int i = 0; i < 300; ++i) {
        rates.update({.setpoint_dps = {.x = 200.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F}, kDt);
    }
    REQUIRE(rates.i_share()[0] > 0.99F);
    rates.reset();
    CHECK(rates.i_share()[0] == 1.0F);
    // From nothing, 200 is a jump again.
    rates.update({.setpoint_dps = {.x = 200.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F}, kDt);
    CHECK(rates.i_share()[0] == 0.0F);
}

// ---------------------------------------------------------------------------
// Throttle PID attenuation
// ---------------------------------------------------------------------------

TEST_CASE("tpa: D is whole up to the breakpoint and 35 % of itself at full throttle",
          "[rate controller]") {
    const fc::RateConfig cfg; // Betaflight's defaults: 65 % from a throttle of 0.35
    CHECK(fc::tpa_factor(0.0F, cfg) == 1.0F);
    CHECK(fc::tpa_factor(0.35F, cfg) == 1.0F);
    // Half way from the breakpoint to full throttle, half the 65 % is off.
    CHECK_THAT(fc::tpa_factor(0.675F, cfg), WithinAbs(1.0 - 0.325, 1e-5));
    CHECK_THAT(fc::tpa_factor(1.0F, cfg), WithinAbs(0.35, 1e-5));
}

TEST_CASE("tpa: a throttle outside 0 .. 1 counts as the end it is past", "[rate controller]") {
    const fc::RateConfig cfg;
    CHECK(fc::tpa_factor(-0.5F, cfg) == 1.0F);
    CHECK_THAT(fc::tpa_factor(1.7F, cfg), WithinAbs(0.35, 1e-5));
}

TEST_CASE("tpa: a rate of 0, below 0 or not a number takes nothing off", "[rate controller]") {
    fc::RateConfig cfg;
    for (const float rate : {0.0F, -0.3F, std::numeric_limits<float>::quiet_NaN()}) {
        cfg.tpa_rate = rate;
        CHECK(fc::tpa_factor(1.0F, cfg) == 1.0F);
    }
}

TEST_CASE("tpa: a rate above 1 takes D to nothing at full throttle and never below",
          "[rate controller]") {
    fc::RateConfig cfg;
    cfg.tpa_rate = 3.0F;
    CHECK_THAT(fc::tpa_factor(1.0F, cfg), WithinAbs(0.0, 1e-6));
    CHECK(fc::tpa_factor(0.7F, cfg) > 0.0F);
}

TEST_CASE("tpa: a breakpoint at or past full throttle still gives a finite factor",
          "[rate controller]") {
    fc::RateConfig cfg;
    cfg.tpa_breakpoint = 1.0F; // held at 0.99, as Betaflight holds it
    const float at_full = fc::tpa_factor(1.0F, cfg);
    CHECK_THAT(at_full, WithinAbs(0.35, 1e-3));
    CHECK(fc::tpa_factor(0.98F, cfg) == 1.0F);
}

TEST_CASE("tpa: the rate loop's D shrinks with the throttle, and P and I don't",
          "[rate controller]") {
    fc::RateConfig cfg = pids_alone({.kp = 0.01F, .ki = 1.0F, .kd = 0.001F, .i_limit = 1.0F});
    cfg.tpa_rate = 0.65F;
    cfg.tpa_breakpoint = 0.35F;
    const auto terms_at = [&cfg](float throttle) {
        fc::RateController rates(cfg);
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F}, .throttle = throttle},
                     kDt);
        // The measured rate moves by 1 dps in the step: D is -0.001 x 1 / 0.001 = -1.
        rates.update({.setpoint_dps = {.x = 10.0F, .y = 0.0F, .z = 0.0F},
                      .measured_dps = {.x = 1.0F, .y = 0.0F, .z = 0.0F},
                      .throttle = throttle},
                     kDt);
        return rates.terms()[0];
    };
    const fc::PidTerms hover = terms_at(0.3F);
    const fc::PidTerms flat_out = terms_at(1.0F);
    CHECK_THAT(hover.d, WithinAbs(-1.0, 1e-4));
    CHECK_THAT(flat_out.d, WithinAbs(-0.35, 1e-4));
    CHECK(flat_out.p == hover.p);
    CHECK(flat_out.i == hover.i);
}
