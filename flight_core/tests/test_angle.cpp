#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/angle.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>

using Catch::Matchers::WithinAbs;

// The rules in angle.hpp: the sticks, through the rates, as a share of full stick, times
// max_tilt_deg give the angles (pitch forward is nose down);
// the rate setpoint is kp times the angle error, the command held within the tilt limit, the roll
// error wrapped, the result held within max_rate_dps; yaw passes through.

namespace {

const fc::AngleConfig kCfg{.max_tilt_deg = 25.0F, .kp = 6.0F, .max_rate_dps = 300.0F};

// Straight-line rates, 270 deg/s at full stick on every axis: so the sticks set the angles in
// proportion, and the tests can say what they expect simply.
fc::RateConfig straight_rates() noexcept {
    fc::RateConfig rates;
    rates.max_rate_dps = {.x = 270.0F, .y = 270.0F, .z = 270.0F};
    rates.center_dps = rates.max_rate_dps;
    return rates;
}
const fc::RateConfig kRates = straight_rates();

fc::Euler attitude_deg(float roll, float pitch) {
    return {.roll_rad = fc::deg_to_rad(roll), .pitch_rad = fc::deg_to_rad(pitch), .yaw_rad = 0.0F};
}

fc::AttitudeCommand command(float roll_deg, float pitch_deg, float yaw_rate_dps = 0.0F) {
    fc::AttitudeCommand c;
    c.roll_deg = roll_deg;
    c.pitch_deg = pitch_deg;
    c.yaw_rate_dps = yaw_rate_dps;
    return c;
}

} // namespace

// ---------------------------------------------------------------------------
// attitude_command_from_rc
// ---------------------------------------------------------------------------

TEST_CASE("angle command from full right roll stick is the tilt limit, right side down",
          "[angle]") {
    fc::RcInput rc;
    rc.roll = 1.0F;
    CHECK_THAT(fc::attitude_command_from_rc(rc, kCfg, kRates).roll_deg, WithinAbs(25.0, 1e-5));
}

TEST_CASE("angle command from pitch stick forward is nose down", "[angle]") {
    fc::RcInput rc;
    rc.pitch = 1.0F;
    CHECK_THAT(fc::attitude_command_from_rc(rc, kCfg, kRates).pitch_deg, WithinAbs(-25.0, 1e-5));
    rc.pitch = -0.4F; // pulled back: nose up
    CHECK_THAT(fc::attitude_command_from_rc(rc, kCfg, kRates).pitch_deg, WithinAbs(10.0, 1e-5));
}

TEST_CASE("angle command reads the sticks through the rates' curve, as Betaflight's angle mode",
          "[angle]") {
    // Betaflight's default rates: half stick asks for 185 deg/s of 670 at full stick, so a tilt
    // of 185 / 670 of the limit. Yaw is acro's rate.
    const fc::RateConfig betaflight;
    fc::RcInput rc;
    rc.roll = 0.5F;
    rc.yaw = 0.5F;
    const fc::AttitudeCommand c = fc::attitude_command_from_rc(rc, kCfg, betaflight);
    CHECK_THAT(c.roll_deg, WithinAbs(25.0 * 185.0 / 670.0, 1e-4));
    CHECK_THAT(c.yaw_rate_dps, WithinAbs(185.0, 1e-3));
    rc.roll = 1.0F;
    CHECK_THAT(fc::attitude_command_from_rc(rc, kCfg, betaflight).roll_deg, WithinAbs(25.0, 1e-4));
}

TEST_CASE("angle command scales each stick in proportion", "[angle]") {
    fc::RcInput rc;
    rc.roll = -0.5F;
    rc.yaw = 0.25F;
    rc.throttle = 0.42F;
    const fc::AttitudeCommand c = fc::attitude_command_from_rc(rc, kCfg, kRates);
    CHECK_THAT(c.roll_deg, WithinAbs(-12.5, 1e-5));
    CHECK_THAT(c.yaw_rate_dps, WithinAbs(0.25 * 270.0, 1e-4));
    CHECK_THAT(c.throttle, WithinAbs(0.42, 1e-6));
}

TEST_CASE("angle command with the sticks centred is level and not turning", "[angle]") {
    const fc::AttitudeCommand c = fc::attitude_command_from_rc(fc::RcInput{}, kCfg, kRates);
    CHECK(c.roll_deg == 0.0F);
    CHECK(c.pitch_deg == 0.0F);
    CHECK(c.yaw_rate_dps == 0.0F);
}

// ---------------------------------------------------------------------------
// wrap_deg
// ---------------------------------------------------------------------------

TEST_CASE("angle wrap leaves -180 to 180 alone and folds the rest into it", "[angle]") {
    CHECK(fc::wrap_deg(0.0F) == 0.0F);
    CHECK_THAT(fc::wrap_deg(170.0F), WithinAbs(170.0, 1e-4));
    CHECK_THAT(fc::wrap_deg(-170.0F), WithinAbs(-170.0, 1e-4));
    CHECK_THAT(fc::wrap_deg(190.0F), WithinAbs(-170.0, 1e-4));
    CHECK_THAT(fc::wrap_deg(-190.0F), WithinAbs(170.0, 1e-4));
    CHECK_THAT(fc::wrap_deg(370.0F), WithinAbs(10.0, 1e-4));
    CHECK_THAT(fc::wrap_deg(-725.0F), WithinAbs(-5.0, 1e-4));
}

TEST_CASE("angle wrap always lands within -180 to 180", "[angle]") {
    for (float deg = -1000.0F; deg <= 1000.0F; deg += 7.3F) {
        CAPTURE(deg);
        const float w = fc::wrap_deg(deg);
        CHECK(w >= -180.0F);
        CHECK(w <= 180.0F);
    }
}

// ---------------------------------------------------------------------------
// angle_rate_setpoint_dps
// ---------------------------------------------------------------------------

TEST_CASE("angle loop asks for kp times the angle error", "[angle]") {
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(10.0F, -5.0F), attitude_deg(2.0F, 1.0F), kCfg);
    CHECK_THAT(sp.x, WithinAbs(6.0 * 8.0, 1e-3));  // roll: 10 - 2
    CHECK_THAT(sp.y, WithinAbs(6.0 * -6.0, 1e-3)); // pitch: -5 - 1
}

TEST_CASE("angle loop asks for nothing once the attitude matches", "[angle]") {
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(12.0F, -7.0F), attitude_deg(12.0F, -7.0F), kCfg);
    CHECK_THAT(sp.x, WithinAbs(0.0, 1e-3));
    CHECK_THAT(sp.y, WithinAbs(0.0, 1e-3));
}

TEST_CASE("angle loop tilted right asks to roll back left", "[angle]") {
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(0.0F, 0.0F), attitude_deg(20.0F, 0.0F), kCfg);
    CHECK(sp.x < 0.0F);
}

TEST_CASE("angle loop holds the rate it asks for within max_rate_dps", "[angle]") {
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(25.0F, -25.0F), attitude_deg(-60.0F, 60.0F), kCfg);
    CHECK(sp.x == 300.0F);
    CHECK(sp.y == -300.0F);
}

TEST_CASE("angle loop holds a command beyond the tilt limit to the limit", "[angle]") {
    // 40 degrees asked for; the quad is already at the 25 degree limit: nothing more to do.
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(40.0F, -40.0F), attitude_deg(25.0F, -25.0F), kCfg);
    CHECK_THAT(sp.x, WithinAbs(0.0, 1e-3));
    CHECK_THAT(sp.y, WithinAbs(0.0, 1e-3));
}

TEST_CASE("angle loop with a tilt limit below 0 aims for level, and with a rate limit below 0 "
          "asks for nothing",
          "[angle]") {
    // Limits the wrong way round, which nothing sets today, mustn't turn into commands.
    fc::AngleConfig no_tilt = kCfg;
    no_tilt.max_tilt_deg = -25.0F;
    const fc::Vec3 level =
        fc::angle_rate_setpoint_dps(command(40.0F, -40.0F), attitude_deg(10.0F, -10.0F), no_tilt);
    CHECK_THAT(level.x, WithinAbs(static_cast<double>(-10.0F * kCfg.kp), 1e-3));
    CHECK_THAT(level.y, WithinAbs(static_cast<double>(10.0F * kCfg.kp), 1e-3));

    fc::AngleConfig no_rate = kCfg;
    no_rate.max_rate_dps = -300.0F;
    const fc::Vec3 none =
        fc::angle_rate_setpoint_dps(command(25.0F, -25.0F), attitude_deg(-60.0F, 60.0F), no_rate);
    CHECK(none.x == 0.0F);
    CHECK(none.y == 0.0F);
}

TEST_CASE("angle loop rights an upside-down quad the short way round", "[angle]") {
    // Rolled to 170 degrees, aiming for -25: 165 degrees on through 180, or 195 back through 0.
    // The short way is to keep rolling right.
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(-25.0F, 0.0F), attitude_deg(170.0F, 0.0F), kCfg);
    CHECK(sp.x > 0.0F);
    // And the mirror image.
    const fc::Vec3 mirror =
        fc::angle_rate_setpoint_dps(command(25.0F, 0.0F), attitude_deg(-170.0F, 0.0F), kCfg);
    CHECK(mirror.x < 0.0F);
}

TEST_CASE("angle loop measures the attitude from the trims", "[angle]") {
    // An IMU that reads 3 degrees of roll and -2 of pitch with the quad level: that is level.
    fc::AngleConfig cfg = kCfg;
    cfg.trim_roll_deg = 3.0F;
    cfg.trim_pitch_deg = -2.0F;
    const fc::Vec3 level =
        fc::angle_rate_setpoint_dps(command(0.0F, 0.0F), attitude_deg(3.0F, -2.0F), cfg);
    CHECK_THAT(level.x, WithinAbs(0.0, 1e-3));
    CHECK_THAT(level.y, WithinAbs(0.0, 1e-3));
    // And a command is a tilt from there.
    const fc::Vec3 tilted =
        fc::angle_rate_setpoint_dps(command(10.0F, 5.0F), attitude_deg(3.0F, -2.0F), cfg);
    CHECK_THAT(tilted.x, WithinAbs(6.0 * 10.0, 1e-3));
    CHECK_THAT(tilted.y, WithinAbs(6.0 * 5.0, 1e-3));
}

TEST_CASE("angle loop passes the yaw rate straight through", "[angle]") {
    const float yaw = GENERATE(-200.0F, 0.0F, 45.0F);
    const fc::Vec3 sp =
        fc::angle_rate_setpoint_dps(command(0.0F, 0.0F, yaw), attitude_deg(10.0F, 5.0F), kCfg);
    CHECK(sp.z == yaw);
}

TEST_CASE("angle defaults: a 55 degree tilt limit, close to Betaflight's", "[angle]") {
    const fc::AngleConfig defaults;
    CHECK(defaults.max_tilt_deg == 55.0F);
}
