#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/attitude.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// Roadmap A1.8. The estimator is tested against "truth" made here: an attitude integrated exactly,
// and what an accelerometer reads at that attitude when still (1 g up, seen from the body).

namespace {

constexpr float kDt = 0.001F;
constexpr double kPi = std::numbers::pi;

// What a still accelerometer reads at attitude q: gravity's reaction, 1 g up (world -z).
fc::Vec3 accel_at_rest(fc::Quat q) {
    return fc::rotate_inverse(q, {.x = 0.0F, .y = 0.0F, .z = -1.0F});
}

// The angle between two attitudes' "down" directions, degrees: roll and pitch error together,
// heading ignored (gravity can't tell headings apart).
double tilt_error_deg(fc::Quat a, fc::Quat b) {
    const fc::Vec3 down{.x = 0.0F, .y = 0.0F, .z = 1.0F};
    const float c =
        std::clamp(fc::dot(fc::rotate_inverse(a, down), fc::rotate_inverse(b, down)), -1.0F, 1.0F);
    return static_cast<double>(fc::rad_to_deg(std::acos(c)));
}

fc::Quat roll_pitch(float roll_deg, float pitch_deg) {
    return fc::from_euler({.roll_rad = fc::deg_to_rad(roll_deg),
                           .pitch_rad = fc::deg_to_rad(pitch_deg),
                           .yaw_rad = 0.0F});
}

} // namespace

// ---------------------------------------------------------------------------
// tilt_from_accel
// ---------------------------------------------------------------------------

TEST_CASE("tilt from the accelerometer is level for 1 g straight up", "[attitude]") {
    const fc::Euler e = fc::tilt_from_accel({.x = 0.0F, .y = 0.0F, .z = -1.0F});
    CHECK(e.roll_rad == 0.0F);
    CHECK(e.pitch_rad == 0.0F);
    CHECK(e.yaw_rad == 0.0F);
}

TEST_CASE("tilt from the accelerometer reads roll and pitch back, whatever the heading",
          "[attitude]") {
    const float roll = GENERATE(-60.0F, -20.0F, 0.0F, 15.0F, 45.0F, 80.0F);
    const float pitch = GENERATE(-70.0F, -10.0F, 0.0F, 30.0F, 60.0F);
    const float yaw = GENERATE(0.0F, 120.0F);
    CAPTURE(roll, pitch, yaw);
    const fc::Quat q = fc::from_euler({.roll_rad = fc::deg_to_rad(roll),
                                       .pitch_rad = fc::deg_to_rad(pitch),
                                       .yaw_rad = fc::deg_to_rad(yaw)});
    const fc::Euler e = fc::tilt_from_accel(accel_at_rest(q));
    CHECK_THAT(fc::rad_to_deg(e.roll_rad), WithinAbs(static_cast<double>(roll), 1e-3));
    CHECK_THAT(fc::rad_to_deg(e.pitch_rad), WithinAbs(static_cast<double>(pitch), 1e-3));
    CHECK(e.yaw_rad == 0.0F);
}

TEST_CASE("tilt from the accelerometer of a quad rolled 30 degrees right", "[attitude]") {
    // 1 g up seen from a body rolled right leans to its left: (0, -sin 30, -cos 30).
    const fc::Euler e = fc::tilt_from_accel({.x = 0.0F, .y = -0.5F, .z = -0.8660254F});
    CHECK_THAT(e.roll_rad, WithinAbs(kPi / 6.0, 1e-6));
}

TEST_CASE("tilt from the accelerometer in free fall gives no NaN", "[attitude]") {
    const fc::Euler e = fc::tilt_from_accel({});
    CHECK_FALSE(std::isnan(e.roll_rad));
    CHECK_FALSE(std::isnan(e.pitch_rad));
}

// ---------------------------------------------------------------------------
// The estimator
// ---------------------------------------------------------------------------

TEST_CASE("attitude estimate of a level, still quad stays level", "[attitude]") {
    fc::AttitudeEstimator est;
    for (int i = 0; i < 10000; ++i) {
        est.update({}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 1e-3);
    CHECK_THAT(est.euler().yaw_rad, WithinAbs(0.0, 1e-6));
}

TEST_CASE("attitude estimate tracks a constant rotation through the gyro", "[attitude]") {
    // 45 dps of yaw for 2 s is 90 degrees. Gravity says nothing about heading, so all of it comes
    // from the gyro.
    fc::AttitudeEstimator est;
    fc::Quat truth;
    const fc::Vec3 rate_dps{.x = 0.0F, .y = 0.0F, .z = 45.0F};
    for (int i = 0; i < 2000; ++i) {
        truth = fc::integrate(truth, rate_dps / fc::kDegPerRad, kDt);
        est.update(rate_dps, accel_at_rest(truth), kDt);
    }
    CHECK_THAT(fc::rad_to_deg(est.euler().yaw_rad), WithinAbs(90.0, 0.1));
    CHECK(tilt_error_deg(est.attitude(), truth) < 0.1);
}

TEST_CASE("attitude estimate tracks a slow roll that the accelerometer agrees with", "[attitude]") {
    fc::AttitudeEstimator est;
    fc::Quat truth;
    const fc::Vec3 rate_dps{.x = 20.0F, .y = 0.0F, .z = 0.0F};
    for (int i = 0; i < 1500; ++i) {
        truth = fc::integrate(truth, rate_dps / fc::kDegPerRad, kDt);
        est.update(rate_dps, accel_at_rest(truth), kDt);
    }
    CHECK_THAT(fc::rad_to_deg(est.euler().roll_rad), WithinAbs(30.0, 0.1));
}

TEST_CASE("attitude estimate from a wrong start converges on the true tilt", "[attitude]") {
    const float start_roll = GENERATE(-40.0F, -10.0F, 15.0F, 60.0F);
    const float start_pitch = GENERATE(-30.0F, 0.0F, 25.0F);
    CAPTURE(start_roll, start_pitch);
    fc::AttitudeEstimator est;
    est.reset(roll_pitch(start_roll, start_pitch));
    const fc::Quat truth = roll_pitch(10.0F, -5.0F);
    // kp = 0.2 per second pulls it most of the way in 20 s; the integral, once the error is small,
    // finishes the job.
    for (int i = 0; i < 20000; ++i) {
        est.update({}, accel_at_rest(truth), kDt);
    }
    CHECK(tilt_error_deg(est.attitude(), truth) < 1.0);
    for (int i = 0; i < 40000; ++i) {
        est.update({}, accel_at_rest(truth), kDt);
    }
    CHECK(tilt_error_deg(est.attitude(), truth) < 0.5);
}

TEST_CASE("attitude estimate in fast mode converges in about a second", "[attitude]") {
    fc::AttitudeEstimator est;
    est.reset(roll_pitch(20.0F, -15.0F));
    for (int i = 0; i < 1000; ++i) {
        est.update({}, accel_at_rest(fc::Quat{}), kDt, true);
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 0.5); // kp_fast = 5: e^-5 of 25 degrees
    for (int i = 0; i < 500; ++i) {
        est.update({}, accel_at_rest(fc::Quat{}), kDt, true);
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 0.05);
}

TEST_CASE("attitude estimate doesn't learn a bias from a big start-up error", "[attitude]") {
    // 40 degrees off, with a perfect gyro: there is no bias to learn, and the gate keeps the
    // integral from mistaking the error for one while it is large.
    fc::AttitudeEstimator est;
    est.reset(roll_pitch(40.0F, 0.0F));
    for (int i = 0; i < 3000; ++i) {
        est.update({}, accel_at_rest(fc::Quat{}), kDt);
    }
    CHECK(est.bias_dps().x == 0.0F);
}

TEST_CASE("attitude estimate doesn't learn a bias in fast mode", "[attitude]") {
    fc::AttitudeEstimator est;
    for (int i = 0; i < 3000; ++i) {
        est.update({.x = 0.5F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt,
                   true);
    }
    CHECK(est.bias_dps().x == 0.0F);
}

TEST_CASE("attitude estimate in normal mode is slow to believe the accelerometer", "[attitude]") {
    // The same start, one second, without `fast`: still well off. That patience is what keeps the
    // estimate steady when the accelerometer is fooled by acceleration.
    fc::AttitudeEstimator est;
    est.reset(roll_pitch(20.0F, 0.0F));
    for (int i = 0; i < 1000; ++i) {
        est.update({}, accel_at_rest(fc::Quat{}), kDt);
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) > 10.0);
}

TEST_CASE("attitude estimate learns a gyro bias that calibration missed", "[attitude]") {
    // A bias of 0.5 dps on roll and -0.3 on pitch; the quad is really still and level.
    fc::AttitudeEstimator est;
    const fc::Vec3 bias{.x = 0.5F, .y = -0.3F, .z = 0.0F};
    for (int i = 0; i < 120000; ++i) { // 2 minutes
        est.update(bias, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    CHECK_THAT(est.bias_dps().x, WithinAbs(0.5, 0.05));
    CHECK_THAT(est.bias_dps().y, WithinAbs(-0.3, 0.05));
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 0.5);
}

TEST_CASE("attitude estimate without the accelerometer drifts with a gyro bias", "[attitude]") {
    // kp = ki = 0: the gyro alone. 1 dps of bias for 10 s is 10 degrees.
    fc::AttitudeEstimator est({.kp = 0.0F, .kp_fast = 0.0F, .ki = 0.0F});
    for (int i = 0; i < 10000; ++i) {
        est.update({.x = 1.0F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    CHECK_THAT(fc::rad_to_deg(est.euler().roll_rad), WithinAbs(10.0, 0.05));
}

TEST_CASE("attitude estimate ignores an accelerometer reading far from 1 g", "[attitude]") {
    // Free fall (0 g) or a hard climb (2 g) say nothing reliable about down.
    const float g = GENERATE(0.0F, 0.5F, 0.94F, 1.06F, 1.5F, 2.0F);
    CAPTURE(g);
    fc::AttitudeEstimator est;
    for (int i = 0; i < 5000; ++i) {
        est.update({}, {.x = 0.0F, .y = g, .z = 0.0F}, kDt); // would mean "on its side"
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 1e-3);
    CHECK(est.accel_trust() == 0.0F);
}

TEST_CASE("attitude estimate ignores the accelerometer while rotating fast", "[attitude]") {
    // 300 dps of roll for 0.1 s with an accelerometer that insists on level: follow the gyro.
    fc::AttitudeEstimator est;
    for (int i = 0; i < 100; ++i) {
        est.update({.x = 300.0F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    CHECK_THAT(fc::rad_to_deg(est.euler().roll_rad), WithinAbs(30.0, 0.01));
    CHECK(est.accel_trust() == 0.0F);
}

TEST_CASE("attitude estimate trusts the accelerometer less as rotation speeds up", "[attitude]") {
    fc::AttitudeEstimator est;
    est.update({}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    CHECK(est.accel_trust() == 1.0F);
    est.update({.x = 25.0F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    CHECK_THAT(est.accel_trust(), WithinAbs(0.5, 1e-5)); // half of the 50 dps limit
    est.update({}, {.x = 0.0F, .y = 0.0F, .z = -1.025F}, kDt);
    CHECK_THAT(est.accel_trust(), WithinAbs(0.5, 1e-4)); // half of the 0.05 g band
}

TEST_CASE("attitude estimate in fast mode trusts the accelerometer whatever the rotation",
          "[attitude]") {
    fc::AttitudeEstimator est;
    est.update({.x = 100.0F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt, true);
    CHECK(est.accel_trust() == 1.0F);
}

TEST_CASE("attitude estimate stays steady with noisy sensors", "[attitude]") {
    fc::AttitudeEstimator est;
    // Deterministic "noise": a few incommensurate sines.
    for (int i = 0; i < 20000; ++i) {
        const auto t = static_cast<float>(i) * kDt;
        const fc::Vec3 gyro{.x = 2.0F * std::sin(t * 377.0F),
                            .y = 2.0F * std::sin(t * 211.0F),
                            .z = 2.0F * std::sin(t * 157.0F)};
        const fc::Vec3 accel{.x = 0.02F * std::sin(t * 283.0F),
                             .y = 0.02F * std::sin(t * 331.0F),
                             .z = -1.0F + (0.01F * std::sin(t * 199.0F))};
        est.update(gyro, accel, kDt);
    }
    CHECK(tilt_error_deg(est.attitude(), fc::Quat{}) < 0.5);
}

TEST_CASE("attitude estimate keeps the heading: the accelerometer can't change yaw", "[attitude]") {
    fc::AttitudeEstimator est;
    est.reset(
        fc::from_euler({.roll_rad = 0.0F, .pitch_rad = 0.0F, .yaw_rad = fc::deg_to_rad(30.0F)}));
    for (int i = 0; i < 10000; ++i) {
        est.update({}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    CHECK_THAT(fc::rad_to_deg(est.euler().yaw_rad), WithinAbs(30.0, 1e-3));
}

TEST_CASE("attitude estimate reset puts it where it is told and forgets the bias", "[attitude]") {
    fc::AttitudeEstimator est;
    for (int i = 0; i < 10000; ++i) {
        est.update({.x = 0.5F, .y = 0.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = -1.0F}, kDt);
    }
    REQUIRE(est.bias_dps().x != 0.0F);
    est.reset(
        fc::from_euler({.roll_rad = 0.0F, .pitch_rad = 0.0F, .yaw_rad = fc::deg_to_rad(90.0F)}));
    CHECK_THAT(fc::rad_to_deg(est.euler().yaw_rad), WithinAbs(90.0, 1e-3));
    CHECK(est.bias_dps().x == 0.0F);
}
