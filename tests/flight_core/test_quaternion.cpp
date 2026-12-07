#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>

#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// Expected values are worked out by hand from the frame conventions in quaternion.hpp: body
// Forward-Right-Down, world North-East-Down, + roll = right side down, + pitch = nose up,
// + yaw = clockwise seen from above. Never copied from what the code returns.

namespace {

constexpr float kHalfPi = std::numbers::pi_v<float> / 2.0F;
constexpr double kPi = std::numbers::pi;

constexpr fc::Vec3 kForward{.x = 1.0F, .y = 0.0F, .z = 0.0F};
constexpr fc::Vec3 kRight{.x = 0.0F, .y = 1.0F, .z = 0.0F};
constexpr fc::Vec3 kDown{.x = 0.0F, .y = 0.0F, .z = 1.0F};

void check_vec3(fc::Vec3 v, double x, double y, double z, double margin = 1e-5) {
    CHECK_THAT(v.x, WithinAbs(x, margin));
    CHECK_THAT(v.y, WithinAbs(y, margin));
    CHECK_THAT(v.z, WithinAbs(z, margin));
}

fc::Quat roll_by(float rad) {
    return fc::from_axis_angle(kForward, rad);
}
fc::Quat pitch_by(float rad) {
    return fc::from_axis_angle(kRight, rad);
}
fc::Quat yaw_by(float rad) {
    return fc::from_axis_angle(kDown, rad);
}

} // namespace

// ---------------------------------------------------------------------------
// Rotating vectors: body to world
// ---------------------------------------------------------------------------

TEST_CASE("the default quaternion is the identity rotation", "[quaternion]") {
    check_vec3(fc::rotate(fc::Quat{}, {.x = 1.0F, .y = -2.0F, .z = 3.0F}), 1.0, -2.0, 3.0);
}

TEST_CASE("a +90 degree roll quaternion puts the right side down", "[quaternion]") {
    check_vec3(fc::rotate(roll_by(kHalfPi), kRight), 0.0, 0.0, 1.0); // right now points down
    check_vec3(fc::rotate(roll_by(kHalfPi), kForward), 1.0, 0.0, 0.0);
}

TEST_CASE("a +90 degree pitch quaternion lifts the nose straight up", "[quaternion]") {
    check_vec3(fc::rotate(pitch_by(kHalfPi), kForward), 0.0, 0.0, -1.0); // up is world -z
}

TEST_CASE("a +90 degree yaw quaternion turns the nose from north to east", "[quaternion]") {
    check_vec3(fc::rotate(yaw_by(kHalfPi), kForward), 0.0, 1.0, 0.0);
}

TEST_CASE("quaternion rotation keeps a vector's length", "[quaternion]") {
    const fc::Quat q = fc::from_euler({.roll_rad = 1.0F, .pitch_rad = 0.5F, .yaw_rad = -2.0F});
    CHECK_THAT(fc::length(fc::rotate(q, {.x = 1.0F, .y = -2.0F, .z = 2.0F})), WithinAbs(3.0, 1e-5));
}

TEST_CASE("quaternion rotate_inverse undoes rotate", "[quaternion]") {
    const fc::Quat q = fc::from_euler({.roll_rad = 0.3F, .pitch_rad = -0.7F, .yaw_rad = 2.1F});
    const fc::Vec3 v{.x = 0.4F, .y = -1.2F, .z = 3.3F};
    check_vec3(fc::rotate_inverse(q, fc::rotate(q, v)), 0.4, -1.2, 3.3);
    check_vec3(fc::rotate(q, fc::rotate_inverse(q, v)), 0.4, -1.2, 3.3);
}

// ---------------------------------------------------------------------------
// Combining and normalising
// ---------------------------------------------------------------------------

TEST_CASE("quaternion a * b rotates by b first, then by a", "[quaternion]") {
    // Lift the nose, then yaw: the nose still points straight up.
    check_vec3(fc::rotate(yaw_by(kHalfPi) * pitch_by(kHalfPi), kForward), 0.0, 0.0, -1.0);
    // Yaw first (nose to east), then pitch about the world's east axis: the nose stays east.
    check_vec3(fc::rotate(pitch_by(kHalfPi) * yaw_by(kHalfPi), kForward), 0.0, 1.0, 0.0);
}

TEST_CASE("quaternion product matches rotating twice", "[quaternion]") {
    const fc::Quat a = fc::from_euler({.roll_rad = 0.4F, .pitch_rad = -0.2F, .yaw_rad = 1.1F});
    const fc::Quat b = fc::from_euler({.roll_rad = -1.3F, .pitch_rad = 0.6F, .yaw_rad = 0.2F});
    const fc::Vec3 v{.x = 1.0F, .y = 2.0F, .z = 3.0F};
    const fc::Vec3 twice = fc::rotate(a, fc::rotate(b, v));
    check_vec3(fc::rotate(a * b, v), twice.x, twice.y, twice.z);
}

TEST_CASE("quaternion conjugate is the inverse rotation", "[quaternion]") {
    const fc::Quat q = fc::from_euler({.roll_rad = 0.2F, .pitch_rad = 0.4F, .yaw_rad = 0.6F});
    const fc::Quat id = q * fc::conjugate(q);
    CHECK_THAT(id.w, WithinAbs(1.0, 1e-6));
    CHECK_THAT(id.x, WithinAbs(0.0, 1e-6));
    CHECK_THAT(id.y, WithinAbs(0.0, 1e-6));
    CHECK_THAT(id.z, WithinAbs(0.0, 1e-6));
}

TEST_CASE("quaternion normalized scales to length 1", "[quaternion]") {
    const fc::Quat q = fc::normalized({.w = 2.0F, .x = 0.0F, .y = 0.0F, .z = 2.0F});
    CHECK_THAT(fc::norm(q), WithinAbs(1.0, 1e-6));
    CHECK_THAT(q.w, WithinAbs(std::sqrt(0.5), 1e-6));
    CHECK_THAT(q.z, WithinAbs(std::sqrt(0.5), 1e-6));
}

TEST_CASE("quaternion normalized turns zero into the identity instead of NaN", "[quaternion]") {
    const fc::Quat q = fc::normalized({.w = 0.0F, .x = 0.0F, .y = 0.0F, .z = 0.0F});
    CHECK(q.w == 1.0F);
    CHECK(q.x == 0.0F);
}

TEST_CASE("quaternion from_axis_angle ignores the axis's length, and a zero axis is no rotation",
          "[quaternion]") {
    const fc::Quat a = fc::from_axis_angle({.x = 0.0F, .y = 0.0F, .z = 5.0F}, kHalfPi);
    check_vec3(fc::rotate(a, kForward), 0.0, 1.0, 0.0);
    check_vec3(fc::rotate(fc::from_axis_angle({}, 1.0F), kForward), 1.0, 0.0, 0.0);
}

// ---------------------------------------------------------------------------
// Euler angles
// ---------------------------------------------------------------------------

TEST_CASE("quaternion Euler angles round-trip", "[quaternion]") {
    const float roll = GENERATE(-3.0F, -0.5F, 0.0F, 0.3F, 1.2F, 3.0F);
    const float pitch = GENERATE(-1.4F, -0.2F, 0.0F, 0.7F, 1.5F);
    const float yaw = GENERATE(-3.0F, -1.0F, 0.0F, 0.9F, 2.8F);
    CAPTURE(roll, pitch, yaw);
    const fc::Euler e =
        fc::to_euler(fc::from_euler({.roll_rad = roll, .pitch_rad = pitch, .yaw_rad = yaw}));
    CHECK_THAT(e.roll_rad, WithinAbs(static_cast<double>(roll), 1e-3));
    CHECK_THAT(e.pitch_rad, WithinAbs(static_cast<double>(pitch), 1e-3));
    CHECK_THAT(e.yaw_rad, WithinAbs(static_cast<double>(yaw), 1e-3));
}

TEST_CASE("quaternion from_euler applies yaw, then pitch, then roll", "[quaternion]") {
    // Yaw 90 (nose east), then roll 90 about the new forward axis: the right side points down.
    const fc::Quat q = fc::from_euler({.roll_rad = kHalfPi, .pitch_rad = 0.0F, .yaw_rad = kHalfPi});
    check_vec3(fc::rotate(q, kForward), 0.0, 1.0, 0.0);
    check_vec3(fc::rotate(q, kRight), 0.0, 0.0, 1.0);
}

TEST_CASE("quaternion from_euler matches the single-axis rotations", "[quaternion]") {
    const fc::Vec3 v{.x = 0.3F, .y = -0.4F, .z = 0.8F};
    const fc::Vec3 roll =
        fc::rotate(fc::from_euler({.roll_rad = 0.5F, .pitch_rad = 0.0F, .yaw_rad = 0.0F}), v);
    const fc::Vec3 expected = fc::rotate(roll_by(0.5F), v);
    check_vec3(roll, expected.x, expected.y, expected.z);
}

TEST_CASE("quaternion to_euler gives no NaN at plus or minus 90 degrees of pitch", "[quaternion]") {
    const float sign = GENERATE(-1.0F, 1.0F);
    const fc::Euler e = fc::to_euler(pitch_by(sign * kHalfPi));
    CHECK_FALSE(std::isnan(e.pitch_rad));
    CHECK_THAT(e.pitch_rad, WithinAbs(static_cast<double>(sign) * kPi / 2.0, 1e-3));
}

TEST_CASE("quaternion tilt is the angle from level, whatever the heading", "[quaternion]") {
    CHECK_THAT(fc::tilt_rad(fc::Quat{}), WithinAbs(0.0, 1e-3));
    CHECK_THAT(fc::tilt_rad(roll_by(fc::deg_to_rad(30.0F))), WithinAbs(kPi / 6.0, 1e-4));
    CHECK_THAT(fc::tilt_rad(pitch_by(fc::deg_to_rad(-50.0F))), WithinAbs(50.0 * kPi / 180.0, 1e-4));
    CHECK_THAT(fc::tilt_rad(yaw_by(2.0F) * roll_by(fc::deg_to_rad(30.0F))),
               WithinAbs(kPi / 6.0, 1e-4));
    CHECK_THAT(fc::tilt_rad(roll_by(std::numbers::pi_v<float>)), WithinAbs(kPi, 1e-3));
}

// ---------------------------------------------------------------------------
// Integrating a body rate
// ---------------------------------------------------------------------------

TEST_CASE("quaternion integrate turns at a constant body rate", "[quaternion]") {
    // 90 dps of roll for 1 s, in 1000 steps, is 90 degrees of roll.
    fc::Quat q;
    for (int i = 0; i < 1000; ++i) {
        q = fc::integrate(q, {.x = fc::deg_to_rad(90.0F), .y = 0.0F, .z = 0.0F}, 0.001F);
    }
    CHECK_THAT(fc::to_euler(q).roll_rad, WithinAbs(kPi / 2.0, 1e-3));
}

TEST_CASE("quaternion integrate is exact for a constant rate, however the time is split",
          "[quaternion]") {
    const fc::Vec3 rate{.x = 2.0F, .y = -1.0F, .z = 3.0F};
    const fc::Quat one = fc::integrate(fc::Quat{}, rate, 0.002F);
    const fc::Quat two = fc::integrate(fc::integrate(fc::Quat{}, rate, 0.001F), rate, 0.001F);
    CHECK_THAT(one.w, WithinAbs(static_cast<double>(two.w), 1e-6));
    CHECK_THAT(one.x, WithinAbs(static_cast<double>(two.x), 1e-6));
    CHECK_THAT(one.y, WithinAbs(static_cast<double>(two.y), 1e-6));
    CHECK_THAT(one.z, WithinAbs(static_cast<double>(two.z), 1e-6));
}

TEST_CASE("quaternion integrate uses body rates: yawing while rolled 90 tips the nose down",
          "[quaternion]") {
    // Rolled 90 degrees right, the body's down axis points west, along the ground. A body yaw
    // then swings the nose towards the lowered right side, which is now the ground.
    fc::Quat q = roll_by(kHalfPi);
    for (int i = 0; i < 100; ++i) {
        q = fc::integrate(q, {.x = 0.0F, .y = 0.0F, .z = kHalfPi}, 0.01F); // 90 degrees in all
    }
    check_vec3(fc::rotate(q, kForward), 0.0, 0.0, 1.0, 1e-4);
}

TEST_CASE("quaternion integrate keeps the length at 1 after many steps of tumbling",
          "[quaternion]") {
    fc::Quat q;
    for (int i = 0; i < 100000; ++i) {
        q = fc::integrate(q, {.x = 3.0F, .y = -5.0F, .z = 7.0F}, 0.001F);
    }
    CHECK_THAT(fc::norm(q), WithinAbs(1.0, 1e-5));
}

TEST_CASE("quaternion integrate with zero rate leaves the attitude alone", "[quaternion]") {
    const fc::Quat q0 = fc::from_euler({.roll_rad = 0.1F, .pitch_rad = 0.2F, .yaw_rad = 0.3F});
    const fc::Quat q = fc::integrate(q0, {}, 0.001F);
    CHECK(q.w == q0.w);
    CHECK(q.x == q0.x);
    CHECK(q.y == q0.y);
    CHECK(q.z == q0.z);
}
