#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/attitude.hpp>

#include <cmath>
#include <cstdint>

using Catch::Matchers::WithinAbs;

// Start-up gyro calibration. The rules from attitude.hpp: average `samples` readings, taken as
// two halves. A reading more than motion_threshold_dps from the average so far means the quad was
// knocked, and calibration starts again from that reading. Two halves whose averages are more
// than steady_dps apart mean it was still being moved, slowly: the earlier half is dropped. And
// it goes on once it is done: each later pair of halves that passes replaces the bias.

namespace {

fc::CalibrationConfig config(std::uint32_t samples,
                             float steady_dps = fc::CalibrationConfig{}.steady_dps) {
    return {.samples = samples, .motion_threshold_dps = 8.0F, .steady_dps = steady_dps};
}

// `readings` readings, each the same.
void feed(fc::GyroCalibrator& cal, fc::Vec3 gyro_dps, int readings) {
    for (int i = 0; i < readings; ++i) {
        cal.add(gyro_dps);
    }
}

} // namespace

TEST_CASE("gyro calibration averages the readings of a still quad", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(1000));
    const fc::Vec3 bias{.x = 1.2F, .y = -0.7F, .z = 0.3F};
    // Noise that averages out: +-0.1 dps alternating.
    for (int i = 0; i < 1000; ++i) {
        const float wobble = (i % 2 == 0) ? 0.1F : -0.1F;
        cal.add(bias + fc::Vec3{.x = wobble, .y = -wobble, .z = wobble});
    }
    REQUIRE(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.2, 1e-5));
    CHECK_THAT(cal.bias_dps().y, WithinAbs(-0.7, 1e-5));
    CHECK_THAT(cal.bias_dps().z, WithinAbs(0.3, 1e-5));
}

TEST_CASE("gyro calibration isn't done, and reports no bias, until it has enough readings",
          "[gyro calibration]") {
    fc::GyroCalibrator cal(config(1000));
    for (int i = 0; i < 999; ++i) {
        cal.add({.x = 2.0F, .y = 0.0F, .z = 0.0F});
    }
    CHECK_FALSE(cal.done());
    CHECK(cal.bias_dps().x == 0.0F);
    cal.add({.x = 2.0F, .y = 0.0F, .z = 0.0F});
    CHECK(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(2.0, 1e-6));
}

TEST_CASE("gyro calibration starts again when the quad is moved", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(100));
    for (int i = 0; i < 90; ++i) {
        cal.add({});
    }
    cal.add({.x = 0.0F, .y = 20.0F, .z = 0.0F}); // bumped
    for (int i = 0; i < 90; ++i) {
        cal.add({});
    }
    // 90 + 1 + 90 readings would have been enough without the bump: the bump started it again.
    CHECK_FALSE(cal.done());
    for (int i = 0; i < 20; ++i) {
        cal.add({});
    }
    CHECK(cal.done());
}

TEST_CASE("gyro calibration's new attempt starts from the reading that showed the movement",
          "[gyro calibration]") {
    fc::GyroCalibrator cal(config(10));
    cal.add({});
    cal.add({.x = 30.0F, .y = 0.0F, .z = 0.0F}); // a jump: start again from here
    for (int i = 0; i < 9; ++i) {
        cal.add({.x = 30.0F, .y = 0.0F, .z = 0.0F}); // a steady 30 is a bias, not movement
    }
    REQUIRE(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(30.0, 1e-4));
}

TEST_CASE("gyro calibration ignores a reading just inside the movement threshold",
          "[gyro calibration]") {
    // With steady_dps out of the way: this is about a knock alone.
    fc::GyroCalibrator cal(config(4, 100.0F));
    cal.add({});
    cal.add({.x = 7.9F, .y = 0.0F, .z = 0.0F});
    cal.add({});
    cal.add({});
    CHECK(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(7.9 / 4.0, 1e-5));
}

TEST_CASE("gyro calibration waits out a slow push, and doesn't average it in",
          "[gyro calibration]") {
    // A hand on the battery plug as the quad powers up: it turns the quad 1.2 degrees in the
    // first second, slowing, which is far too gentle to be a knock. Then it lets go. Averaged in,
    // that second left the gyro 1.2 deg/s out, and yaw creeping, until the next power-up.
    fc::GyroCalibrator cal(config(1000));
    const fc::Vec3 bias{.x = 0.3F, .y = -0.2F, .z = 0.1F};
    const auto turning = [&](float yaw_rate_dps) {
        return bias + fc::Vec3{.x = 0.0F, .y = 0.0F, .z = yaw_rate_dps};
    };
    feed(cal, turning(1.8F), 500);
    feed(cal, turning(0.6F), 500);
    CHECK_FALSE(cal.done()); // a second's readings, but not a still second
    feed(cal, turning(0.0F), 500);
    CHECK_FALSE(cal.done()); // still for half a second: the half before it wasn't
    feed(cal, turning(0.0F), 499);
    CHECK_FALSE(cal.done());
    cal.add(turning(0.0F));
    REQUIRE(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(0.3, 1e-5));
    CHECK_THAT(cal.bias_dps().y, WithinAbs(-0.2, 1e-5));
    CHECK_THAT(cal.bias_dps().z, WithinAbs(0.1, 1e-5));
}

TEST_CASE("gyro calibration takes two halves whose averages are within steady_dps, and no "
          "further apart",
          "[gyro calibration]") {
    fc::GyroCalibrator cal(config(100));
    REQUIRE(fc::CalibrationConfig{}.steady_dps == 0.1F);
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 50);
    SECTION("0.09 deg/s apart: still") {
        feed(cal, {.x = 1.09F, .y = 0.0F, .z = 0.0F}, 50);
        REQUIRE(cal.done());
        CHECK_THAT(cal.bias_dps().x, WithinAbs(1.045, 1e-5)); // the average of them all
    }
    SECTION("0.11 deg/s apart: moving") {
        feed(cal, {.x = 1.11F, .y = 0.0F, .z = 0.0F}, 50);
        CHECK_FALSE(cal.done());
        CHECK(cal.bias_dps().x == 0.0F);
    }
}

TEST_CASE("gyro calibration needs the halves to agree on every axis", "[gyro calibration]") {
    const fc::Vec3 moved = GENERATE(fc::Vec3{.x = 0.5F, .y = 0.0F, .z = 0.0F},
                                    fc::Vec3{.x = 0.0F, .y = -0.5F, .z = 0.0F},
                                    fc::Vec3{.x = 0.0F, .y = 0.0F, .z = 0.5F});
    fc::GyroCalibrator cal(config(100));
    feed(cal, moved, 50);
    feed(cal, {}, 50);
    CHECK_FALSE(cal.done());
}

TEST_CASE("gyro calibration keeps the later of two halves that disagree, for the next",
          "[gyro calibration]") {
    fc::GyroCalibrator cal(config(100));
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 50); // moving
    feed(cal, {}, 50);                                // still from here
    CHECK_FALSE(cal.done());
    feed(cal, {}, 49);
    CHECK_FALSE(cal.done());
    cal.add({});
    REQUIRE(cal.done()); // half a wait later, not a whole one
    CHECK(cal.bias_dps().x == 0.0F);
}

TEST_CASE("gyro calibration takes steady_dps from its config", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(100, 0.5F));
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 50);
    feed(cal, {.x = 1.4F, .y = 0.0F, .z = 0.0F}, 50);
    CHECK(cal.done());
}

TEST_CASE("gyro calibration rounds an odd count up, to two equal halves", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(3));
    feed(cal, {}, 3);
    CHECK_FALSE(cal.done());
    cal.add({});
    CHECK(cal.done());
}

TEST_CASE("gyro calibration goes on once it is done: the next still second replaces the bias",
          "[gyro calibration]") {
    // The first second to pass had the gentle end of a push in it, and is 0.04 deg/s out.
    fc::GyroCalibrator cal(config(100));
    feed(cal, {.x = 1.08F, .y = 0.0F, .z = 0.0F}, 50);
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 50);
    REQUIRE(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.04, 1e-5));
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 49);
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.04, 1e-5));
    cal.add({.x = 1.0F, .y = 0.0F, .z = 0.0F});
    CHECK(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.0, 1e-5));
}

TEST_CASE("gyro calibration keeps its bias through a later second that isn't still",
          "[gyro calibration]") {
    fc::GyroCalibrator cal(config(100));
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 100);
    REQUIRE(cal.done());
    // Picked up and turned, slowly: no two halves agree.
    for (const float rate : {1.5F, 2.0F, 2.5F, 2.0F, 1.5F}) {
        feed(cal, {.x = rate, .y = 0.0F, .z = 0.0F}, 50);
        CHECK(cal.done());
        CHECK_THAT(cal.bias_dps().x, WithinAbs(1.0, 1e-6));
    }
}

TEST_CASE("gyro calibration keeps its bias through a knock once it is done", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(10));
    feed(cal, {.x = 1.0F, .y = 0.0F, .z = 0.0F}, 10);
    REQUIRE(cal.done());
    feed(cal, {.x = 1.2F, .y = 0.0F, .z = 0.0F}, 9); // a half, and most of the next
    cal.add({.x = 100.0F, .y = 0.0F, .z = 0.0F});    // knocked: those are dropped
    CHECK(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.0, 1e-6));
    cal.add({.x = 1.2F, .y = 0.0F, .z = 0.0F}); // would have completed the pair
    CHECK_THAT(cal.bias_dps().x, WithinAbs(1.0, 1e-6));
}

TEST_CASE("gyro calibration restart throws the result away", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(2));
    cal.add({.x = 1.0F, .y = 0.0F, .z = 0.0F});
    cal.add({.x = 1.0F, .y = 0.0F, .z = 0.0F});
    REQUIRE(cal.done());
    cal.restart();
    CHECK_FALSE(cal.done());
    CHECK(cal.bias_dps().x == 0.0F);
}

TEST_CASE("gyro calibration takes 1000 readings, a second at 1 kHz, by default",
          "[gyro calibration]") {
    fc::GyroCalibrator cal;
    for (int i = 0; i < 999; ++i) {
        cal.add({});
    }
    CHECK_FALSE(cal.done());
    cal.add({});
    CHECK(cal.done());
}
