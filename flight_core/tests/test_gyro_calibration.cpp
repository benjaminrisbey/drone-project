#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/attitude.hpp>

#include <cmath>

using Catch::Matchers::WithinAbs;

// Roadmap A1.8: start-up gyro calibration. The rules from attitude.hpp: average `samples`
// readings; a reading more than motion_threshold_dps from the average so far means the quad was
// moved, and calibration starts again from that reading.

namespace {

fc::CalibrationConfig config(std::uint32_t samples) {
    return {.samples = samples, .motion_threshold_dps = 8.0F};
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
    fc::GyroCalibrator cal(config(3));
    cal.add({});
    cal.add({.x = 7.9F, .y = 0.0F, .z = 0.0F});
    cal.add({});
    CHECK(cal.done());
    CHECK_THAT(cal.bias_dps().x, WithinAbs(7.9 / 3.0, 1e-5));
}

TEST_CASE("gyro calibration ignores readings once it is done", "[gyro calibration]") {
    fc::GyroCalibrator cal(config(10));
    for (int i = 0; i < 10; ++i) {
        cal.add({.x = 1.0F, .y = 0.0F, .z = 0.0F});
    }
    cal.add({.x = 100.0F, .y = 0.0F, .z = 0.0F});
    CHECK(cal.done());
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
