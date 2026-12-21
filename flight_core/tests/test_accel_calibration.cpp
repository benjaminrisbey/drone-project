#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/attitude.hpp>
#include <fc/math.hpp>

#include <cmath>
#include <limits>

using Catch::Matchers::WithinAbs;

// The accelerometer's calibration. The rules from attitude.hpp: with the quad level and still,
// average the readings for duration_s and take 1 g up off the vertical axis; what is left is the
// offset. A gyro reading past still_dps, or an accelerometer reading more than knock_g from the
// average so far, means the quad moved. An offset past kAccelOffsetMaxG means it wasn't level.

namespace {

using State = fc::AccelCalibrator::State;

constexpr float kDt = 0.000125F;
constexpr int kASecond = 8000;

// What a level, still accelerometer reads if its offsets are `offset_g`.
fc::Vec3 level_with(fc::Vec3 offset_g) {
    return {.x = offset_g.x, .y = offset_g.y, .z = offset_g.z - 1.0F};
}

// `readings` samples, each the same, with the gyro still, a step of `dt` apart.
void feed(fc::AccelCalibrator& cal, fc::Vec3 accel_g, int readings, float dt = kDt) {
    for (int i = 0; i < readings; ++i) {
        cal.add(accel_g, {}, dt);
    }
}

void check_offset(const fc::AccelCalibrator& cal, fc::Vec3 want_g, double within_g = 1e-5) {
    CHECK_THAT(cal.offset_g().x, WithinAbs(static_cast<double>(want_g.x), within_g));
    CHECK_THAT(cal.offset_g().y, WithinAbs(static_cast<double>(want_g.y), within_g));
    CHECK_THAT(cal.offset_g().z, WithinAbs(static_cast<double>(want_g.z), within_g));
}

} // namespace

TEST_CASE("accel calibration measures nothing until it is started", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    CHECK(cal.state() == State::Idle);
    feed(cal, level_with({.x = 0.03F}), 2 * kASecond);
    CHECK(cal.state() == State::Idle);
    check_offset(cal, {});
}

TEST_CASE("accel calibration of a perfect, level accelerometer finds no offset",
          "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with({}), kASecond + 1);
    CHECK(cal.state() == State::Done);
    check_offset(cal, {});
}

TEST_CASE("accel calibration finds each axis's offset, and 1 g up is not one of them",
          "[accel_calibration]") {
    const fc::Vec3 offset{.x = 0.028F, .y = -0.046F, .z = 0.012F};
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with(offset), kASecond + 1);
    CHECK(cal.state() == State::Done);
    check_offset(cal, offset);
}

TEST_CASE("accel calibration takes its second, whatever the step", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    SECTION("8000 steps of an eighth of a millisecond") {
        feed(cal, level_with({}), kASecond - 80);
        CHECK(cal.state() == State::Measuring);
        feed(cal, level_with({}), 160);
        CHECK(cal.state() == State::Done);
    }
    SECTION("1000 steps of a millisecond") {
        feed(cal, level_with({}), 990, 0.001F);
        CHECK(cal.state() == State::Measuring);
        feed(cal, level_with({}), 20, 0.001F);
        CHECK(cal.state() == State::Done);
    }
}

TEST_CASE("accel calibration averages the noise out", "[accel_calibration]") {
    const fc::Vec3 offset{.x = 0.02F, .y = 0.01F, .z = -0.015F};
    fc::AccelCalibrator cal;
    cal.start();
    // A hundredth of a g one way and then the other, on every axis.
    for (int i = 0; i <= kASecond + 1; ++i) {
        const float noise = (i % 2 == 0) ? 0.01F : -0.01F;
        cal.add(level_with({.x = offset.x + noise, .y = offset.y - noise, .z = offset.z + noise}),
                {}, kDt);
    }
    REQUIRE(cal.state() == State::Done);
    check_offset(cal, offset, 1e-4);
}

TEST_CASE("accel calibration is refused if the quad turns", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with({}), kASecond / 2);
    SECTION("just inside what counts as still: it goes on") {
        cal.add(level_with({}), {.y = 4.9F}, kDt);
        CHECK(cal.state() == State::Measuring);
    }
    SECTION("past it, on any axis, either way") {
        const fc::Vec3 gyro =
            GENERATE(fc::Vec3{.x = 5.1F}, fc::Vec3{.y = -5.1F}, fc::Vec3{.z = 30.0F});
        cal.add(level_with({}), gyro, kDt);
        CHECK(cal.state() == State::Moved);
        // And it stays refused: readings after that don't finish it.
        feed(cal, level_with({}), 2 * kASecond);
        CHECK(cal.state() == State::Moved);
        check_offset(cal, {});
    }
}

TEST_CASE("accel calibration is refused if the quad is knocked", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with({.x = 0.02F}), kASecond / 2);
    SECTION("a reading just inside a knock: it goes on") {
        cal.add(level_with({.x = 0.02F + 0.09F}), {}, kDt);
        CHECK(cal.state() == State::Measuring);
    }
    SECTION("a reading further than that from the average so far") {
        cal.add(level_with({.x = 0.02F, .z = -0.11F}), {}, kDt);
        CHECK(cal.state() == State::Moved);
    }
}

TEST_CASE("accel calibration is refused if the quad wasn't level", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    SECTION("tilted 10 degrees: inside the limit") {
        const float tilt = fc::deg_to_rad(10.0F);
        feed(cal, {.x = std::sin(tilt), .y = 0.0F, .z = -std::cos(tilt)}, kASecond + 1);
        CHECK(cal.state() == State::Done);
    }
    SECTION("tilted 13 degrees") {
        const float tilt = fc::deg_to_rad(13.0F);
        feed(cal, {.x = 0.0F, .y = std::sin(tilt), .z = -std::cos(tilt)}, kASecond + 1);
        CHECK(cal.state() == State::NotLevel);
        check_offset(cal, {});
    }
    SECTION("upside down") {
        feed(cal, {.x = 0.0F, .y = 0.0F, .z = 1.0F}, kASecond + 1);
        CHECK(cal.state() == State::NotLevel);
    }
    SECTION("an accelerometer that reads a quarter too much") {
        feed(cal, {.x = 0.0F, .y = 0.0F, .z = -1.25F}, kASecond + 1);
        CHECK(cal.state() == State::NotLevel);
    }
}

TEST_CASE("accel calibration is abandoned by a reading that isn't a number",
          "[accel_calibration]") {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with({}), 100);
    SECTION("in the accelerometer") {
        cal.add({.x = 0.0F, .y = nan, .z = -1.0F}, {}, kDt);
    }
    SECTION("in the gyro") {
        cal.add(level_with({}), {.x = std::numeric_limits<float>::infinity()}, kDt);
    }
    SECTION("in the step") {
        cal.add(level_with({}), {}, nan);
    }
    CHECK(cal.state() == State::Idle);
    feed(cal, level_with({}), 2 * kASecond);
    CHECK(cal.state() == State::Idle);
}

TEST_CASE("accel calibration can be abandoned, and started again", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    feed(cal, level_with({.x = 0.1F}), kASecond / 2);
    cal.abandon();
    CHECK(cal.state() == State::Idle);

    // The half second before it counts for nothing: neither its time nor its readings.
    cal.start();
    feed(cal, level_with({.x = 0.03F}), kASecond - 80);
    CHECK(cal.state() == State::Measuring);
    feed(cal, level_with({.x = 0.03F}), 160);
    REQUIRE(cal.state() == State::Done);
    check_offset(cal, {.x = 0.03F});

    SECTION("abandoning a finished measurement keeps it") {
        cal.abandon();
        CHECK(cal.state() == State::Done);
        check_offset(cal, {.x = 0.03F});
    }
    SECTION("starting again drops it") {
        cal.start();
        CHECK(cal.state() == State::Measuring);
        check_offset(cal, {});
    }
}

TEST_CASE("accel calibration started after a refusal measures afresh", "[accel_calibration]") {
    fc::AccelCalibrator cal;
    cal.start();
    cal.add(level_with({}), {.x = 50.0F}, kDt);
    REQUIRE(cal.state() == State::Moved);
    cal.start();
    feed(cal, level_with({.y = 0.05F}), kASecond + 1);
    CHECK(cal.state() == State::Done);
    check_offset(cal, {.y = 0.05F});
}
