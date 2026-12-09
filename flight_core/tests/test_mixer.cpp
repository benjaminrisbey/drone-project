#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/mixer.hpp>
#include <fc/quad_layout.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>

using Catch::Matchers::WithinAbs;

// Roadmap A1.5. Motor order is Betaflight's: index 0 = motor 1 rear right, 1 = motor 2 front
// right, 2 = motor 3 rear left, 3 = motor 4 front left; motors 1 and 4 spin clockwise. Expected
// outputs are worked out by hand from the rules in mixer.hpp.

namespace {

constexpr std::size_t kRearRight = 0;
constexpr std::size_t kFrontRight = 1;
constexpr std::size_t kRearLeft = 2;
constexpr std::size_t kFrontLeft = 3;

void check_motors(const fc::MotorOutputs& out, double m1, double m2, double m3, double m4) {
    CHECK_THAT(out.m[kRearRight], WithinAbs(m1, 1e-6));
    CHECK_THAT(out.m[kFrontRight], WithinAbs(m2, 1e-6));
    CHECK_THAT(out.m[kRearLeft], WithinAbs(m3, 1e-6));
    CHECK_THAT(out.m[kFrontLeft], WithinAbs(m4, 1e-6));
}

float spread(const fc::MotorOutputs& out) {
    const auto [low, high] = std::ranges::minmax_element(out.m);
    return *high - *low;
}

// How much the outputs roll, pitch and yaw the quad: half the difference between the pairs.
float roll_of(const fc::MotorOutputs& o) {
    return ((o.m[kRearLeft] + o.m[kFrontLeft]) - (o.m[kRearRight] + o.m[kFrontRight])) / 4.0F;
}
float pitch_of(const fc::MotorOutputs& o) {
    return ((o.m[kFrontRight] + o.m[kFrontLeft]) - (o.m[kRearRight] + o.m[kRearLeft])) / 4.0F;
}
float yaw_of(const fc::MotorOutputs& o) {
    return ((o.m[kFrontRight] + o.m[kRearLeft]) - (o.m[kRearRight] + o.m[kFrontLeft])) / 4.0F;
}

} // namespace

// ---------------------------------------------------------------------------
// mixer_row: each motor's row, from the layout table
// ---------------------------------------------------------------------------

TEST_CASE("mixer rows match the wiki's table for roll and yaw", "[mixer]") {
    // The wiki's mixer table: roll -1 -1 +1 +1, yaw -1 +1 +1 -1, for motors 1 to 4.
    const std::array<float, 4> roll{-1.0F, -1.0F, 1.0F, 1.0F};
    const std::array<float, 4> yaw{-1.0F, 1.0F, 1.0F, -1.0F};
    for (std::size_t i = 0; i < 4; ++i) {
        CAPTURE(i);
        CHECK(fc::mixer_row(fc::kQuadX[i]).roll == roll[i]);
        CHECK(fc::mixer_row(fc::kQuadX[i]).yaw == yaw[i]);
    }
}

TEST_CASE("mixer pitch rows lift the front motors for nose up, unlike Betaflight's column",
          "[mixer]") {
    // Betaflight has pitch + nose down: +1 -1 +1 -1. Here, as in the wiki's table, + is nose up.
    const std::array<float, 4> pitch{-1.0F, 1.0F, -1.0F, 1.0F};
    for (std::size_t i = 0; i < 4; ++i) {
        CAPTURE(i);
        CHECK(fc::mixer_row(fc::kQuadX[i]).pitch == pitch[i]);
    }
}

TEST_CASE("mixer rows can be worked out at compile time", "[mixer]") {
    STATIC_REQUIRE(fc::mixer_row(fc::kQuadX[3]).roll == 1.0F);
}

// ---------------------------------------------------------------------------
// One axis at a time, with room to spare
// ---------------------------------------------------------------------------

TEST_CASE("mixer passes throttle alone to all four motors", "[mixer]") {
    const float t = GENERATE(0.0F, 0.1F, 0.35F, 0.8F, 1.0F);
    const fc::MotorOutputs out = fc::mix({.throttle = t});
    const auto expected = static_cast<double>(t);
    check_motors(out, expected, expected, expected, expected);
}

TEST_CASE("mixer roll right speeds up the left motors and slows the right ones", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.5F, .roll = 0.2F}), 0.3, 0.3, 0.7, 0.7);
}

TEST_CASE("mixer roll left speeds up the right motors", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.5F, .roll = -0.2F}), 0.7, 0.7, 0.3, 0.3);
}

TEST_CASE("mixer pitch up speeds up the front motors and slows the rear ones", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.5F, .pitch = 0.1F}), 0.4, 0.6, 0.4, 0.6);
}

TEST_CASE("mixer yaw right speeds up the anticlockwise props, motors 2 and 3", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.5F, .yaw = 0.15F}), 0.35, 0.65, 0.65, 0.35);
}

TEST_CASE("mixer adds the axes motor by motor", "[mixer]") {
    // Motor 1 (rear right) has row roll -1, pitch -1, yaw -1; motor 4 (front left) +1, +1, -1.
    const fc::MotorOutputs out =
        fc::mix({.throttle = 0.5F, .roll = 0.1F, .pitch = 0.05F, .yaw = 0.02F});
    CHECK_THAT(out.m[kRearRight], WithinAbs(0.5 - 0.1 - 0.05 - 0.02, 1e-6));
    CHECK_THAT(out.m[kFrontLeft], WithinAbs(0.5 + 0.1 + 0.05 - 0.02, 1e-6));
}

TEST_CASE("mixer keeps the average motor at the throttle when nothing saturates", "[mixer]") {
    const fc::MotorOutputs out =
        fc::mix({.throttle = 0.5F, .roll = 0.1F, .pitch = -0.05F, .yaw = 0.08F});
    const float mean = (out.m[0] + out.m[1] + out.m[2] + out.m[3]) / 4.0F;
    CHECK_THAT(mean, WithinAbs(0.5, 1e-6));
}

// ---------------------------------------------------------------------------
// Saturation: attitude beats throttle, roll and pitch beat yaw
// ---------------------------------------------------------------------------

TEST_CASE("mixer lowers the throttle near the top to keep the whole roll", "[mixer]") {
    // 0.95 +- 0.2 would need 1.15 on the left: throttle drops to 0.8 instead.
    check_motors(fc::mix({.throttle = 0.95F, .roll = 0.2F}), 0.6, 0.6, 1.0, 1.0);
}

TEST_CASE("mixer raises the throttle near the bottom to keep the whole roll", "[mixer]") {
    // 0.05 - 0.2 would need -0.15 on the right: throttle rises to 0.2 instead.
    check_motors(fc::mix({.throttle = 0.05F, .roll = 0.2F}), 0.0, 0.0, 0.4, 0.4);
}

TEST_CASE("mixer at zero throttle still lifts one side for a roll demand (air mode)", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.0F, .roll = 0.3F}), 0.0, 0.0, 0.6, 0.6);
}

TEST_CASE("mixer gives a roll too big for the motors the whole range, 0 to 1", "[mixer]") {
    // Roll 1 alone wants the left and right motors 2 apart: everything is halved.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 1.0F});
    check_motors(out, 0.0, 0.0, 1.0, 1.0);
    CHECK_THAT(spread(out), WithinAbs(1.0, 1e-6));
}

TEST_CASE("mixer shrinks roll and pitch together when they alone overflow", "[mixer]") {
    // Roll 0.6 and pitch 0.2 give differences -0.8, -0.4, +0.4, +0.8: a spread of 1.6, so all
    // shrink by 1.6, to -0.5, -0.25, +0.25, +0.5. Clipping instead would give 0, 0.4, 1, 1: 4 parts
    // of roll to 1 of pitch instead of 3 to 1.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 0.6F, .pitch = 0.2F});
    check_motors(out, 0.0, 0.25, 0.75, 1.0);
    CHECK_THAT(roll_of(out), WithinAbs(0.6 / 1.6, 1e-6));
    CHECK_THAT(pitch_of(out), WithinAbs(0.2 / 1.6, 1e-6));
}

TEST_CASE("mixer shrinking keeps the ratio of roll to pitch", "[mixer]") {
    // Roll 0.8, pitch 0.4: differences -1.2, -0.4, +0.4, +1.2, a spread of 2.4, so both shrink by
    // 2.4, to 1/3 and 1/6, and the motors span 0 to 1 in thirds.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 0.8F, .pitch = 0.4F});
    check_motors(out, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0);
    CHECK_THAT(roll_of(out), WithinAbs(0.8 / 2.4, 1e-6));
    CHECK_THAT(pitch_of(out), WithinAbs(0.4 / 2.4, 1e-6));
}

TEST_CASE("mixer gives yaw only the room pitch leaves", "[mixer]") {
    // Pitch 0.4 spreads the motors 0.8. Yaw 0.2 would widen the gap between motor 2 (front right,
    // already high) and motor 1 (rear right, already low) to 1.2, so yaw is cut to 0.1.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .pitch = 0.4F, .yaw = 0.2F});
    check_motors(out, 0.0, 1.0, 0.2, 0.8);
    CHECK_THAT(pitch_of(out), WithinAbs(0.4, 1e-6)); // all of the pitch
    CHECK_THAT(yaw_of(out), WithinAbs(0.1, 1e-6));   // half of the yaw
}

TEST_CASE("mixer gives yaw only the room roll and pitch leave", "[mixer]") {
    // Roll 0.4 spreads the motors 0.8. Yaw 0.2 would widen the gap between motor 3 (rear left,
    // already high) and motor 1 (rear right, already low) to 1.2, so yaw is cut to 0.1.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 0.4F, .yaw = 0.2F});
    check_motors(out, 0.0, 0.2, 1.0, 0.8);
    CHECK_THAT(roll_of(out), WithinAbs(0.4, 1e-6)); // all of the roll
    CHECK_THAT(yaw_of(out), WithinAbs(0.1, 1e-6));  // half of the yaw
}

TEST_CASE("mixer cuts a negative yaw the same way", "[mixer]") {
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 0.4F, .yaw = -0.2F});
    CHECK_THAT(roll_of(out), WithinAbs(0.4, 1e-6));
    CHECK_THAT(yaw_of(out), WithinAbs(-0.1, 1e-6));
}

TEST_CASE("mixer keeps the whole yaw when it doesn't widen the spread", "[mixer]") {
    // Diagonal roll and pitch push motor 4 high and motor 1 low; both spin clockwise, so yaw right
    // lowers both and widens nothing. A simpler "yaw gets (1 - spread) / 2" rule would give 0 here.
    const fc::MotorOutputs out =
        fc::mix({.throttle = 0.5F, .roll = 0.25F, .pitch = 0.25F, .yaw = 0.1F});
    check_motors(out, 0.0, 0.7, 0.7, 1.0);
    CHECK_THAT(yaw_of(out), WithinAbs(0.1, 1e-6));
    CHECK_THAT(roll_of(out), WithinAbs(0.25, 1e-6));
    CHECK_THAT(pitch_of(out), WithinAbs(0.25, 1e-6));
}

TEST_CASE("mixer clamps a throttle outside 0 to 1", "[mixer]") {
    check_motors(fc::mix({.throttle = 1.4F}), 1.0, 1.0, 1.0, 1.0);
    check_motors(fc::mix({.throttle = -0.4F}), 0.0, 0.0, 0.0, 0.0);
}

// Catch2's checks count as branches for clang-tidy's complexity measure: this test is a sweep.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("mixer outputs stay within 0 to 1 and keep the demanded directions, whatever the input",
          "[mixer]") {
    const float throttle = GENERATE(-0.5F, 0.0F, 0.3F, 0.6F, 1.0F, 1.5F);
    const float roll = GENERATE(-3.0F, -0.4F, 0.0F, 0.7F, 2.0F);
    const float pitch = GENERATE(-1.0F, 0.0F, 0.9F);
    const float yaw = GENERATE(-2.0F, 0.0F, 0.5F);
    CAPTURE(throttle, roll, pitch, yaw);
    const fc::MotorOutputs out =
        fc::mix({.throttle = throttle, .roll = roll, .pitch = pitch, .yaw = yaw});
    for (const float m : out.m) {
        CHECK(m >= 0.0F);
        CHECK(m <= 1.0F);
    }
    // Yaw never costs roll or pitch: they come out as they would with no yaw demand.
    const fc::MotorOutputs no_yaw = fc::mix({.throttle = throttle, .roll = roll, .pitch = pitch});
    CHECK_THAT(roll_of(out), WithinAbs(static_cast<double>(roll_of(no_yaw)), 1e-5));
    CHECK_THAT(pitch_of(out), WithinAbs(static_cast<double>(pitch_of(no_yaw)), 1e-5));
    // Roll and pitch are never reversed, only shrunk.
    CHECK(roll_of(out) * roll >= 0.0F);
    CHECK(pitch_of(out) * pitch >= 0.0F);
    CHECK(yaw_of(out) * yaw >= 0.0F);
}

// ---------------------------------------------------------------------------
// The idle: no motor goes below it
// ---------------------------------------------------------------------------

TEST_CASE("mixer holds every motor at the idle while the throttle is below it", "[mixer]") {
    check_motors(fc::mix({.throttle = 0.0F, .idle = 0.05F}), 0.05, 0.05, 0.05, 0.05);
    check_motors(fc::mix({.throttle = 0.03F, .idle = 0.05F}), 0.05, 0.05, 0.05, 0.05);
}

TEST_CASE("mixer with an idle changes nothing while every motor is above it", "[mixer]") {
    const fc::MixerInput in{.throttle = 0.5F, .roll = 0.1F, .pitch = -0.05F, .yaw = 0.08F};
    fc::MixerInput with_idle = in;
    with_idle.idle = 0.05F;
    CHECK(fc::mix(with_idle).m == fc::mix(in).m);
}

TEST_CASE("mixer at zero throttle lifts one side for a roll from the idle, not from 0", "[mixer]") {
    // Roll 0.3 wants the sides 0.6 apart: the right motors sit at the idle, the left above it.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.0F, .roll = 0.3F, .idle = 0.05F});
    check_motors(out, 0.05, 0.05, 0.65, 0.65);
    CHECK_THAT(roll_of(out), WithinAbs(0.3, 1e-6)); // all of the roll
}

TEST_CASE("mixer with an idle shrinks roll and pitch to fit the range above it", "[mixer]") {
    // Roll 1 alone wants the sides 2 apart. With an idle of 0.2 the range is 0.8: everything
    // shrinks to fit it.
    const fc::MotorOutputs out = fc::mix({.throttle = 0.5F, .roll = 1.0F, .idle = 0.2F});
    check_motors(out, 0.2, 0.2, 1.0, 1.0);
    CHECK_THAT(spread(out), WithinAbs(0.8, 1e-6));
}

TEST_CASE("mixer outputs stay within the idle and 1, whatever the input", "[mixer]") {
    const float idle = GENERATE(0.055F, 0.2F);
    const float throttle = GENERATE(-0.5F, 0.0F, 0.03F, 0.6F, 1.5F);
    const float roll = GENERATE(-3.0F, 0.0F, 0.7F);
    const float yaw = GENERATE(-2.0F, 0.0F, 0.5F);
    CAPTURE(idle, throttle, roll, yaw);
    const fc::MotorOutputs out =
        fc::mix({.throttle = throttle, .roll = roll, .pitch = 0.4F, .yaw = yaw, .idle = idle});
    for (const float m : out.m) {
        CHECK(m >= idle);
        CHECK(m <= 1.0F);
    }
    CHECK(roll_of(out) * roll >= 0.0F);
    CHECK(pitch_of(out) >= 0.0F);
    CHECK(yaw_of(out) * yaw >= 0.0F);
}

TEST_CASE("mixer counts an idle that isn't a number, or is below 0, as none", "[mixer]") {
    const float idle = GENERATE(std::numeric_limits<float>::quiet_NaN(), -0.1F);
    check_motors(fc::mix({.throttle = 0.0F, .roll = 0.3F, .idle = idle}), 0.0, 0.0, 0.6, 0.6);
}
