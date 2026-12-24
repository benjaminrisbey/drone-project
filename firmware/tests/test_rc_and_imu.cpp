#include <fw/imu_convert.hpp>
#include <fw/link_watchdog.hpp>
#include <fw/rc_mapping.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

using Catch::Matchers::WithinAbs;

namespace {

// The scales of the ranges the IMU drivers set: +-2000 deg/s and +-16 g.
constexpr float kGyroCountsPerDps = 16.4F;
constexpr float kAccelCountsPerG = 2048.0F;

} // namespace

TEST_CASE("Channel microseconds map onto -1 .. +1") {
    CHECK(fw::channel_to_unit(1000) == -1.0F);
    CHECK(fw::channel_to_unit(1500) == 0.0F);
    CHECK(fw::channel_to_unit(2000) == 1.0F);
    CHECK(fw::channel_to_unit(988) == -1.0F);
    CHECK(fw::channel_to_unit(2012) == 1.0F);
}

TEST_CASE("Sticks, throttle and switches come from AETR channels") {
    // Roll full right, pitch centred, throttle low, yaw full left, ARM on, mode down (angle).
    const std::array<std::uint16_t, 8> ch{2000, 1500, 1000, 1000, 2000, 1000, 1500, 1500};
    const auto rc = fw::rc_from_channels(ch, true);
    CHECK(rc.roll == 1.0F);
    CHECK(rc.pitch == 0.0F);
    CHECK(rc.yaw == -1.0F);
    CHECK(rc.throttle == 0.0F);
    CHECK(rc.arm_switch);
    CHECK(rc.mode == fc::Mode::Angle);
    CHECK_FALSE(rc.rth_switch);
    CHECK(rc.link_ok);
}

TEST_CASE("The mode switch's middle is acro, and its top adds RTH, as Betaflight is set up") {
    // Betaflight on our Lucid H7: `aux 1 1 1 900 1200`, angle mode on channel 6 from 900 to
    // 1200 us, and acro above.
    std::array<std::uint16_t, 6> ch{1500, 1500, 1500, 1500, 1000, 1500};
    auto rc = fw::rc_from_channels(ch, true);
    CHECK(rc.mode == fc::Mode::Acro);
    CHECK_FALSE(rc.rth_switch);
    CHECK_FALSE(rc.arm_switch);
    CHECK_THAT(rc.throttle, WithinAbs(0.5, 1e-6));
    ch[5] = 2000;
    rc = fw::rc_from_channels(ch, true);
    CHECK(rc.mode == fc::Mode::Acro);
    CHECK(rc.rth_switch);
    ch[5] = 1200;
    CHECK(fw::rc_from_channels(ch, true).mode == fc::Mode::Angle);
    ch[5] = 1225;
    CHECK(fw::rc_from_channels(ch, true).mode == fc::Mode::Acro);
}

TEST_CASE("Missing channels are safe: throttle low, ARM off, angle mode") {
    const auto rc = fw::rc_from_channels({}, false);
    CHECK(rc.throttle == 0.0F);
    CHECK_FALSE(rc.arm_switch);
    CHECK(rc.mode == fc::Mode::Angle);
    CHECK_FALSE(rc.link_ok);
}

TEST_CASE("The link watchdog times out after 250 ms, across the counter's wrap too") {
    fw::LinkWatchdog dog;
    CHECK_FALSE(dog.link_ok(0));
    dog.frame(0xFFFFFF00U);
    CHECK(dog.link_ok(0xFFFFFF00U + 249U));
    CHECK_FALSE(dog.link_ok(0xFFFFFF00U + 250U));
}

TEST_CASE("A chip flat and face up, at rest, reads (0, 0, -1) g in body axes") {
    fw::ImuRaw raw;
    raw.accel = {0, 0, 2048}; // +1 g on the chip's Z, which points up
    const auto s =
        fw::imu_sample(raw, kGyroCountsPerDps, kAccelCountsPerG, fw::kChipFlatXForward, 7);
    CHECK(s.accel_g.x == 0.0F);
    CHECK(s.accel_g.y == 0.0F);
    CHECK(s.accel_g.z == -1.0F);
    CHECK(s.t_us == 7);
}

TEST_CASE("Gyro counts become degrees a second in body axes") {
    fw::ImuRaw raw;
    raw.gyro = {164, 328, -164}; // chip X +10, Y +20, Z -10 deg/s
    const auto s =
        fw::imu_sample(raw, kGyroCountsPerDps, kAccelCountsPerG, fw::kChipFlatXForward, 0);
    CHECK_THAT(s.gyro_dps.x, WithinAbs(10.0, 1e-4));
    CHECK_THAT(s.gyro_dps.y, WithinAbs(-20.0, 1e-4));
    CHECK_THAT(s.gyro_dps.z, WithinAbs(10.0, 1e-4));
}

TEST_CASE("An axis map can swap axes") {
    const fw::AxisMap yaw90{.from = {fw::Axis::Y, fw::Axis::X, fw::Axis::Z}, .sign = {1, -1, 1}};
    const auto v = fw::to_body({1.0F, 2.0F, 3.0F}, yaw90);
    CHECK(v.x == 2.0F);
    CHECK(v.y == -1.0F);
    CHECK(v.z == 3.0F);
}

TEST_CASE("An axis map must turn the chip's axes, not mirror them") {
    CHECK(fw::is_rotation(fw::AxisMap{}));
    CHECK(fw::is_rotation(fw::kChipFlatXForward));
    CHECK(fw::is_rotation({.from = {fw::Axis::Y, fw::Axis::X, fw::Axis::Z}, .sign = {1, -1, 1}}));
    CHECK(fw::is_rotation({.from = {fw::Axis::X, fw::Axis::Y, fw::Axis::Z}, .sign = {-1, -1, 1}}));
    CHECK(fw::is_rotation({.from = {fw::Axis::Y, fw::Axis::Z, fw::Axis::X}, .sign = {1, 1, 1}}));
    CHECK(fw::is_rotation({.from = {fw::Axis::Z, fw::Axis::X, fw::Axis::Y}, .sign = {-1, 1, -1}}));

    CHECK_FALSE(fw::is_rotation(
        {.from = {fw::Axis::X, fw::Axis::Y, fw::Axis::Z}, .sign = {1, 1, -1}})); // one axis flipped
    CHECK_FALSE(fw::is_rotation(
        {.from = {fw::Axis::Y, fw::Axis::X, fw::Axis::Z}, .sign = {1, 1, 1}})); // two swapped
    CHECK_FALSE(fw::is_rotation(
        {.from = {fw::Axis::X, fw::Axis::X, fw::Axis::Z}, .sign = {1, 1, 1}})); // one used twice
    CHECK_FALSE(fw::is_rotation(
        {.from = {fw::Axis::X, fw::Axis::Y, fw::Axis::Z}, .sign = {1, 0, 1}})); // not a sign
    CHECK_FALSE(
        fw::is_rotation({.from = {fw::Axis::X, fw::Axis::Y, fw::Axis::Z}, .sign = {1, 2, 1}}));
}

TEST_CASE("Big-endian bytes make a signed 16-bit number") {
    CHECK(fw::be_i16(0x12, 0x34) == 0x1234);
    CHECK(fw::be_i16(0xFF, 0xFE) == -2);
}

TEST_CASE("Bytes that are all 0xFF or all 0x00 aren't a reading: the IMU's data line is loose") {
    // What the driver reads in one go: a temperature, three axes of accelerometer, three of gyro.
    std::array<std::uint8_t, 14> bytes{};
    bytes.fill(0xFF); // the pin pulled high: a gyro at -1 count, -0.06 deg/s, on every axis
    CHECK_FALSE(fw::imu_bytes_plausible(bytes));
    bytes.fill(0x00); // or held low
    CHECK_FALSE(fw::imu_bytes_plausible(bytes));
    CHECK_FALSE(fw::imu_bytes_plausible({})); // and nothing read is no reading
}

TEST_CASE("A reading passes, however still the quad lies") {
    // At rest, flat: 25 C (0 counts), 1 g on Z (0x0800 at 2048 counts a g), the gyro at 0.
    const std::array<std::uint8_t, 14> at_rest{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08,
                                               0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CHECK(fw::imu_bytes_plausible(at_rest));
    // One byte that differs is enough, wherever it is, among 0xFF or 0x00.
    for (std::size_t i = 0; i < at_rest.size(); ++i) {
        std::array<std::uint8_t, 14> bytes{};
        bytes.fill(0xFF);
        bytes[i] = 0xFE;
        CHECK(fw::imu_bytes_plausible(bytes));
        bytes.fill(0x00);
        bytes[i] = 0x01;
        CHECK(fw::imu_bytes_plausible(bytes));
    }
    // All alike, but neither 0xFF nor 0x00, isn't a stuck line.
    std::array<std::uint8_t, 14> alike{};
    alike.fill(0x55);
    CHECK(fw::imu_bytes_plausible(alike));
}
