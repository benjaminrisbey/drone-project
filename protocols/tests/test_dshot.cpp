#include <proto/dshot.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

TEST_CASE("DShot frames worked out by hand") {
    // 1046 with no telemetry: packet 0b100000101100 = 0x82C,
    // checksum 0x82C ^ 0x82 ^ 0x8 = 0x8A6 -> low nibble 6. Frame 0x82C6.
    CHECK(proto::dshot_frame(1046) == 0x82C6);
    // 0 (stop): everything 0.
    CHECK(proto::dshot_frame(0) == 0x0000);
    // 48 with telemetry: packet 0x61, checksum 0x61 ^ 0x6 = 0x67 -> 7. Frame 0x0617.
    CHECK(proto::dshot_frame(48, true) == 0x0617);
    // 2047: packet 0xFFE, checksum 0xFFE ^ 0xFF ^ 0xF = 0xF0E -> E. Frame 0xFFEE.
    CHECK(proto::dshot_frame(2047) == 0xFFEE);
}

TEST_CASE("The commands' frames, worked out by hand, with the telemetry bit set") {
    // Turn the reversed way, 8: 000 0000 1000, then the telemetry bit 1, is 0000 0001 0001.
    // Its three pieces are 0, 1 and 1, which XOR to 0.
    CHECK(proto::dshot_frame(proto::kDshotSpinReversed, true) == 0x0110);
    // Turn the normal way, 7: 000 0000 0111 1 is 0000 0000 1111. 0 ^ 0 ^ F = F.
    CHECK(proto::dshot_frame(proto::kDshotSpinNormal, true) == 0x00FF);
    // Save, 12: 000 0000 1100 1 is 0000 0001 1001. 0 ^ 1 ^ 9 = 8.
    CHECK(proto::dshot_frame(proto::kDshotSaveSettings, true) == 0x0198);
    // Every command is below the first throttle value.
    CHECK(proto::kDshotCommandMax < proto::kDshotThrottleMin);
    CHECK(proto::kDshotSaveSettings <= proto::kDshotCommandMax);
}

TEST_CASE("Values over 2047 are held at 2047") {
    CHECK(proto::dshot_frame(5000) == proto::dshot_frame(2047));
}

TEST_CASE("Motor commands map onto DShot's throttle range") {
    CHECK(proto::dshot_throttle(0.0F) == proto::kDshotStop);
    CHECK(proto::dshot_throttle(-0.5F) == proto::kDshotStop);
    CHECK(proto::dshot_throttle(std::numeric_limits<float>::quiet_NaN()) == proto::kDshotStop);
    CHECK(proto::dshot_throttle(1.0F) == 2047);
    CHECK(proto::dshot_throttle(7.0F) == 2047);
    CHECK(proto::dshot_throttle(0.5F) == 1048); // 48 + 999.5, rounded
    CHECK(proto::dshot_throttle(0.0001F) == 48);
}

TEST_CASE("DShot600 timing on a 100 MHz timer") {
    const auto t = proto::dshot_timing(100'000'000, 600);
    CHECK(t.period == 166);
    CHECK(t.one == 124);
    CHECK(t.zero == 62);
}

TEST_CASE("Pulses go most significant bit first, interleaved by the stride") {
    const proto::DshotTiming t{.period = 8, .one = 6, .zero = 3};
    std::array<std::uint32_t, 64> out{};
    // 1046's frame, 0x82C6, reads differently backwards, so a reversed order shows.
    REQUIRE(proto::dshot_pulses<std::uint32_t>(0x82C6, t, out, 4));
    std::array<std::uint32_t, 16> slots{};
    for (std::size_t bit = 0; bit < slots.size(); ++bit) {
        slots.at(bit) = out.at(bit * 4);
    }
    // 1000 0010 1100 0110
    CHECK(slots == std::array<std::uint32_t, 16>{6, 3, 3, 3, 3, 3, 6, 3, 6, 6, 3, 3, 3, 6, 6, 3});
    CHECK(out[1] == 0); // another motor's slot, untouched
}

TEST_CASE("Pulses fit a buffer just long enough, and refuse one entry less") {
    const proto::DshotTiming t{.period = 8, .one = 6, .zero = 3};
    std::array<std::uint16_t, 16> one_motor{};
    CHECK(proto::dshot_pulses<std::uint16_t>(0xFFFF, t, one_motor));
    CHECK_FALSE(proto::dshot_pulses<std::uint16_t>(0xFFFF, t, std::span{one_motor}.first(15)));
    // Four motors: a frame's 16 slots are 4 apart, at entries 0, 4, ... 60.
    std::array<std::uint16_t, 61> four_motors{};
    CHECK(proto::dshot_pulses<std::uint16_t>(0xFFFF, t, four_motors, 4));
    CHECK_FALSE(proto::dshot_pulses<std::uint16_t>(0xFFFF, t, std::span{four_motors}.first(60), 4));
}
