#include <proto/crc.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace {

std::span<const std::uint8_t> bytes_of(std::string_view text) {
    return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

} // namespace

TEST_CASE("CRC-8/DVB-S2 matches the catalogue's check value") {
    // The CRC catalogue's check value for CRC-8/DVB-S2 over "123456789".
    CHECK(proto::crc8_dvb_s2(bytes_of("123456789")) == 0xBC);
}

TEST_CASE("CRC-8/DVB-S2 of nothing is the starting value") {
    CHECK(proto::crc8_dvb_s2(std::span<const std::uint8_t>{}) == 0);
    CHECK(proto::crc8_dvb_s2(std::span<const std::uint8_t>{}, 0x5A) == 0x5A);
}

TEST_CASE("CRC-8/DVB-S2 can be worked out a piece at a time") {
    const std::array<std::uint8_t, 6> data{0x00, 0x00, 0x50, 0x00, 0x00, 0x42};
    const auto whole = proto::crc8_dvb_s2(data);
    const auto first = proto::crc8_dvb_s2(std::span{data}.first(3));
    CHECK(proto::crc8_dvb_s2(std::span{data}.last(3), first) == whole);
}

TEST_CASE("CRC-32 matches the catalogue's check value") {
    CHECK(proto::crc32(bytes_of("123456789")) == 0xCBF43926U);
}

TEST_CASE("CRC checks run at compile time") {
    static_assert(proto::crc8_dvb_s2(0, 0) == 0);
    constexpr std::array<std::uint8_t, 1> kOne{0x01};
    static_assert(proto::crc8_dvb_s2(std::span<const std::uint8_t>{kOne}) == 0xD5);
    SUCCEED();
}
