#include <proto/crc.hpp>
#include <proto/crsf.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace {

// Packs 16 channels the way the receiver does: 11 bits each, least significant bit first.
std::vector<std::uint8_t> pack_channels(const std::array<std::uint16_t, 16>& channels) {
    std::vector<std::uint8_t> payload(22, 0);
    std::size_t bit = 0;
    for (const auto value : channels) {
        for (unsigned b = 0; b < 11; ++b, ++bit) {
            if (((value >> b) & 1U) != 0) {
                payload[bit / 8] = static_cast<std::uint8_t>(payload[bit / 8] | (1U << (bit % 8)));
            }
        }
    }
    return payload;
}

std::vector<std::uint8_t> frame(std::uint8_t type, const std::vector<std::uint8_t>& payload) {
    std::vector<std::uint8_t> out{proto::kCrsfAddressFlightController,
                                  static_cast<std::uint8_t>(payload.size() + 2), type};
    out.insert(out.end(), payload.begin(), payload.end());
    out.push_back(proto::crc8_dvb_s2(std::span{out}.subspan(2)));
    return out;
}

int feed(proto::CrsfParser& parser, const std::vector<std::uint8_t>& bytes) {
    int frames = 0;
    for (const auto byte : bytes) {
        frames += parser.push(byte) ? 1 : 0;
    }
    return frames;
}

constexpr std::array<std::uint16_t, 16> kChannels{172, 992, 1811, 500,  992, 992, 172, 1811,
                                                  1,   2,   2047, 1024, 992, 992, 992, 992};

} // namespace

TEST_CASE("CRSF channels unpack to what was packed") {
    const auto payload = pack_channels(kChannels);
    std::array<std::uint16_t, 16> out{};
    REQUIRE(proto::crsf_unpack_channels(payload, out));
    CHECK(out == kChannels);
}

TEST_CASE("A short channels payload is refused") {
    std::array<std::uint16_t, 16> out{};
    const std::vector<std::uint8_t> short_payload(21, 0);
    CHECK_FALSE(proto::crsf_unpack_channels(short_payload, out));
}

TEST_CASE("CRSF values map to microseconds, within 1 us of what Betaflight shows") {
    CHECK(proto::crsf_to_us(172) == 988);
    CHECK(proto::crsf_to_us(992) == 1500);
    CHECK(proto::crsf_to_us(1811) == 2011); // Betaflight shows 2012
}

TEST_CASE("The parser finds an RC channels frame") {
    proto::CrsfParser parser;
    REQUIRE(feed(parser, frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels))) == 1);
    CHECK(parser.frame().type == proto::kCrsfTypeRcChannels);
    std::array<std::uint16_t, 16> out{};
    REQUIRE(proto::crsf_unpack_channels(parser.frame().payload, out));
    CHECK(out == kChannels);
}

TEST_CASE("The parser skips junk between frames") {
    proto::CrsfParser parser;
    std::vector<std::uint8_t> stream{0x00, 0x55, 0xC8, 0x00, 0xC8, 0xFF};
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    stream.insert(stream.end(), good.begin(), good.end());
    stream.push_back(0x12);
    stream.insert(stream.end(), good.begin(), good.end());
    CHECK(feed(parser, stream) == 2);
}

TEST_CASE("The parser drops a frame with a bad CRC and counts it") {
    proto::CrsfParser parser;
    auto bad = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    bad[5] ^= 0x10U;
    CHECK(feed(parser, bad) == 0);
    CHECK(parser.crc_errors() == 1);
    CHECK(feed(parser, frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels))) == 1);
}

TEST_CASE("A frame split across two reads still arrives") {
    proto::CrsfParser parser;
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    const std::vector<std::uint8_t> first(good.begin(), good.begin() + 7);
    const std::vector<std::uint8_t> second(good.begin() + 7, good.end());
    CHECK(feed(parser, first) == 0);
    CHECK(feed(parser, second) == 1);
}

TEST_CASE("Link statistics are read from the better antenna") {
    const std::vector<std::uint8_t> payload{70, 55, 100, 9, 1, 4, 0, 30, 90, 8};
    proto::CrsfParser parser;
    REQUIRE(feed(parser, frame(proto::kCrsfTypeLinkStatistics, payload)) == 1);
    proto::CrsfLinkStats stats{};
    REQUIRE(proto::crsf_unpack_link_stats(parser.frame().payload, stats));
    CHECK(stats.uplink_rssi_dbm_neg == 55); // antenna 2 is the active one
    CHECK(stats.uplink_quality == 100);
    CHECK(stats.uplink_snr_db == 9);
    CHECK(stats.rf_mode == 4);
}
