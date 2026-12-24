#include <proto/crc.hpp>
#include <proto/crsf.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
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

// The receiver's end of the wire: it sends bytes back to back, one every 24 us at 420 000 baud,
// and can fall quiet between them.
struct Wire {
    static constexpr std::uint32_t kByteUs = 24;

    proto::CrsfParser parser;
    std::uint32_t now_us{};

    // Returns how many good frames the bytes completed.
    int send(const std::vector<std::uint8_t>& bytes) {
        int frames = 0;
        for (const auto byte : bytes) {
            frames += parser.push(byte, now_us) ? 1 : 0;
            now_us += kByteUs;
        }
        return frames;
    }

    void pause(std::uint32_t us) {
        now_us += us;
    }
};

// The quiet time between two channels frames at 500 Hz: 2 ms, less the 26 bytes of the first.
constexpr std::uint32_t kBetweenFramesUs = 2000 - (26 * Wire::kByteUs);

std::vector<std::uint8_t> part(const std::vector<std::uint8_t>& bytes, std::size_t from,
                               std::size_t to) {
    return {bytes.begin() + static_cast<std::ptrdiff_t>(from),
            bytes.begin() + static_cast<std::ptrdiff_t>(to)};
}

std::array<std::uint16_t, 16> channels_of(const proto::CrsfParser& parser) {
    std::array<std::uint16_t, 16> out{};
    REQUIRE(proto::crsf_unpack_channels(parser.frame().payload, out));
    return out;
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

TEST_CASE("Frames written out byte by byte read as the channels they were worked out from") {
    // Neither is packed by pack_channels above. Both were worked out apart from this code, from
    // the format alone (16 channels of 11 bits, channel 1 first, each one's lowest bit first;
    // then CRC-8/DVB-S2 of the type and the payload), so that a mistake the packer and the
    // parser shared would show here. The first is every channel at its centre.
    const std::vector<std::uint8_t> centred{0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07,
                                            0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xE0, 0x03, 0x1F, 0xF8,
                                            0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD};
    Wire wire;
    REQUIRE(wire.send(centred) == 1);
    std::array<std::uint16_t, 16> all_centred{};
    all_centred.fill(992);
    CHECK(channels_of(wire.parser) == all_centred);

    // In the second no two channels are alike, so two that had changed places would show.
    const std::vector<std::uint8_t> mixed{0xC8, 0x18, 0x16, 0xAC, 0x00, 0xDF, 0xC4, 0xE9, 0xF3,
                                          0x0B, 0x80, 0x97, 0x0F, 0x7D, 0xAD, 0x90, 0x38, 0x00,
                                          0xFE, 0x0F, 0xC0, 0x00, 0x54, 0x55, 0x55, 0x5B};
    wire.pause(kBetweenFramesUs);
    REQUIRE(wire.send(mixed) == 1);
    CHECK(channels_of(wire.parser) == std::array<std::uint16_t, 16>{172, 992, 1811, 500, 191, 1792,
                                                                    997, 1000, 173, 1810, 0, 2047,
                                                                    1024, 1, 1365, 682});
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
    Wire wire;
    REQUIRE(wire.send(frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels))) == 1);
    CHECK(wire.parser.frame().type == proto::kCrsfTypeRcChannels);
    CHECK(channels_of(wire.parser) == kChannels);
}

TEST_CASE("The parser skips junk between frames") {
    Wire wire;
    std::vector<std::uint8_t> stream{0x00, 0x55, 0xC8, 0x00, 0xC8, 0xFF};
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    stream.insert(stream.end(), good.begin(), good.end());
    stream.push_back(0x12);
    stream.insert(stream.end(), good.begin(), good.end());
    CHECK(wire.send(stream) == 2);
}

TEST_CASE("The parser drops a frame with a bad CRC and counts it") {
    Wire wire;
    auto bad = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    bad[5] ^= 0x10U;
    CHECK(wire.send(bad) == 0);
    CHECK(wire.parser.crc_errors() == 1);
    wire.pause(kBetweenFramesUs);
    CHECK(wire.send(frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels))) == 1);
}

TEST_CASE("A frame split across two reads still arrives") {
    Wire wire;
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    CHECK(wire.send(part(good, 0, 7)) == 0);
    CHECK(wire.send(part(good, 7, good.size())) == 1);
}

TEST_CASE("A frame that lost a byte is dropped, not finished with the next frame's first byte") {
    // Sticks near hover, ARM and MODE on. Lose the first channels byte, and the frame is one byte
    // short. Its CRC byte moves into the payload, and the next frame's address, 0xC8, takes its
    // place as the CRC. For this frame that passes, one time in 256, and a parser that only counts
    // bytes would read full roll, full throttle and ARM off.
    const std::array<std::uint16_t, 16> sent{335, 992, 700, 992, 1811, 1811, 992, 992,
                                             992, 992, 992, 992, 992,  992,  992, 992};
    const auto whole = frame(proto::kCrsfTypeRcChannels, pack_channels(sent));
    auto cut = whole;
    cut.erase(cut.begin() + 3);
    const std::vector<std::uint8_t> checked = part(cut, 2, cut.size());
    REQUIRE(proto::crc8_dvb_s2(checked) == proto::kCrsfAddressFlightController);

    Wire wire;
    const auto next = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    CHECK(wire.send(cut) == 0);
    wire.pause(kBetweenFramesUs);
    CHECK(wire.send(next) == 1); // the next frame, whole
    CHECK(channels_of(wire.parser) == kChannels);
    CHECK(wire.parser.crc_errors() == 0);
}

TEST_CASE("A frame whose bytes pause for longer than kCrsfMaxPauseUs is dropped") {
    Wire wire;
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    CHECK(wire.send(part(good, 0, 10)) == 0);
    wire.pause(proto::kCrsfMaxPauseUs + 1 - Wire::kByteUs); // 1 us more than allowed
    CHECK(wire.send(part(good, 10, good.size())) == 0);
    wire.pause(kBetweenFramesUs);
    CHECK(wire.send(good) == 1); // the next one is read
}

TEST_CASE("A frame whose bytes pause for kCrsfMaxPauseUs or less still arrives") {
    // The receiver's own pauses inside a frame, if it has any, are far shorter than the limit.
    Wire wire;
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    CHECK(wire.send(part(good, 0, 10)) == 0);
    wire.pause(proto::kCrsfMaxPauseUs - Wire::kByteUs); // exactly the most allowed
    CHECK(wire.send(part(good, 10, good.size())) == 1);
}

TEST_CASE("A frame still arrives across the microsecond count's wrap") {
    Wire wire;
    wire.now_us = 0xFFFF'FF00U; // the count wraps in the middle of the frame
    CHECK(wire.send(frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels))) == 1);
    CHECK(channels_of(wire.parser) == kChannels);
}

TEST_CASE("Link statistics are read from the active antenna") {
    const std::vector<std::uint8_t> payload{70, 55, 100, 9, 1, 4, 0, 30, 90, 8};
    Wire wire;
    REQUIRE(wire.send(frame(proto::kCrsfTypeLinkStatistics, payload)) == 1);
    proto::CrsfLinkStats stats{};
    REQUIRE(proto::crsf_unpack_link_stats(wire.parser.frame().payload, stats));
    CHECK(stats.uplink_rssi_dbm_neg == 55); // antenna 2 is the active one
    CHECK(stats.uplink_quality == 100);
    CHECK(stats.uplink_snr_db == 9);
    CHECK(stats.rf_mode == 4);
}

TEST_CASE("A battery frame is packed as Betaflight sends it, and parses as a frame") {
    // 25.2 V, 12.3 A, mAh and 87 %: each number big-endian, and of the mAh only the low 3 bytes.
    const proto::CrsfBattery battery{
        .decivolts = 252, .deciamps = 123, .mah_drawn = 0xAB012345U, .remaining_percent = 87};
    std::array<std::uint8_t, proto::kCrsfBatteryFrameSize> out{};
    REQUIRE(proto::crsf_pack_battery(battery, out) == 12);
    const std::vector<std::uint8_t> payload{0x00, 0xFC, 0x00, 0x7B, 0x01, 0x23, 0x45, 87};
    const std::vector<std::uint8_t> packed(out.begin(), out.end());
    CHECK(packed == frame(proto::kCrsfTypeBatterySensor, payload));

    Wire wire;
    REQUIRE(wire.send(packed) == 1);
    CHECK(wire.parser.frame().type == proto::kCrsfTypeBatterySensor);
}

TEST_CASE("A battery frame isn't written into too little room") {
    std::array<std::uint8_t, proto::kCrsfBatteryFrameSize - 1> out{};
    CHECK(proto::crsf_pack_battery({.decivolts = 252}, out) == 0);
    CHECK(out == std::array<std::uint8_t, proto::kCrsfBatteryFrameSize - 1>{});
}
