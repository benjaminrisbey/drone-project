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
// And at 1000 Hz: 0.38 ms, shorter than kCrsfMaxPauseUs, so no pause tells the parser where a
// frame begins.
constexpr std::uint32_t kBetweenFrames1000HzUs = 1000 - (26 * Wire::kByteUs);
static_assert(kBetweenFrames1000HzUs < proto::kCrsfMaxPauseUs);

// How many of `count` channels frames, all `same`, are read at 1000 Hz by a parser that starts
// listening `from` bytes into the first.
int read_at_1000_hz(Wire& wire, const std::vector<std::uint8_t>& same, std::size_t from,
                    int count) {
    int frames = wire.send(
        std::vector<std::uint8_t>(same.begin() + static_cast<std::ptrdiff_t>(from), same.end()));
    for (int i = 1; i < count; ++i) {
        wire.pause(kBetweenFrames1000HzUs);
        frames += wire.send(same);
    }
    return frames;
}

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

TEST_CASE("A stray address byte right before a frame doesn't hide it") {
    // The frame's own address is where the stray one's length would be. It isn't a length, and
    // it is looked at again as an address.
    Wire wire;
    std::vector<std::uint8_t> stream{proto::kCrsfAddressFlightController};
    const auto good = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    stream.insert(stream.end(), good.begin(), good.end());
    CHECK(wire.send(stream) == 1);
    CHECK(channels_of(wire.parser) == kChannels);
    CHECK(wire.parser.crc_errors() == 0);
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

// Sticks held still at 1000 Hz, where every frame is the same and no pause sets them apart. With
// these sticks the frame has an address inside it, at its sixth byte, followed by a byte that
// can be a length. A parser that starts there, and gives up everything a bad CRC covered, begins
// at the same place in every frame after: it never read another.
constexpr std::array<std::uint16_t, 16> kAddressInside{992, 286, 1115, 564, 992,  992,  1811, 172,
                                                       992, 172, 172,  172, 1811, 1811, 992,  1811};

TEST_CASE("At 1000 Hz, a parser that began inside a frame is in step again by the next") {
    const auto same = frame(proto::kCrsfTypeRcChannels, pack_channels(kAddressInside));
    REQUIRE(same[5] == proto::kCrsfAddressFlightController);
    REQUIRE(same[6] == 0x16); // a length: 22 more bytes

    Wire wire;
    CHECK(read_at_1000_hz(wire, same, 5, 20) == 19); // all but the one it began inside
    CHECK(channels_of(wire.parser) == kAddressInside);
    CHECK(wire.parser.crc_errors() == 1);
}

TEST_CASE("At 1000 Hz, wherever in a frame the parser begins, no later frame is lost") {
    // Other sticks that held the parser out of step, each from the byte that did it; and every
    // other place to begin, in case one of those now does.
    const std::array<std::array<std::uint16_t, 16>, 5> sticks{{
        {1711, 273, 203, 1350, 992, 172, 992, 172, 172, 1811, 172, 1811, 992, 1811, 992, 1811},
        {1495, 282, 1215, 1692, 992, 1811, 1811, 1811, 1811, 1811, 1811, 1811, 172, 1811, 172, 172},
        {576, 1435, 411, 356, 1811, 172, 1811, 992, 1811, 1811, 992, 992, 992, 1811, 992, 992},
        {1601, 256, 199, 1376, 1811, 1811, 992, 992, 172, 992, 1811, 172, 172, 1811, 172, 1811},
        {602, 899, 649, 356, 1811, 172, 172, 172, 172, 172, 992, 172, 992, 992, 992, 992},
    }};
    for (const auto& held : sticks) {
        const auto same = frame(proto::kCrsfTypeRcChannels, pack_channels(held));
        for (std::size_t from = 1; from < same.size(); ++from) {
            CAPTURE(held[0], from);
            Wire wire;
            // The frame after the one it began in may go too, to a false start that runs into
            // it. Never one after that.
            CHECK(read_at_1000_hz(wire, same, from, 12) >= 10);
            CHECK(channels_of(wire.parser) == held);
        }
    }
}

TEST_CASE("At 1000 Hz, sticks picked at random never leave the parser out of step") {
    // Before, about one set in 1400 did (and 3 of these 400). A fixed seed: the same sets every
    // run.
    std::uint32_t state = 12345;
    const auto random = [&state](std::uint32_t below) {
        state = (state * 1664525U) + 1013904223U;
        return (state >> 8U) % below;
    };
    int lost = 0;
    for (int set = 0; set < 400; ++set) {
        std::array<std::uint16_t, 16> held{};
        for (std::size_t i = 0; i < held.size(); ++i) {
            // Sticks anywhere, switches at an end or the middle.
            const std::array<std::uint16_t, 3> ends{172, 992, 1811};
            held.at(i) =
                i < 4 ? static_cast<std::uint16_t>(172U + random(1640)) : ends.at(random(3));
        }
        const auto same = frame(proto::kCrsfTypeRcChannels, pack_channels(held));
        for (std::size_t from = 1; from < same.size(); ++from) {
            Wire wire;
            lost += read_at_1000_hz(wire, same, from, 8) >= 6 ? 0 : 1;
        }
    }
    CHECK(lost == 0);
}

TEST_CASE("A damaged frame with an address inside it is counted once, and the next is read") {
    auto damaged = frame(proto::kCrsfTypeRcChannels, pack_channels(kAddressInside));
    damaged[10] ^= 0x04U;
    const auto next = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));

    Wire wire;
    CHECK(wire.send(damaged) == 0);
    wire.pause(kBetweenFrames1000HzUs);
    // The false start inside the damaged frame runs three bytes into this one, and fails too:
    // the same loss, not a second one.
    CHECK(wire.send(next) == 1);
    CHECK(channels_of(wire.parser) == kChannels);
    CHECK(wire.parser.crc_errors() == 1);

    // The count goes on from there with the next damaged frame.
    wire.pause(kBetweenFrames1000HzUs);
    CHECK(wire.send(damaged) == 0);
    wire.pause(kBetweenFrames1000HzUs);
    CHECK(wire.send(next) == 1);
    CHECK(wire.parser.crc_errors() == 2);
}

TEST_CASE("Damaged frames back to back are each counted") {
    // No address inside these, so nothing is held when one has failed: the next is a new loss.
    auto damaged = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    damaged[5] ^= 0x10U;

    Wire wire;
    for (int i = 0; i < 3; ++i) {
        CHECK(wire.send(damaged) == 0);
        wire.pause(kBetweenFrames1000HzUs);
    }
    CHECK(wire.parser.crc_errors() == 3);
}

TEST_CASE("A pause ends the search for the parser's place: the next damaged frame is counted") {
    auto damaged = frame(proto::kCrsfTypeRcChannels, pack_channels(kAddressInside));
    damaged[10] ^= 0x04U;

    Wire wire;
    CHECK(wire.send(damaged) == 0); // and the false start inside it is still held
    CHECK(wire.parser.crc_errors() == 1);
    wire.pause(kBetweenFramesUs); // 500 Hz: long enough to drop what is held
    CHECK(wire.send(damaged) == 0);
    CHECK(wire.parser.crc_errors() == 2);
}

TEST_CASE("Two whole frames inside a false start both arrive, a byte apart") {
    // An address and the longest length, then two real frames among the 62 bytes it claims.
    const std::vector<std::uint8_t> link{70, 55, 100, 9, 1, 4, 0, 30, 90, 8};
    const auto first = frame(proto::kCrsfTypeLinkStatistics, link);
    const auto second = frame(proto::kCrsfTypeRcChannels, pack_channels(kChannels));
    std::vector<std::uint8_t> stream{proto::kCrsfAddressFlightController, 62};
    stream.insert(stream.end(), first.begin(), first.end());
    stream.insert(stream.end(), second.begin(), second.end());
    stream.resize(proto::kCrsfMaxFrame, 0x00); // the rest of what the false start claims

    Wire wire;
    // Its last byte fails the CRC, and the first real frame is found behind it.
    CHECK(wire.send(stream) == 1);
    CHECK(wire.parser.frame().type == proto::kCrsfTypeLinkStatistics);
    CHECK(std::vector<std::uint8_t>(wire.parser.frame().payload.begin(),
                                    wire.parser.frame().payload.end()) == link);
    // The second waits for the next byte, whatever it is.
    CHECK(wire.send({0x00}) == 1);
    CHECK(channels_of(wire.parser) == kChannels);
    CHECK(wire.parser.crc_errors() == 1);
}

TEST_CASE("No run of bytes overfills the parser, however many addresses are in it") {
    // Mostly addresses and lengths, which is what keeps the most bytes held. The sanitizer
    // build is what would say if one were written past the end.
    std::uint32_t state = 99;
    const auto random = [&state](std::uint32_t below) {
        state = (state * 1664525U) + 1013904223U;
        return (state >> 8U) % below;
    };
    Wire wire;
    int frames = 0;
    for (int i = 0; i < 200'000; ++i) {
        const std::uint32_t pick = random(4);
        auto byte = static_cast<std::uint8_t>(random(256));
        if (pick == 0) {
            byte = proto::kCrsfAddressFlightController;
        } else if (pick == 1) {
            byte = static_cast<std::uint8_t>(2U + random(61));
        }
        frames += wire.send({byte});
    }
    // A CRC of 8 bits lets about one false frame in 256 through: some, and not most.
    CHECK(frames > 0);
    CHECK(frames < 20'000);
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
