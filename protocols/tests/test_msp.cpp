#include <proto/msp.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace {

// Feeds every byte; returns how many packets completed.
int feed(proto::MspParser& parser, const std::vector<std::uint8_t>& bytes) {
    int packets = 0;
    for (const auto byte : bytes) {
        if (parser.push(byte)) {
            ++packets;
        }
    }
    return packets;
}

const std::vector<std::uint8_t> kHelloRequest{0x24, 0x58, 0x3C, 0x00, 0x00, 0x50, 0x00, 0x00, 0x7D};
const std::vector<std::uint8_t> kSettingRequest{0x24, 0x58, 0x3C, 0x00, 0x10, 0x50,
                                                0x02, 0x00, 0x03, 0x00, 0x2E};

} // namespace

TEST_CASE("Encoding HELLO gives the wiki's bytes") {
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    const auto size = proto::msp_encode(proto::MspDirection::Request, 0x5000, {}, out);
    REQUIRE(size == kHelloRequest.size());
    CHECK(std::vector<std::uint8_t>(out.begin(), out.begin() + 9) == kHelloRequest);
}

TEST_CASE("Encoding refuses data that doesn't fit") {
    std::array<std::uint8_t, 8> small{};
    CHECK(proto::msp_encode(proto::MspDirection::Reply, 1, {}, small) == 0);
    std::array<std::uint8_t, proto::kMspMaxData + 1> big{};
    std::array<std::uint8_t, 300> out{};
    CHECK(proto::msp_encode(proto::MspDirection::Reply, 1, big, out) == 0);
}

TEST_CASE("The parser finds a packet and its data") {
    proto::MspParser parser;
    REQUIRE(feed(parser, kSettingRequest) == 1);
    const auto& packet = parser.packet();
    CHECK(packet.direction == proto::MspDirection::Request);
    CHECK(packet.message == 0x5010);
    REQUIRE(packet.data.size() == 2);
    CHECK(packet.data[0] == 0x03);
    CHECK(packet.data[1] == 0x00);
}

TEST_CASE("The parser skips junk and finds packets back to back") {
    proto::MspParser parser;
    std::vector<std::uint8_t> stream{0x00, 0x24, 0x24, 0x58, 0x99};
    stream.insert(stream.end(), kHelloRequest.begin(), kHelloRequest.end());
    stream.insert(stream.end(), kSettingRequest.begin(), kSettingRequest.end());
    CHECK(feed(parser, stream) == 2);
    CHECK(parser.packet().message == 0x5010);
}

TEST_CASE("The parser drops a packet with a wrong checksum") {
    proto::MspParser parser;
    auto bad = kSettingRequest;
    bad.back() ^= 0x01U;
    CHECK(feed(parser, bad) == 0);
    CHECK(parser.errors() == 1);
    CHECK(feed(parser, kSettingRequest) == 1); // and recovers
}

TEST_CASE("The parser drops a packet whose size is over 128") {
    proto::MspParser parser;
    const std::vector<std::uint8_t> huge{0x24, 0x58, 0x3C, 0x00, 0x00, 0x50, 0x81, 0x00};
    CHECK(feed(parser, huge) == 0);
    CHECK(parser.errors() == 1);
    CHECK(feed(parser, kHelloRequest) == 1);
}

TEST_CASE("A packet with 128 bytes of data, the most there can be, is written and read") {
    std::array<std::uint8_t, proto::kMspMaxData> data{};
    for (std::size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<std::uint8_t>(i + 1);
    }
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    REQUIRE(proto::msp_encode(proto::MspDirection::Reply, 0x5041, data, out) == out.size());
    // Its size on the wire is 0x0080, low byte first: the one above it, 0x0081, is refused.
    CHECK(out[6] == 0x80);
    CHECK(out[7] == 0x00);
    proto::MspParser parser;
    REQUIRE(feed(parser, {out.begin(), out.end()}) == 1);
    CHECK(parser.errors() == 0);
    const auto got = parser.packet().data;
    REQUIRE(got.size() == data.size());
    CHECK(std::equal(got.begin(), got.end(), data.begin()));
    // And not written into room one byte short of it.
    CHECK(proto::msp_encode(proto::MspDirection::Reply, 0x5041, data,
                            std::span{out}.first(out.size() - 1)) == 0);
}

TEST_CASE("A packet split byte by byte still arrives") {
    proto::MspParser parser;
    int packets = 0;
    for (const auto byte : kSettingRequest) {
        packets += parser.push(byte) ? 1 : 0;
    }
    CHECK(packets == 1);
}

TEST_CASE("What the encoder writes, the parser reads") {
    const std::array<std::uint8_t, 3> data{1, 2, 3};
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    const auto size = proto::msp_encode(proto::MspDirection::Refusal, 0x1234, data, out);
    proto::MspParser parser;
    int packets = 0;
    for (std::size_t i = 0; i < size; ++i) {
        packets += parser.push(out[i]) ? 1 : 0;
    }
    REQUIRE(packets == 1);
    CHECK(parser.packet().direction == proto::MspDirection::Refusal);
    CHECK(parser.packet().message == 0x1234);
    CHECK(parser.packet().data.size() == 3);
}
