#include <proto/bytes.hpp>
#include <proto/ring_buffer.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstdint>

TEST_CASE("A ring buffer gives items back in order") {
    proto::RingBuffer<int, 8> ring;
    CHECK(ring.empty());
    for (int i = 0; i < 5; ++i) {
        REQUIRE(ring.push(i));
    }
    CHECK(ring.size() == 5);
    std::array<int, 5> popped{};
    for (int& item : popped) {
        REQUIRE(ring.pop(item));
    }
    CHECK(popped == std::array<int, 5>{0, 1, 2, 3, 4});
    int item = 0;
    CHECK_FALSE(ring.pop(item));
}

TEST_CASE("A full ring buffer drops what doesn't fit") {
    proto::RingBuffer<std::uint8_t, 4> ring;
    const std::array<std::uint8_t, 6> data{1, 2, 3, 4, 5, 6};
    CHECK(ring.push(std::span<const std::uint8_t>{data}) == 3);
    CHECK(ring.size() == ring.capacity());
    CHECK_FALSE(ring.push(9));
}

TEST_CASE("A ring buffer keeps working as its indices wrap") {
    proto::RingBuffer<int, 4> ring;
    for (int i = 0; i < 100; ++i) {
        REQUIRE(ring.push(i));
        int item = -1;
        REQUIRE(ring.pop(item));
        CHECK(item == i);
    }
}

TEST_CASE("The byte writer writes little-endian and length-prefixed text") {
    std::array<std::uint8_t, 16> buffer{};
    proto::ByteWriter w{buffer};
    w.u16(0x1234);
    w.u32(0xA1B2C3D4);
    w.f32(55.0F);
    w.text("ab");
    REQUIRE(w.ok());
    const std::array<std::uint8_t, 13> expected{0x34, 0x12, 0xD4, 0xC3, 0xB2, 0xA1, 0x00,
                                                0x00, 0x5C, 0x42, 0x02, 'a',  'b'};
    REQUIRE(w.size() == expected.size());
    CHECK(std::equal(expected.begin(), expected.end(), buffer.begin()));
}

TEST_CASE("The byte writer stops at the end of its buffer") {
    std::array<std::uint8_t, 3> buffer{};
    proto::ByteWriter w{buffer};
    w.u32(1);
    CHECK_FALSE(w.ok());
    CHECK(w.size() == 3);
}

TEST_CASE("The byte reader reads what the writer wrote, and notices running out") {
    std::array<std::uint8_t, 6> buffer{};
    proto::ByteWriter w{buffer};
    w.u16(0x5011);
    w.f32(-2.5F);
    proto::ByteReader r{buffer};
    CHECK(r.u16() == 0x5011);
    CHECK(r.f32() == -2.5F);
    CHECK(r.ok());
    (void)r.u8();
    CHECK_FALSE(r.ok());
}
