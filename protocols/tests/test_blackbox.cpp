// Betaflight's log format (proto/blackbox.hpp). The bytes are checked here by hand; a whole log
// is also read back by Betaflight's own decoder (scripts/check-flight-log.sh).

#include <proto/blackbox.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <span>
#include <string>
#include <vector>

namespace {

std::string as_text(std::span<const std::uint8_t> bytes) {
    return {bytes.begin(), bytes.end()};
}

std::vector<std::uint8_t> encode(proto::BlackboxEncoder& e, const proto::BlackboxMain& m) {
    std::array<std::uint8_t, proto::kBlackboxMaxFrame> out{};
    const std::size_t n = e.main(m, out);
    REQUIRE(n > 0);
    return {out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)};
}

// A reader of our own frames, as Betaflight's parser.c reads them: its history after an I frame
// is that frame twice, after a P frame the last two.
class Reader {
public:
    explicit Reader(std::span<const std::uint8_t> bytes) : bytes_{bytes} {}

    std::array<std::int64_t, proto::BlackboxEncoder::kMainFields> next() {
        const char kind = static_cast<char>(bytes_[pos_++]);
        std::array<std::int64_t, proto::BlackboxEncoder::kMainFields> v{};
        if (kind == 'I') {
            for (std::size_t i = 0; i < v.size(); ++i) {
                v[i] = kSigned[i] ? signed_vb() : static_cast<std::int64_t>(unsigned_vb());
            }
            fix(v);
            previous2_ = v;
        } else {
            REQUIRE(kind == 'P');
            v[0] = previous_[0] + 1; // the loop count: not written, one more
            v[1] = signed_vb() + (2 * previous_[1]) - previous2_[1]; // the time: a straight line
            for (std::size_t i = 2; i < v.size(); ++i) {
                v[i] = signed_vb() + previous_[i];
            }
            fix(v);
            previous2_ = previous_;
        }
        previous_ = v;
        return v;
    }

    [[nodiscard]] bool done() const {
        return pos_ == bytes_.size();
    }

    // The fields' signedness, as the header gives it.
    static constexpr std::array<bool, proto::BlackboxEncoder::kMainFields> kSigned{
        false, false, true, true, true, true,  true, true, true,  true,  true,  true,
        true,  true,  true, true, true, false, true, true, true,  true,  false, true,
        true,  true,  true, true, true, true,  true, true, false, false, false, false};

private:
    std::uint32_t unsigned_vb() {
        std::uint32_t value = 0;
        for (unsigned shift = 0;; shift += 7) {
            const std::uint8_t b = bytes_[pos_++];
            value |= static_cast<std::uint32_t>(b & 0x7FU) << shift;
            if ((b & 0x80U) == 0) {
                return value;
            }
        }
    }
    std::int64_t signed_vb() {
        const std::uint32_t u = unsigned_vb();
        return static_cast<std::int32_t>((u >> 1U) ^ (0U - (u & 1U)));
    }
    // parser.c then holds each field to 32 bits, signed or unsigned.
    static void fix(std::array<std::int64_t, proto::BlackboxEncoder::kMainFields>& v) {
        for (std::size_t i = 0; i < v.size(); ++i) {
            v[i] = kSigned[i] ? static_cast<std::int64_t>(static_cast<std::int32_t>(v[i]))
                              : static_cast<std::int64_t>(static_cast<std::uint32_t>(v[i]));
        }
    }

    std::span<const std::uint8_t> bytes_;
    std::size_t pos_{};
    std::array<std::int64_t, proto::BlackboxEncoder::kMainFields> previous_{};
    std::array<std::int64_t, proto::BlackboxEncoder::kMainFields> previous2_{};
};

} // namespace

TEST_CASE("Blackbox: a log starts with the lines a reader looks for, then the field "
          "definitions") {
    std::array<std::uint8_t, 4096> out{};
    proto::BlackboxHeader h{out};
    h.start();
    REQUIRE(h.ok());
    const std::string text = as_text(std::span{out}.first(h.size()));
    CHECK(text.starts_with("H Product:Blackbox flight data recorder by Nicholas Sherlock\n"
                           "H Data version:2\n"
                           "H I interval:32\n"
                           "H P interval:1/1\n"));
    CHECK(text.find("H Field I name:loopIteration,time,axisP[0],axisP[1],axisP[2],axisI[0],") !=
          std::string::npos);
    CHECK(text.find(",motor[0],motor[1],motor[2],motor[3]\n") != std::string::npos);
    CHECK(text.find("H Field P predictor:6,2,1,1,") != std::string::npos);
    CHECK(text.find("H Field P encoding:9,0,0,0,") != std::string::npos);
    CHECK(text.find("H Field I encoding:1,1,0,0,") != std::string::npos);
    CHECK(text.find("H Field S name:flightModeFlags,stateFlags,failsafePhase,rxSignalReceived,"
                    "rxFlightChannelsValid\n") != std::string::npos);
}

TEST_CASE("Blackbox: a log with a frame every eighth step says so, in steps, as Betaflight does") {
    std::array<std::uint8_t, 4096> out{};
    proto::BlackboxHeader h{out};
    h.start(8);
    REQUIRE(h.ok());
    // An I frame every 32 frames is one every 256 steps; of the steps, one in 8 has a frame.
    CHECK(as_text(std::span{out}.first(h.size()))
              .starts_with("H Product:Blackbox flight data recorder by Nicholas Sherlock\n"
                           "H Data version:2\n"
                           "H I interval:256\n"
                           "H P interval:1/8\n"
                           "H Field I name:loopIteration,"));
    // None is taken as every step, not as a division by nothing in the reader.
    std::array<std::uint8_t, 4096> other{};
    proto::BlackboxHeader every{other};
    every.start(0);
    CHECK(
        as_text(std::span{other}.first(every.size())).find("H I interval:32\nH P interval:1/1\n") !=
        std::string::npos);
}

TEST_CASE("Blackbox: header lines of text, numbers, lists and hex") {
    std::array<std::uint8_t, 256> out{};
    proto::BlackboxHeader h{out};
    h.line("Craft name", "Lucid");
    h.line("looptime", 1000);
    h.line("rollPID", {45, -80, 0});
    h.line_hex("gyro_scale", 0x3F800000U);
    h.line("min", std::numeric_limits<std::int32_t>::min());
    REQUIRE(h.ok());
    CHECK(as_text(std::span{out}.first(h.size())) == "H Craft name:Lucid\n"
                                                     "H looptime:1000\n"
                                                     "H rollPID:45,-80,0\n"
                                                     "H gyro_scale:0x3f800000\n"
                                                     "H min:-2147483648\n");
}

TEST_CASE("Blackbox: a header that doesn't fit stops at the buffer's end") {
    std::array<std::uint8_t, 10> out{};
    proto::BlackboxHeader h{out};
    h.line("Craft name", "Lucid");
    CHECK_FALSE(h.ok());
    CHECK(h.size() == out.size());
}

TEST_CASE("Blackbox: the first main frame is an I frame, each value whole") {
    proto::BlackboxEncoder e;
    proto::BlackboxMain m;
    m.time_us = 300;   // unsigned: 300 is 0b10'0101100, so 0xAC then 0x02
    m.p = {-1, 64, 0}; // signed, zig-zagged: 1, then 128 (0x80 0x01), then 0
    m.motor = {158, 0, 0, 2047};
    const auto bytes = encode(e, m);
    REQUIRE(bytes.size() > 8);
    CHECK(bytes[0] == 'I');
    CHECK(bytes[1] == 0x00); // loopIteration 0
    CHECK(bytes[2] == 0xAC);
    CHECK(bytes[3] == 0x02);
    CHECK(bytes[4] == 0x01);
    CHECK(bytes[5] == 0x80);
    CHECK(bytes[6] == 0x01);
    CHECK(bytes[7] == 0x00);
    // The last four: 158 (0x9E 0x01), 0, 0, 2047 (0xFF 0x0F).
    CHECK(std::vector<std::uint8_t>(bytes.end() - 6, bytes.end()) ==
          std::vector<std::uint8_t>{0x9E, 0x01, 0x00, 0x00, 0xFF, 0x0F});
}

TEST_CASE("Blackbox: P frames carry the changes, the time against a straight line") {
    proto::BlackboxEncoder e;
    proto::BlackboxMain m;
    m.time_us = 300;
    (void)encode(e, m);
    m.iteration = 1;
    m.time_us = 1300; // predicted 300 (after an I frame both earlier frames are it): +1000
    m.gyro[2] = -2;
    auto bytes = encode(e, m);
    CHECK(bytes[0] == 'P');
    // No loop count; the time's 1000 zig-zagged to 2000: 0xD0 0x0F; then 0s, gyroADC[2]'s -2: 3.
    CHECK(bytes[1] == 0xD0);
    CHECK(bytes[2] == 0x0F);
    CHECK(bytes.size() == 1 + 2 + (proto::BlackboxEncoder::kMainFields - 2));
    CHECK(bytes[1 + 2 + 23] == 0x03);

    m.iteration = 2;
    m.time_us = 2300; // on the line through 300 and 1300: no change at all
    bytes = encode(e, m);
    CHECK(bytes.size() == 1 + (proto::BlackboxEncoder::kMainFields - 1));
    for (std::size_t i = 1; i < bytes.size(); ++i) {
        CHECK(bytes[i] == 0x00);
    }
}

TEST_CASE("Blackbox: every 32nd main frame is an I frame, and reset() starts one") {
    proto::BlackboxEncoder e;
    proto::BlackboxMain m;
    std::string kinds;
    for (std::uint32_t i = 0; i < 70; ++i) {
        m.iteration = i;
        kinds += static_cast<char>(encode(e, m)[0]);
    }
    CHECK(kinds ==
          "I" + std::string(31, 'P') + "I" + std::string(31, 'P') + "I" + std::string(5, 'P'));
    e.reset();
    CHECK(encode(e, m)[0] == 'I');
}

namespace {

// What the reader should get for `m`: each field held to 32 bits as its signedness says.
std::array<std::int64_t, proto::BlackboxEncoder::kMainFields>
expected(const proto::BlackboxMain& m) {
    std::vector<std::int32_t> v{static_cast<std::int32_t>(m.iteration),
                                static_cast<std::int32_t>(m.time_us)};
    for (const auto& group : {m.p, m.i, m.d, m.f}) {
        v.insert(v.end(), group.begin(), group.end());
    }
    v.insert(v.end(), m.rc_command.begin(), m.rc_command.end());
    v.insert(v.end(), m.setpoint.begin(), m.setpoint.end());
    v.push_back(m.vbat_cv);
    for (const auto& group : {m.gyro, m.gyro_raw, m.acc}) {
        v.insert(v.end(), group.begin(), group.end());
    }
    v.insert(v.end(), m.motor.begin(), m.motor.end());
    std::array<std::int64_t, proto::BlackboxEncoder::kMainFields> out{};
    for (std::size_t k = 0; k < out.size(); ++k) {
        out[k] = Reader::kSigned[k] ? static_cast<std::int64_t>(v[k])
                                    : static_cast<std::int64_t>(static_cast<std::uint32_t>(v[k]));
    }
    return out;
}

// Frames of random numbers, from a generator seeded with `seed`: small changes as most fields
// make, and any 32-bit number at all, the extremes and the time's wrap at 2^32 included.
std::vector<proto::BlackboxMain> random_frames(std::uint32_t seed, std::uint32_t count) {
    std::mt19937 rng(seed);
    std::uniform_int_distribution<std::int32_t> small(-3000, 3000);
    std::uniform_int_distribution<std::int32_t> any(std::numeric_limits<std::int32_t>::min(),
                                                    std::numeric_limits<std::int32_t>::max());
    std::vector<proto::BlackboxMain> frames;
    proto::BlackboxMain m;
    m.time_us = 0xFFFFF000U; // wraps at the 4th frame
    for (std::uint32_t n = 0; n < count; ++n) {
        m.iteration = n;
        m.time_us += 997 + (n % 7);
        m.p = {small(rng), small(rng), any(rng)};
        m.i = {std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max(),
               small(rng)};
        m.setpoint[3] = small(rng);
        m.vbat_cv = 2500 + (small(rng) / 100);
        m.gyro = {small(rng), small(rng), small(rng)};
        m.motor = {static_cast<std::int32_t>(n * 10), 2047, 48, any(rng)};
        frames.push_back(m);
    }
    return frames;
}

} // namespace

TEST_CASE("Blackbox: frames read back as written, wrapping values included") {
    proto::BlackboxEncoder e;
    std::vector<std::uint8_t> log;
    const auto frames = random_frames(1234, 200);
    for (const auto& m : frames) {
        const auto bytes = encode(e, m);
        log.insert(log.end(), bytes.begin(), bytes.end());
    }
    Reader reader{log};
    for (std::size_t n = 0; n < frames.size(); ++n) {
        CAPTURE(n);
        CHECK(reader.next() == expected(frames[n]));
    }
    CHECK(reader.done());
}

TEST_CASE("Blackbox: the flight mode bits are Betaflight 4.5's mode boxes") {
    // BOXARM, BOXANGLE and BOXFAILSAFE of its fc/rc_modes.h: 0, 1 and 6. Blackbox Explorer names
    // the bits of a 4.5 log by that list, so any other numbers show as other modes.
    CHECK(proto::kBlackboxArmMode == 1U << 0U);
    CHECK(proto::kBlackboxAngleMode == 1U << 1U);
    CHECK(proto::kBlackboxFailsafeMode == 1U << 6U);
}

TEST_CASE("Blackbox: slow frames, the disarm event and the end of the log") {
    std::array<std::uint8_t, proto::kBlackboxMaxFrame> out{};
    std::size_t n = proto::BlackboxEncoder::slow(
        {.flight_mode_flags =
             proto::kBlackboxArmMode | proto::kBlackboxAngleMode | proto::kBlackboxFailsafeMode,
         .state_flags = 300,
         .failsafe_phase = proto::kBlackboxFailsafeRxLossDetected,
         .rx_signal_received = true},
        out);
    // The flags are 1 + 2 + 64, and 300 is 0xAC 0x02.
    CHECK(std::vector<std::uint8_t>(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)) ==
          std::vector<std::uint8_t>{'S', 67, 0xAC, 0x02, 1, 1, 0});
    n = proto::BlackboxEncoder::disarm_event(proto::kBlackboxDisarmRunawayTakeoff, out);
    CHECK(std::vector<std::uint8_t>(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)) ==
          std::vector<std::uint8_t>{'E', 15, 6});
    n = proto::BlackboxEncoder::end_event(out);
    CHECK(as_text(std::span{out}.first(n)) == std::string("E\xFF"
                                                          "End of log") +
                                                  '\0');
}

TEST_CASE("Blackbox: the logging resumed event carries the next frame's loop count and time") {
    // 'E', Betaflight's FLIGHT_LOG_EVENT_LOGGING_RESUME (14), then the two numbers as its
    // blackboxWriteUnsignedVB writes them: 7 bits a byte, the lowest first.
    std::array<std::uint8_t, proto::kBlackboxMaxFrame> out{};
    std::size_t n = proto::BlackboxEncoder::resume_event(40'000, 0x12345678U, out);
    CHECK(std::vector<std::uint8_t>(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)) ==
          std::vector<std::uint8_t>{'E', 14, 0xC0, 0xB8, 0x02, 0xF8, 0xAC, 0xD1, 0x91, 0x01});
    n = proto::BlackboxEncoder::resume_event(0, 0, out);
    CHECK(std::vector<std::uint8_t>(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)) ==
          std::vector<std::uint8_t>{'E', 14, 0, 0});
    // At its longest it is kBlackboxResumeEventMax, which the log leaves room for.
    CHECK(proto::BlackboxEncoder::resume_event(0xFFFFFFFFU, 0xFFFFFFFFU, out) ==
          proto::kBlackboxResumeEventMax);
}

TEST_CASE("Blackbox: no frame is written into less than kBlackboxMaxFrame") {
    std::array<std::uint8_t, proto::kBlackboxMaxFrame - 1> out{};
    proto::BlackboxEncoder e;
    CHECK(e.main({}, out) == 0);
    CHECK(proto::BlackboxEncoder::slow({}, out) == 0);
    CHECK(proto::BlackboxEncoder::resume_event(1, 2, out) == 0);
    CHECK(proto::BlackboxEncoder::disarm_event(4, out) == 0);
    CHECK(proto::BlackboxEncoder::end_event(out) == 0);
    CHECK(out == std::array<std::uint8_t, proto::kBlackboxMaxFrame - 1>{});
}
