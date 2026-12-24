// CRSF, the serial protocol between the ELRS receiver and the flight controller (420 000 baud,
// 8N1). The wiki's page on it is docs/protocols/1-crsf.md. A frame is
//
//   address length type payload[length - 2] crc
//
// where `length` counts the type, the payload and the CRC, and the CRC is CRC-8/DVB-S2 over the
// type and the payload. The receiver addresses its frames to the flight controller, 0xC8.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace proto {

inline constexpr std::uint8_t kCrsfAddressFlightController = 0xC8;
inline constexpr std::uint8_t kCrsfTypeBatterySensor = 0x08;
inline constexpr std::uint8_t kCrsfTypeLinkStatistics = 0x14;
inline constexpr std::uint8_t kCrsfTypeRcChannels = 0x16;
inline constexpr std::size_t kCrsfMaxFrame = 64; // address + length + up to 62 more
inline constexpr std::size_t kCrsfChannelCount = 16;

// The longest pause allowed inside a frame. The receiver sends a frame's bytes back to back, 24 us
// apart, so a longer pause in the middle of one means a byte of it was lost. Without this check
// the parser would finish that frame with the next frame's first byte as its CRC. That passes one
// time in 256, and then every channel after the lost byte is read 8 bits out. Between frames
// there are at least 1.38 ms at ExpressLRS's 500 Hz (a channels frame takes 0.62 ms of the 2), so
// a lost byte is caught at that rate and below. (Betaflight's check for the same thing: a frame
// must be whole within 1.75 ms of its first byte.) At 1000 Hz the pause between frames is shorter
// than this, and the check can't tell frames apart: there the parser finds its place again by
// looking for the next frame inside what a bad CRC dropped. The times must be the bytes' arrival
// times, as the firmware's serial port takes them in its interrupt (hal::Uart::read): timed when a
// loop collects them, a slow pass would look like a pause, and a queue of bytes collected in one go
// would hide one.
inline constexpr std::uint32_t kCrsfMaxPauseUs = 500;

struct CrsfFrame {
    std::uint8_t type{};
    std::span<const std::uint8_t> payload; // points into the parser: use before the next push
};

// Finds frames in the byte stream from the receiver. Bytes may arrive split anywhere, with junk
// between frames.
//
// A frame starts at an address byte, but an address byte needn't start a frame: 0xC8 turns up
// inside frames too. So when what followed one fails its CRC, only that one byte is given up,
// and the next address is looked for in the bytes after it. Giving them all up instead can
// leave the parser out of step for good: with the sticks held still every frame is the same,
// and at 1000 Hz there is no pause between frames to start afresh from, so the same false
// start swallows the same real one every time.
class CrsfParser {
public:
    // Takes the next byte, which arrived at `now_us` (microseconds, from a count that may wrap at
    // 2^32): when it came off the wire, not when it was collected. Returns true when it completes
    // a frame with a good CRC, which `frame()` then holds until the next call. A frame whose
    // bytes pause for more than kCrsfMaxPauseUs is dropped.
    //
    // One frame at most for each byte. After a bad CRC a whole frame can be waiting behind the
    // one this call returns: the next byte's call returns it, if that byte comes within
    // kCrsfMaxPauseUs.
    bool push(std::uint8_t byte, std::uint32_t now_us) noexcept;

    [[nodiscard]] const CrsfFrame& frame() const noexcept {
        return frame_;
    }

    // Frames dropped for a bad CRC, since start-up. A false start found while looking for the
    // parser's place again after one isn't counted a second time.
    [[nodiscard]] std::uint32_t crc_errors() const noexcept {
        return crc_errors_;
    }

private:
    // Gives up the first `n` of the bytes held.
    void drop(std::size_t n) noexcept;

    // The bytes not yet made into a frame, oldest first. Never a whole frame's worth once
    // push() has returned, so there is always room for the next byte.
    std::array<std::uint8_t, kCrsfMaxFrame> buffer_{};
    std::size_t count_{};
    std::uint32_t last_us_{}; // when the last byte came
    // The last good frame, out of buffer_'s way: frame_ points into it.
    std::array<std::uint8_t, kCrsfMaxFrame> held_{};
    CrsfFrame frame_{};
    std::uint32_t crc_errors_{};
    // A CRC has failed, and no good frame or empty buffer has come since: the false starts met
    // meanwhile are part of the same loss.
    bool finding_place_{};
};

// The sixteen 11-bit channels packed into an RC channels frame's 22-byte payload, as the
// receiver sends them: 172 .. 1811, with 992 the centre. Returns false if the payload is short.
bool crsf_unpack_channels(std::span<const std::uint8_t> payload,
                          std::array<std::uint16_t, kCrsfChannelCount>& channels) noexcept;

// A CRSF channel value in the microseconds a servo pulse would have: 172 -> 988, 992 -> 1500,
// 1811 -> 2011 (within 1 us of Betaflight's and EdgeTX's 988 .. 2012).
[[nodiscard]] constexpr std::uint16_t crsf_to_us(std::uint16_t value) noexcept {
    const int centred = static_cast<int>(value) - 992;
    return static_cast<std::uint16_t>(1500 + ((centred * 5) / 8));
}

// What the link statistics frame says about the radio link, the parts we use.
struct CrsfLinkStats {
    std::uint8_t uplink_rssi_dbm_neg{}; // RSSI of the antenna in use, as a positive number of -dBm
    std::uint8_t uplink_quality{};      // packets received, percent
    std::int8_t uplink_snr_db{};
    std::uint8_t rf_mode{};
};

bool crsf_unpack_link_stats(std::span<const std::uint8_t> payload, CrsfLinkStats& stats) noexcept;

// Telemetry the other way: the battery sensor frame, which the flight controller sends to the
// receiver and the receiver passes on to the radio. EdgeTX shows it as the sensors "RxBt",
// "Curr", "Capa" and "Bat%". The numbers as Betaflight sends them (telemetry/crsf.c,
// crsfFrameBatterySensor).
struct CrsfBattery {
    std::uint16_t decivolts{}; // the pack's voltage, in tenths of a volt
    std::uint16_t deciamps{};  // the current drawn, in tenths of an amp
    std::uint32_t mah_drawn{}; // only its low 24 bits are sent
    std::uint8_t remaining_percent{};
};

inline constexpr std::size_t kCrsfBatteryFrameSize = 12; // address, length, type, 8 bytes, CRC

// Writes `battery` into `out` as a whole frame, its numbers big-endian, starting with 0xC8 as
// Betaflight's frames to the receiver do. Returns its size, kCrsfBatteryFrameSize, or 0 if `out`
// is too short.
std::size_t crsf_pack_battery(const CrsfBattery& battery, std::span<std::uint8_t> out) noexcept;

} // namespace proto
