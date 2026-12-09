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
inline constexpr std::uint8_t kCrsfTypeLinkStatistics = 0x14;
inline constexpr std::uint8_t kCrsfTypeRcChannels = 0x16;
inline constexpr std::size_t kCrsfMaxFrame = 64; // address + length + up to 62 more
inline constexpr std::size_t kCrsfChannelCount = 16;

struct CrsfFrame {
    std::uint8_t type{};
    std::span<const std::uint8_t> payload; // points into the parser: use before the next push
};

// Finds frames in the byte stream from the receiver. Bytes may arrive split anywhere, with junk
// between frames.
class CrsfParser {
public:
    // Takes the next byte. Returns true when it completes a frame with a good CRC, which `frame()`
    // then holds until the next call.
    bool push(std::uint8_t byte) noexcept;

    [[nodiscard]] const CrsfFrame& frame() const noexcept {
        return frame_;
    }

    // Frames dropped for a bad CRC, since start-up.
    [[nodiscard]] std::uint32_t crc_errors() const noexcept {
        return crc_errors_;
    }

private:
    std::array<std::uint8_t, kCrsfMaxFrame> buffer_{};
    std::size_t count_{};
    CrsfFrame frame_{};
    std::uint32_t crc_errors_{};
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

} // namespace proto
