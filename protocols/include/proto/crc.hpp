// Checksums used on the wire.
//
// CRC-8/DVB-S2 (polynomial 0xD5, starting at 0) protects both CRSF frames from the receiver and
// MSP version 2 packets to and from the settings page. CRC-32 guards the settings kept in flash.
#pragma once

#include <cstdint>
#include <span>

namespace proto {

// Adds one byte to a running CRC-8/DVB-S2.
[[nodiscard]] constexpr std::uint8_t crc8_dvb_s2(std::uint8_t crc, std::uint8_t byte) noexcept {
    crc = static_cast<std::uint8_t>(crc ^ byte);
    for (int bit = 0; bit < 8; ++bit) {
        const bool top = (crc & 0x80U) != 0;
        crc = static_cast<std::uint8_t>(crc << 1U);
        if (top) {
            crc = static_cast<std::uint8_t>(crc ^ 0xD5U);
        }
    }
    return crc;
}

// The CRC-8/DVB-S2 of a run of bytes, starting from `crc`.
[[nodiscard]] constexpr std::uint8_t crc8_dvb_s2(std::span<const std::uint8_t> bytes,
                                                 std::uint8_t crc = 0) noexcept {
    for (const std::uint8_t byte : bytes) {
        crc = crc8_dvb_s2(crc, byte);
    }
    return crc;
}

// The standard CRC-32 (the one zip and Ethernet use: reflected, polynomial 0xEDB88320).
[[nodiscard]] constexpr std::uint32_t crc32(std::span<const std::uint8_t> bytes) noexcept {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (const std::uint8_t byte : bytes) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            const std::uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

} // namespace proto
