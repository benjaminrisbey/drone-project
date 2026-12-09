// MSP version 2 packets, the format of the settings link (docs/firmware/3-settings-link.md):
//
//   '$' 'X' direction flag message(u16) size(u16) data[size] checksum
//
// The checksum is CRC-8/DVB-S2 over the flag, message, size and data. A packet with a wrong
// checksum, or a size over kMspMaxData, is dropped.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace proto {

inline constexpr std::size_t kMspMaxData = 128;
// The largest packet: 8 bytes before the data and the checksum after it.
inline constexpr std::size_t kMspMaxPacket = 8 + kMspMaxData + 1;

enum class MspDirection : std::uint8_t {
    Request = '<',
    Reply = '>',
    Refusal = '!',
};

struct MspPacket {
    MspDirection direction{MspDirection::Request};
    std::uint16_t message{};
    std::span<const std::uint8_t> data; // points into the parser's buffer: use before the next push
};

// Writes one packet into `out` and returns its size, or 0 if `out` is too small or the data is
// longer than kMspMaxData.
std::size_t msp_encode(MspDirection direction, std::uint16_t message,
                       std::span<const std::uint8_t> data, std::span<std::uint8_t> out) noexcept;

// Finds packets in a stream of bytes that may be split anywhere and have junk between packets.
class MspParser {
public:
    // Takes the next byte. Returns true when it completes a good packet, which `packet()` then
    // holds until the next call.
    bool push(std::uint8_t byte) noexcept;

    [[nodiscard]] const MspPacket& packet() const noexcept {
        return packet_;
    }

    // Packets dropped for a bad checksum or size, since start-up.
    [[nodiscard]] std::uint32_t errors() const noexcept {
        return errors_;
    }

private:
    enum class Stage : std::uint8_t {
        Dollar,
        X,
        Direction,
        Header, // flag, message and size: 5 bytes
        Data,
        Checksum,
    };

    void restart(std::uint8_t byte) noexcept;

    Stage stage_{Stage::Dollar};
    std::uint8_t direction_{};
    std::array<std::uint8_t, 5> header_{};
    std::size_t header_count_{};
    std::uint16_t size_{};
    std::array<std::uint8_t, kMspMaxData> data_{};
    std::size_t data_count_{};
    std::uint8_t crc_{};
    MspPacket packet_{};
    std::uint32_t errors_{};
};

} // namespace proto
