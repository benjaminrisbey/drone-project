#include "proto/crsf.hpp"

#include "proto/crc.hpp"

#include <algorithm>
#include <cstddef>

namespace proto {

namespace {

constexpr std::size_t kChannelsPayload = 22; // 16 channels x 11 bits
constexpr std::size_t kLinkStatsPayload = 10;
constexpr std::uint8_t kMinLength = 2; // the type and the CRC

} // namespace

void CrsfParser::drop(std::size_t n) noexcept {
    std::copy(buffer_.begin() + static_cast<std::ptrdiff_t>(n),
              buffer_.begin() + static_cast<std::ptrdiff_t>(count_), buffer_.begin());
    count_ -= n;
}

bool CrsfParser::push(std::uint8_t byte, std::uint32_t now_us) noexcept {
    // A pause in the middle of a frame: a byte of it was lost. Drop what there is, and take this
    // byte afresh, since it is most likely the next frame's address.
    if (count_ > 0 && now_us - last_us_ > kCrsfMaxPauseUs) {
        count_ = 0;
        finding_place_ = false;
    }
    last_us_ = now_us;
    buffer_[count_++] = byte;

    // Each pass returns or gives up at least one of the bytes held, so there are never more
    // passes than kCrsfMaxFrame.
    for (;;) {
        // The address that starts a frame; anything before it is junk between frames.
        const std::span<const std::uint8_t> held{buffer_.data(), count_};
        const auto address = std::ranges::find(held, kCrsfAddressFlightController);
        drop(static_cast<std::size_t>(address - held.begin()));
        if (count_ == 0) {
            finding_place_ = false; // nothing left of what a bad CRC dropped
        }
        if (count_ < 2) {
            return false;
        }
        const std::uint8_t length = buffer_[1];
        if (length < kMinLength || length > kCrsfMaxFrame - 2) {
            // Not a frame after all. Its length byte might be the next frame's address.
            drop(1);
            continue;
        }
        const std::size_t total = static_cast<std::size_t>(length) + 2;
        if (count_ < total) {
            return false;
        }
        const std::span<const std::uint8_t> frame{buffer_.data(), total};
        // The CRC covers the type and the payload: everything after the length, before the CRC.
        if (crc8_dvb_s2(frame.subspan(2, total - 3)) == frame[total - 1]) {
            std::ranges::copy(frame, held_.begin());
            frame_.type = held_[2];
            frame_.payload = std::span<const std::uint8_t>{held_}.subspan(3, total - 4);
            drop(total);
            finding_place_ = false;
            return true;
        }
        if (!finding_place_) {
            ++crc_errors_;
            finding_place_ = true;
        }
        // That address didn't start a frame, or the frame was damaged. Either way the next
        // one may start among the bytes after it: give up the address alone, and look again.
        drop(1);
    }
}

bool crsf_unpack_channels(std::span<const std::uint8_t> payload,
                          std::array<std::uint16_t, kCrsfChannelCount>& channels) noexcept {
    if (payload.size() < kChannelsPayload) {
        return false;
    }
    // The channels are packed least-significant bit first, each straight after the one before.
    std::uint32_t bits = 0;
    unsigned bit_count = 0;
    std::size_t in = 0;
    for (std::uint16_t& channel : channels) {
        while (bit_count < 11) {
            bits |= static_cast<std::uint32_t>(payload[in++]) << bit_count;
            bit_count += 8;
        }
        channel = static_cast<std::uint16_t>(bits & 0x7FFU);
        bits >>= 11U;
        bit_count -= 11;
    }
    return true;
}

bool crsf_unpack_link_stats(std::span<const std::uint8_t> payload, CrsfLinkStats& stats) noexcept {
    if (payload.size() < kLinkStatsPayload) {
        return false;
    }
    // uplink RSSI antenna 1, antenna 2, uplink quality, uplink SNR, active antenna, RF mode, ...
    const std::uint8_t rssi1 = payload[0];
    const std::uint8_t rssi2 = payload[1];
    const std::uint8_t active_antenna = payload[4];
    stats.uplink_rssi_dbm_neg = active_antenna == 0 ? rssi1 : rssi2;
    stats.uplink_quality = payload[2];
    stats.uplink_snr_db = static_cast<std::int8_t>(payload[3]);
    stats.rf_mode = payload[5];
    return true;
}

std::size_t crsf_pack_battery(const CrsfBattery& battery, std::span<std::uint8_t> out) noexcept {
    if (out.size() < kCrsfBatteryFrameSize) {
        return 0;
    }
    const auto byte = [](std::uint32_t value, unsigned shift) {
        return static_cast<std::uint8_t>((value >> shift) & 0xFFU);
    };
    out[0] = kCrsfAddressFlightController;
    out[1] = static_cast<std::uint8_t>(kCrsfBatteryFrameSize - 2); // the type, payload and CRC
    out[2] = kCrsfTypeBatterySensor;
    out[3] = byte(battery.decivolts, 8);
    out[4] = byte(battery.decivolts, 0);
    out[5] = byte(battery.deciamps, 8);
    out[6] = byte(battery.deciamps, 0);
    out[7] = byte(battery.mah_drawn, 16);
    out[8] = byte(battery.mah_drawn, 8);
    out[9] = byte(battery.mah_drawn, 0);
    out[10] = battery.remaining_percent;
    out[11] = crc8_dvb_s2(out.subspan(2, kCrsfBatteryFrameSize - 3));
    return kCrsfBatteryFrameSize;
}

} // namespace proto
