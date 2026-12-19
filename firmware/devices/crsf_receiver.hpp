// The ELRS receiver on a serial port: its bytes through the CRSF parser into sixteen channels,
// with the link counted as lost when RC frames stop for 250 ms.
#pragma once

#include "hal/uart.hpp"

#include <fw/link_watchdog.hpp>
#include <proto/crsf.hpp>

#include <array>
#include <cstdint>
#include <span>

namespace devices {

class CrsfReceiver {
public:
    explicit CrsfReceiver(hal::Uart& uart) noexcept : uart_{uart} {}

    // Takes every byte that has arrived. Call often: at 420 000 baud a byte arrives every 24 us,
    // and the serial port's queue holds about 12 ms of them.
    void poll(std::uint32_t now_ms) noexcept;

    [[nodiscard]] bool link_ok(std::uint32_t now_ms) const noexcept {
        return watchdog_.link_ok(now_ms);
    }

    // The last channels received, in microseconds; none until the first frame, which
    // fw::rc_from_channels reads as throttle down, ARM off and angle mode.
    [[nodiscard]] std::span<const std::uint16_t> channels_us() const noexcept {
        if (rc_frames_ == 0) {
            return {};
        }
        return channels_us_;
    }

    [[nodiscard]] std::uint32_t rc_frames() const noexcept {
        return rc_frames_;
    }
    [[nodiscard]] std::uint32_t crc_errors() const noexcept {
        return parser_.crc_errors();
    }
    [[nodiscard]] const proto::CrsfLinkStats& link_stats() const noexcept {
        return stats_;
    }

private:
    hal::Uart& uart_;
    proto::CrsfParser parser_;
    fw::LinkWatchdog watchdog_;
    std::array<std::uint16_t, proto::kCrsfChannelCount> channels_us_{};
    proto::CrsfLinkStats stats_{};
    std::uint32_t rc_frames_{};
};

} // namespace devices
