#include "devices/crsf_receiver.hpp"

#include "hal/time.hpp"

namespace devices {

void CrsfReceiver::poll(std::uint32_t now_ms) noexcept {
    std::uint8_t byte = 0;
    while (uart_.read(byte)) {
        // Timed as it is collected: the parser drops a frame whose bytes pause (proto/crsf.hpp).
        if (!parser_.push(byte, hal::micros())) {
            continue;
        }
        const proto::CrsfFrame& frame = parser_.frame();
        if (frame.type == proto::kCrsfTypeRcChannels) {
            std::array<std::uint16_t, proto::kCrsfChannelCount> raw{};
            if (proto::crsf_unpack_channels(frame.payload, raw)) {
                for (std::size_t i = 0; i < raw.size(); ++i) {
                    channels_us_[i] = proto::crsf_to_us(raw[i]);
                }
                ++rc_frames_;
                watchdog_.frame(now_ms);
            }
        } else if (frame.type == proto::kCrsfTypeLinkStatistics) {
            (void)proto::crsf_unpack_link_stats(frame.payload, stats_);
        }
    }
}

} // namespace devices
