#include "devices/crsf_receiver.hpp"

namespace devices {

void CrsfReceiver::poll(std::uint32_t now_ms) noexcept {
    std::uint8_t byte = 0;
    std::uint32_t arrived_us = 0;
    while (uart_.read(byte, arrived_us)) {
        // Timed as it arrived, by the serial port's interrupt: the parser drops a frame whose
        // bytes pause on the wire (proto/crsf.hpp), and a late pass of the loop mustn't look
        // like a pause, nor a queue of bytes collected at once hide one.
        if (!parser_.push(byte, arrived_us)) {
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
