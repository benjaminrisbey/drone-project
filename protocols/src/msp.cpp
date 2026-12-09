#include "proto/msp.hpp"

#include "proto/crc.hpp"

namespace proto {

std::size_t msp_encode(MspDirection direction, std::uint16_t message,
                       std::span<const std::uint8_t> data, std::span<std::uint8_t> out) noexcept {
    const std::size_t total = 8 + data.size() + 1;
    if (data.size() > kMspMaxData || out.size() < total) {
        return 0;
    }
    out[0] = '$';
    out[1] = 'X';
    out[2] = static_cast<std::uint8_t>(direction);
    out[3] = 0; // flag
    out[4] = static_cast<std::uint8_t>(message);
    out[5] = static_cast<std::uint8_t>(message >> 8U);
    out[6] = static_cast<std::uint8_t>(data.size());
    out[7] = static_cast<std::uint8_t>(data.size() >> 8U);
    for (std::size_t i = 0; i < data.size(); ++i) {
        out[8 + i] = data[i];
    }
    out[8 + data.size()] = crc8_dvb_s2(out.subspan(3, 5 + data.size()));
    return total;
}

bool MspParser::push(std::uint8_t byte) noexcept {
    switch (stage_) {
    case Stage::Dollar:
        if (byte == '$') {
            stage_ = Stage::X;
        }
        return false;
    case Stage::X:
        if (byte == 'X') {
            stage_ = Stage::Direction;
        } else {
            restart(byte);
        }
        return false;
    case Stage::Direction:
        if (byte == '<' || byte == '>' || byte == '!') {
            direction_ = byte;
            header_count_ = 0;
            stage_ = Stage::Header;
        } else {
            restart(byte);
        }
        return false;
    case Stage::Header:
        header_[header_count_++] = byte;
        if (header_count_ == header_.size()) {
            size_ = static_cast<std::uint16_t>(header_[3] | (header_[4] << 8U));
            if (size_ > kMspMaxData) {
                ++errors_;
                stage_ = Stage::Dollar;
                return false;
            }
            crc_ = crc8_dvb_s2(header_);
            data_count_ = 0;
            stage_ = size_ == 0 ? Stage::Checksum : Stage::Data;
        }
        return false;
    case Stage::Data:
        data_[data_count_++] = byte;
        crc_ = crc8_dvb_s2(crc_, byte);
        if (data_count_ == size_) {
            stage_ = Stage::Checksum;
        }
        return false;
    case Stage::Checksum:
        stage_ = Stage::Dollar;
        if (byte != crc_) {
            ++errors_;
            return false;
        }
        packet_.direction = static_cast<MspDirection>(direction_);
        packet_.message = static_cast<std::uint16_t>(header_[1] | (header_[2] << 8U));
        packet_.data = std::span<const std::uint8_t>{data_}.first(size_);
        return true;
    }
    return false;
}

// Called on a byte that broke the packet being read: it may be the start of the next one.
void MspParser::restart(std::uint8_t byte) noexcept {
    stage_ = byte == '$' ? Stage::X : Stage::Dollar;
}

} // namespace proto
