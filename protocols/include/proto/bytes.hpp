// Little-endian numbers and length-prefixed text in and out of a byte buffer, for the messages on
// the settings link. Both classes work on a buffer they don't own and never write or read past
// its end: once something doesn't fit, `ok()` turns false and stays false.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace proto {

class ByteWriter {
public:
    explicit ByteWriter(std::span<std::uint8_t> buffer) noexcept : buffer_{buffer} {}

    void u8(std::uint8_t value) noexcept {
        if (size_ < buffer_.size()) {
            buffer_[size_++] = value;
        } else {
            ok_ = false;
        }
    }
    void u16(std::uint16_t value) noexcept {
        u8(static_cast<std::uint8_t>(value));
        u8(static_cast<std::uint8_t>(value >> 8U));
    }
    void u32(std::uint32_t value) noexcept {
        u16(static_cast<std::uint16_t>(value));
        u16(static_cast<std::uint16_t>(value >> 16U));
    }
    void i16(std::int16_t value) noexcept {
        u16(static_cast<std::uint16_t>(value));
    }
    void f32(float value) noexcept {
        u32(std::bit_cast<std::uint32_t>(value));
    }

    // A length byte, then the characters. Text longer than 255 characters is cut short.
    void text(std::string_view value) noexcept {
        const std::size_t length = value.size() < 255 ? value.size() : 255;
        u8(static_cast<std::uint8_t>(length));
        for (std::size_t i = 0; i < length; ++i) {
            u8(static_cast<std::uint8_t>(value[i]));
        }
    }

    [[nodiscard]] std::size_t size() const noexcept {
        return size_;
    }
    [[nodiscard]] bool ok() const noexcept {
        return ok_;
    }
    [[nodiscard]] std::span<const std::uint8_t> written() const noexcept {
        return buffer_.first(size_);
    }

private:
    std::span<std::uint8_t> buffer_;
    std::size_t size_{};
    bool ok_{true};
};

class ByteReader {
public:
    explicit ByteReader(std::span<const std::uint8_t> buffer) noexcept : buffer_{buffer} {}

    std::uint8_t u8() noexcept {
        if (pos_ < buffer_.size()) {
            return buffer_[pos_++];
        }
        ok_ = false;
        return 0;
    }
    std::uint16_t u16() noexcept {
        const auto low = u8();
        const auto high = u8();
        return static_cast<std::uint16_t>(low | (high << 8U));
    }
    std::uint32_t u32() noexcept {
        const std::uint32_t low = u16();
        const std::uint32_t high = u16();
        return low | (high << 16U);
    }
    float f32() noexcept {
        return std::bit_cast<float>(u32());
    }

    [[nodiscard]] bool ok() const noexcept {
        return ok_;
    }
    [[nodiscard]] std::size_t remaining() const noexcept {
        return buffer_.size() - pos_;
    }

private:
    std::span<const std::uint8_t> buffer_;
    std::size_t pos_{};
    bool ok_{true};
};

} // namespace proto
