// A chip on an SPI bus: the same for every STM32, since it only uses SpiBus and a GPIO.

#include "hal/spi.hpp"

#include <array>

namespace hal {

namespace {

constexpr std::uint8_t kReadBit = 0x80;
constexpr std::size_t kMaxBurst = 32;

} // namespace

void SpiDevice::init() noexcept {
    gpio_output(cs_, true);
}

bool SpiDevice::write_reg(std::uint8_t reg, std::uint8_t value) noexcept {
    const std::array<std::uint8_t, 2> tx{static_cast<std::uint8_t>(reg & ~kReadBit), value};
    std::array<std::uint8_t, 2> rx{};
    bus_.set_clock(max_hz_);
    gpio_write(cs_, false);
    const bool ok = bus_.transfer(tx, rx);
    gpio_write(cs_, true);
    return ok;
}

std::uint8_t SpiDevice::read_reg(std::uint8_t reg) noexcept {
    std::array<std::uint8_t, 1> value{};
    (void)read_regs(reg, value);
    return value[0];
}

bool SpiDevice::read_regs(std::uint8_t reg, std::span<std::uint8_t> out) noexcept {
    if (out.size() > kMaxBurst) {
        return false;
    }
    // The address byte, then one dummy byte per register to clock the data out.
    std::array<std::uint8_t, kMaxBurst + 1> tx{};
    std::array<std::uint8_t, kMaxBurst + 1> rx{};
    tx[0] = reg | kReadBit;
    const std::size_t count = out.size() + 1;
    bus_.set_clock(max_hz_);
    gpio_write(cs_, false);
    const bool ok = bus_.transfer(std::span{tx}.first(count), std::span{rx}.first(count));
    gpio_write(cs_, true);
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = rx[i + 1];
    }
    return ok;
}

} // namespace hal
