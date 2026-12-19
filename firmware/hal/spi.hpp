// SPI: a bus driven by the chip, and a device on it with its own chip-select pin. Transfers wait
// until done: an IMU read is 15 bytes, about 20 us at the 6.25 MHz the Lucid's IMU bus runs at,
// shorter than handing it to DMA.
#pragma once

#include "hal/gpio.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace hal {

struct SpiConfig {
    std::uint8_t index{}; // 1 for SPI1, ...
    Pin sck{};
    Pin miso{};
    Pin mosi{};
    std::uint8_t af{};
};

class SpiBus {
public:
    // Sets the bus up in mode 3 (clock idles high, data read on the rising edge), which both of
    // our IMUs accept, at a slow clock. Returns false for a bus the chip doesn't have.
    bool init(const SpiConfig& cfg) noexcept;

    // Sets the fastest clock that is no faster than `max_hz`.
    void set_clock(std::uint32_t max_hz) noexcept;

    // Sends tx while receiving into rx, the same number of bytes (the shorter of the two).
    // Returns false if the bus stopped responding.
    bool transfer(std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) noexcept;

private:
    std::uintptr_t regs_{};
    std::uint32_t kernel_hz_{}; // the clock the bus's divider divides
};

// One chip on a bus. Register reads set the top bit of the address, the convention of both IMUs.
class SpiDevice {
public:
    SpiDevice(SpiBus& bus, Pin cs) noexcept : bus_{bus}, cs_{cs} {}

    // Makes the chip-select an output, deselected.
    void init() noexcept;

    // The clock this chip can take; set before each transfer, since the bus may be shared.
    void set_max_hz(std::uint32_t hz) noexcept {
        max_hz_ = hz;
    }

    bool write_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    [[nodiscard]] std::uint8_t read_reg(std::uint8_t reg) noexcept;
    // Reads out.size() registers from `reg` onwards in one transfer.
    bool read_regs(std::uint8_t reg, std::span<std::uint8_t> out) noexcept;

private:
    SpiBus& bus_;
    Pin cs_;
    std::uint32_t max_hz_{1'000'000};
};

} // namespace hal
