// Pins. The F4 and the H7 have the same GPIO registers, so this interface fits both of our chips;
// each chip's folder (chip/<family>/gpio.cpp) knows where its ports are and how to clock them.
#pragma once

#include <cstdint>

namespace hal {

enum class Port : std::uint8_t { A, B, C, D, E, F, G, H, I, J, K };

struct Pin {
    Port port{Port::A};
    std::uint8_t number{}; // 0 .. 15
};

enum class Pull : std::uint8_t { None, Up, Down };

// A push-pull output, starting at `high`.
void gpio_output(Pin pin, bool high = false) noexcept;
void gpio_input(Pin pin, Pull pull = Pull::None) noexcept;
// Handed to a peripheral (UART, SPI, timer) through alternate function `af`, the fastest edges.
void gpio_alternate(Pin pin, std::uint8_t af, Pull pull = Pull::None) noexcept;
// For the ADC.
void gpio_analog(Pin pin) noexcept;

void gpio_write(Pin pin, bool high) noexcept;
void gpio_toggle(Pin pin) noexcept;
[[nodiscard]] bool gpio_read(Pin pin) noexcept;

} // namespace hal
