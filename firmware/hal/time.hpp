// Time since start-up. A free-running 32-bit timer counts microseconds (it wraps after about 71
// minutes, so always subtract two readings rather than compare them), and a 1 kHz tick interrupt
// keeps a count of milliseconds from it (which wraps after 49 days).
#pragma once

#include <cstdint>

namespace hal {

// Starts both counters. Call after the clocks are set up.
void time_init() noexcept;

[[nodiscard]] std::uint32_t millis() noexcept;
[[nodiscard]] std::uint32_t micros() noexcept;

// The CPU's cycle counter, for timing short stretches of code.
[[nodiscard]] std::uint32_t cycles() noexcept;
[[nodiscard]] std::uint32_t cpu_hz() noexcept;

void delay_us(std::uint32_t us) noexcept;
void delay_ms(std::uint32_t ms) noexcept;

// A function the SysTick interrupt calls every millisecond, or nullptr for none.
using TickCallback = void (*)();
void set_tick_callback(TickCallback callback) noexcept;

} // namespace hal
