// Odds and ends of the chip: pin interrupts, the settings' flash sector, restarting.
#pragma once

#include "hal/gpio.hpp"

#include <cstdint>
#include <span>

namespace hal {

// Calls `callback` from an interrupt on every rising (or falling) edge of `pin`. Lower
// `priority` numbers interrupt higher ones. Returns false if the pin's line is already taken.
using EdgeCallback = void (*)();
bool exti_enable(Pin pin, bool rising, EdgeCallback callback, std::uint8_t priority) noexcept;

// The flash sector kept for the settings, as it reads now. Empty if the chip can't read it: the
// H7's flash refuses to hand over bits that don't match their error-correcting code, which a
// save cut short by a power cut can leave. The next write mends that.
[[nodiscard]] std::span<const std::uint8_t> settings_flash() noexcept;

// Erases the settings' sector and writes `bytes` at its start. Takes one to two seconds: only
// while the motors are stopped. Returns false if the flash reported an error or `bytes` don't
// read back. It feeds the watchdog while it waits for the flash.
bool settings_flash_write(std::span<const std::uint8_t> bytes) noexcept;

// The chip's own watchdog, which runs from a clock of its own: once started it restarts the
// chip unless it is fed at least every `timeout_ms` (1 to 4095), and nothing but a restart stops
// it. It stands still while a debugger has the CPU stopped. Doesn't wait for the timeout to take
// hold: for the first few tens of milliseconds the watchdog may still allow longer.
void watchdog_start(std::uint32_t timeout_ms) noexcept;
// Starts its count again. Does nothing if it isn't running.
void watchdog_feed() noexcept;

[[noreturn]] void system_reset() noexcept;

// Interrupts off for as long as it lives, then back to how they were: for reading two variables
// an interrupt handler writes, as one. Keep it to a few instructions. Every Cortex-M has PRIMASK.
class CriticalSection {
public:
    CriticalSection() noexcept {
        asm volatile("mrs %0, primask" : "=r"(primask_)::"memory");
        asm volatile("cpsid i" ::: "memory");
    }
    ~CriticalSection() {
        asm volatile("msr primask, %0" ::"r"(primask_) : "memory");
    }
    CriticalSection(const CriticalSection&) = delete;
    CriticalSection& operator=(const CriticalSection&) = delete;
    CriticalSection(CriticalSection&&) = delete;
    CriticalSection& operator=(CriticalSection&&) = delete;

private:
    std::uint32_t primask_{};
};

} // namespace hal
