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

// Erases the settings' sector and writes `bytes` at its start. Takes one to two seconds, and on
// the F4 the CPU can't run code from flash meanwhile: only while the motors are stopped. Returns
// false if the flash reported an error or `bytes` don't read back.
bool settings_flash_write(std::span<const std::uint8_t> bytes) noexcept;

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
