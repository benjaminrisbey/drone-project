// Odds and ends of the chip: pin interrupts, the settings' flash sector, restarting.
#pragma once

#include "hal/gpio.hpp"

#include <fw/start_up.hpp>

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

// Storing settings: the sector is erased, `bytes` are written at its start, and all of it is
// read back. That takes one to two seconds, nearly all of it the erase, and the chip goes on
// running the program meanwhile. So it is done in steps, none of which waits for the flash:
// begin it, then step it, each time round the loop, until it says how it ended.
enum class FlashSave : std::uint8_t {
    Idle,   // no save is under way
    Busy,   // one is: step it again
    Stored, // it ended well: the sector holds `bytes` and nothing else
    Failed, // the flash reported an error, took too long, or didn't read back as written
};
// Starts a save. `bytes` must stay as they are until it ends: they are read from as it goes.
// Returns false, having changed nothing, if a save is already under way, `bytes` are more than
// the sector holds, or the flash wouldn't unlock.
[[nodiscard]] bool settings_flash_begin(std::span<const std::uint8_t> bytes) noexcept;
// Moves the save on by one step, a tenth of a millisecond or so at the most. Stored and Failed
// are each given once: after either, no save is under way.
[[nodiscard]] FlashSave settings_flash_step() noexcept;

// A whole save, waiting for it: one to two seconds with nothing else done, and no watchdog fed.
// For the self-test, which runs no loop. Returns true if it was stored.
bool settings_flash_write(std::span<const std::uint8_t> bytes) noexcept;

// The chip's own watchdog, which runs from a clock of its own: once started it restarts the
// chip unless it is fed at least every `timeout_ms` (1 to 4095), and nothing but a restart stops
// it. It stands still while a debugger has the CPU stopped. Doesn't wait for the timeout to take
// hold: for the first few tens of milliseconds the watchdog may still allow longer.
void watchdog_start(std::uint32_t timeout_ms) noexcept;
// Starts its count again. Does nothing if it isn't running.
void watchdog_feed() noexcept;

[[noreturn]] void system_reset() noexcept;

// Why the chip last restarted, as the chip noted it. Taking it clears the chip's note, so the
// next start tells only of its own reset: call it once, at start-up.
[[nodiscard]] fw::ResetCause take_reset_cause() noexcept;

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
