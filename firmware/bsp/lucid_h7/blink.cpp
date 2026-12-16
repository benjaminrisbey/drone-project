// The Lucid H7's first program, step 1 of the plan (docs/firmware/5-lucid-h7.md): it runs the
// clock set-up (board.cpp) and the first two chip drivers (gpio.cpp and time.cpp), and shows the
// result on the board's two LEDs, since there is no serial port yet.
//
//   cmake --preset firmware-lucid-debug
//   cmake --build --preset firmware-lucid-debug
//
// The wiki's page says how to get it onto the board, over USB or over SWD.
//
// Blue: half a second on, half a second off, timed by millis(). Count a minute of it against a
// stopwatch: 60 blinks.
//
// Green: lit if the clocks came up as planned. If not, it flashes a number every two seconds:
//
//   1 flash    the crystal didn't start: the chip is running from its internal oscillator
//   2 flashes  the CPU isn't at 400 MHz: the regulator or the PLL didn't come up
//   3 flashes  the CPU's cycle counter and the microsecond timer disagree about how long
//              100 ms is: one of the clock dividers isn't what time.cpp thinks it is
//
// Nothing here touches the motor pins. Even so: propellers off.

#include "board.hpp"
#include "hal/gpio.hpp"
#include "hal/time.hpp"

#include <cstdint>

namespace {

// How many times the green LED flashes: 0 for "all as planned".
std::uint32_t clock_problem() noexcept {
    if (!board::clock_from_hse()) {
        return 1;
    }
    if (hal::cpu_hz() != board::kCpuHz) {
        return 2;
    }

    // Both counters run from the same PLL, so this can't tell whether a second is a second (the
    // stopwatch does that), only whether the dividers between the two are what the code assumes.
    constexpr std::uint32_t kWindowUs = 100'000;
    const std::uint32_t start_us = hal::micros();
    const std::uint32_t start_cycles = hal::cycles();
    while (hal::micros() - start_us < kWindowUs) {
    }
    const std::uint32_t counted = hal::cycles() - start_cycles;
    const std::uint32_t expected = hal::cpu_hz() / (1'000'000U / kWindowUs);
    const std::uint32_t difference = counted > expected ? counted - expected : expected - counted;
    if (difference > expected / 100U) {
        return 3;
    }
    return 0;
}

void led(hal::Pin pin, bool on) noexcept {
    hal::gpio_write(pin, on == board::kLedOnHigh);
}

} // namespace

int main() {
    board::init();
    hal::time_init();
    hal::gpio_output(board::kLed, !board::kLedOnHigh);
    hal::gpio_output(board::kLedGreen, !board::kLedOnHigh);

    const std::uint32_t problem = clock_problem();

    for (;;) {
        const std::uint32_t now = hal::millis();
        led(board::kLed, (now % 1000U) < 500U);

        // A flash is 100 ms on, and the next starts 300 ms after it did.
        const std::uint32_t phase = now % 2000U;
        led(board::kLedGreen, problem == 0 || (phase < problem * 300U && (phase % 300U) < 100U));
    }
}
