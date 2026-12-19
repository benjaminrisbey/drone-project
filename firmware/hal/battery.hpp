// The battery's voltage. How it is measured is the board's business (which pin, through what
// divider, with which of the chip's converters), so each board implements this in its own folder
// (bsp/<board>/battery.cpp), as it does the motors. A board that can't measure its battery has
// one that always says 0.
//
// A board has one battery, so every Battery is the same one.
#pragma once

#include <cstdint>

namespace hal {

class Battery {
public:
    // Starts whatever measures it. Returns false if that didn't start, or if the board has
    // nothing that can: millivolts() then stays 0.
    bool init() noexcept;

    // Call on every pass of the main loop. It never waits: now and then it asks for a reading,
    // and it collects it on a later pass.
    void poll(std::uint32_t now_ms) noexcept;

    // The pack's voltage in millivolts, smoothed. 0 if the board can't measure it, hasn't yet,
    // or has had no reading for half a second: it comes back when the readings do.
    [[nodiscard]] std::uint16_t millivolts() const noexcept;
};

} // namespace hal
