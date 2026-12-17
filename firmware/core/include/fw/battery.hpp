// The pack's voltage, worked out from readings of the board's battery pin
// (docs/firmware/5-lucid-h7.md, "Step 7").
//
// The pin sees the battery through a divider, which brings the pack's voltage down to what the
// chip can measure, so each reading is multiplied back up by the board's scale. The readings are
// smoothed: one sample of a pack that motors are drawing from is noisy, and the number is for a
// person to read.
//
// A reading of the pin is a share of the chip's own supply, so the supply's voltage is part of
// every answer. SupplyMeter keeps that, from readings the chip takes of itself.
#pragma once

#include <cstdint>
#include <optional>

namespace fw {

class BatteryMeter {
public:
    // How much of each new reading goes into the smoothed voltage; the rest is what it was. An
    // eighth settles in about thirty readings, a third of a second at a reading every 10 ms.
    static constexpr float kNewShare = 0.125F;

    // `scale` is how many volts the battery has for each volt at the pin: 11 for a divider that
    // leaves an eleventh.
    explicit constexpr BatteryMeter(float scale) noexcept : scale_{scale} {}

    // Takes one reading of the pin, in volts. The first is taken whole, so the voltage doesn't
    // climb up from 0. One that isn't a number, or is below 0, is dropped.
    void add(float pin_volts) noexcept;

    // The pack's voltage in millivolts, to the nearest one: 0 until the first reading, and at
    // most 65 535, which is what the live data's field holds.
    [[nodiscard]] std::uint16_t millivolts() const noexcept;

private:
    float scale_;
    float volts_{};
    bool any_{};
};

// The chip's analog supply, from the chip's own measurements of it. Smoothed as the battery is,
// and only believed near the 3.3 V it is meant to be: a measurement far from that says the
// converter is wrong, not the supply, and a battery voltage worked out from it would be wrong
// by as much.
class SupplyMeter {
public:
    static constexpr float kLeast = 3.0F;
    static constexpr float kMost = 3.6F;
    static constexpr float kNewShare = 0.125F;

    // Takes one measurement, in volts. One outside kLeast .. kMost, or that isn't a number, is
    // dropped.
    void add(float volts) noexcept;

    // The supply's voltage: nothing until a measurement has been taken.
    [[nodiscard]] std::optional<float> volts() const noexcept;

private:
    float volts_{};
    bool any_{};
};

} // namespace fw
