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

// What the pack's voltage tells the pilot, worked out as Betaflight does with its defaults
// (sensors/battery.c): whether a pack is plugged in, how many cells it has, and how much is
// left. For the battery telemetry the radio shows. The voltage is smoothed more than
// BatteryMeter's: through a low-pass filter at 1/3 Hz (Betaflight's vbat_display_lpf_period, 3
// s), which takes about half a second to follow a change, so that a punch-out's sag doesn't read
// as an empty pack.
class BatteryGauge {
public:
    static constexpr std::uint32_t kCellFullMv = 4300;   // vbatmaxcellvoltage
    static constexpr std::uint32_t kCellEmptyMv = 3300;  // vbatmincellvoltage
    static constexpr std::uint32_t kNotPresentMv = 3000; // vbatnotpresentcellvoltage
    static constexpr std::uint8_t kMostCells = 8;        // MAX_AUTO_DETECT_CELL_COUNT
    static constexpr float kCutoffHz = 1.0F / 3.0F;
    // A pack is counted, or found gone, only once the smoothed voltage has stayed within this
    // much for this long: so not while it is still climbing after being plugged in
    // (sensors/voltage.c, VOLTAGE_STABLE_MAX_DELTA and its ten 100 ms checks).
    static constexpr float kSteadyMv = 100.0F;
    static constexpr std::uint32_t kSteadyMs = 1000;

    // Takes the pack's voltage, BatteryMeter's, at now_ms. 0, for a board that hasn't measured
    // yet or can't, is left out.
    void update(std::uint16_t pack_mv, std::uint32_t now_ms) noexcept;

    // The smoothed voltage, in millivolts: 0 until the first reading.
    [[nodiscard]] std::uint32_t millivolts() const noexcept;
    // The cells counted when the pack was found: its voltage over 4.3 V, plus one, as Betaflight
    // counts them. 0 with no pack, as on USB alone, when the pin reads a volt or two.
    [[nodiscard]] std::uint8_t cells() const noexcept;
    // What is left, 0 to 100: where the voltage is between 3.3 and 4.3 V a cell. 0 with no pack.
    [[nodiscard]] std::uint8_t percent() const noexcept;

private:
    float mv_{};
    bool any_{};
    std::uint32_t last_ms_{};
    float steady_mv_{};
    std::uint32_t steady_since_ms_{};
    std::uint8_t cells_{};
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
