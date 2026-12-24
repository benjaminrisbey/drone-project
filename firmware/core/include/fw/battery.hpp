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
//
// BatteryReadings is what asks for the readings, one every 10 ms, and never waits for one. A
// reading that doesn't come is given up and the next asked for, for as long as it takes: a
// converter that was late once isn't left for dead. While no reading has come for half a
// second the voltage is 0, "not measured", not the last one that did come.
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

    // Counts the cells from the voltage, as Betaflight does by default: see cells().
    constexpr BatteryGauge() noexcept = default;
    // For a quad that always flies the same size of pack: `pack_cells` is its cells, and none are
    // counted (Betaflight's force_battery_cell_count). 0 counts them.
    explicit constexpr BatteryGauge(std::uint8_t pack_cells) noexcept : pack_cells_{pack_cells} {}

    // Takes the pack's voltage, BatteryReadings', at now_ms. 0 is "not measured": on a board
    // that can't, before the first reading, and while the readings have stopped. The voltage
    // and what is left are then 0 too, so the radio shows no voltage, not the last one there
    // was. The cells are kept: when the readings come back it is the same pack.
    void update(std::uint16_t pack_mv, std::uint32_t now_ms) noexcept;

    // The smoothed voltage, in millivolts: 0 until the first reading.
    [[nodiscard]] std::uint32_t millivolts() const noexcept;
    // The pack's cells, once one has been found: the number the gauge was told, or else counted
    // then, as its voltage over 4.3 V, plus one, which is how Betaflight counts them. 0 with no
    // pack, as on USB alone, when the pin reads a volt or two.
    //
    // Counting is only right for a pack that goes in nearly full. A 6-cell pack plugged in at
    // 21.4 V or less (3.57 V a cell: one already flown) counts as 5 cells, and percent() then
    // says 98 where 26 is right, and still 66 with the pack empty. So a board that knows its
    // pack says so.
    [[nodiscard]] std::uint8_t cells() const noexcept;
    // What is left, 0 to 100: where the voltage is between 3.3 and 4.3 V a cell. 0 with no pack.
    [[nodiscard]] std::uint8_t percent() const noexcept;

private:
    float mv_{};
    bool any_{};
    std::uint32_t last_ms_{};
    float steady_mv_{};
    std::uint32_t steady_since_ms_{};
    std::uint8_t pack_cells_{}; // what it was told: 0 to count them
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

// The chip's converter as BatteryReadings uses it: the board's, behind this (hal/battery.hpp),
// or a pretend one in the tests.
class BatteryConverter {
public:
    enum class Input : std::uint8_t {
        Battery,   // the battery's pin
        Reference, // the chip's own reference voltage, which says what its supply is
    };

    BatteryConverter(const BatteryConverter&) = delete;
    BatteryConverter& operator=(const BatteryConverter&) = delete;
    BatteryConverter(BatteryConverter&&) = delete;
    BatteryConverter& operator=(BatteryConverter&&) = delete;

    // Begins a reading and returns at once. False if it couldn't: nothing was begun.
    virtual bool start(Input input) = 0;
    // The reading start() began, once it is finished, and until then nothing. Each is given
    // once. Of the battery's pin: its voltage as a share of the supply, 0 .. 1. Of the
    // reference: the supply, in volts.
    virtual std::optional<float> result() = 0;
    // Gives up the reading start() began, without waiting. start() may refuse until the
    // converter has let go of it.
    virtual void abandon() = 0;

protected:
    BatteryConverter() = default;
    ~BatteryConverter() = default;
};

class BatteryReadings {
public:
    static constexpr std::uint32_t kEveryMs = 10;
    // One reading in this many is of the reference: once a second.
    static constexpr std::uint32_t kReferenceEvery = 100;
    // A reading takes about 35 us. One that hasn't come after this long is given up.
    static constexpr std::uint32_t kGiveUpMs = 100;
    // With no reading of the battery for this long, the voltage is 0 until one comes.
    static constexpr std::uint32_t kStaleMs = 500;

    // `scale` is BatteryMeter's.
    BatteryReadings(BatteryConverter& converter, float scale) noexcept
        : converter_{converter}, scale_{scale}, meter_{scale} {}

    // As new: no readings, no supply.
    void reset() noexcept;

    // A measurement of the supply taken some other way, in volts: the ones a board waits for
    // as it starts, so that the first reading of the battery has a supply to go with.
    void add_supply(float volts) noexcept {
        supply_.add(volts);
    }
    [[nodiscard]] std::optional<float> supply_volts() const noexcept {
        return supply_.volts();
    }

    // Call on every pass of the main loop. It never waits: it asks for a reading, collects it
    // on a later pass, or gives it up.
    void poll(std::uint32_t now_ms) noexcept;

    // The pack's voltage in millivolts, smoothed. 0 until the first reading, and while none
    // has come for kStaleMs.
    [[nodiscard]] std::uint16_t millivolts() const noexcept {
        return fresh_ ? meter_.millivolts() : std::uint16_t{0};
    }

    // Readings that never came, or that the converter wouldn't begin: for the tests, and a
    // debugger.
    [[nodiscard]] std::uint32_t failed() const noexcept {
        return failed_;
    }

private:
    BatteryConverter& converter_;
    float scale_;
    BatteryMeter meter_;
    SupplyMeter supply_;
    std::optional<BatteryConverter::Input> reading_; // the one asked for and not yet collected
    std::uint32_t asked_ms_{};                       // when a reading was last asked for
    std::uint32_t last_ms_{};                        // when the battery's was last collected
    std::uint32_t count_{};
    std::uint32_t failed_{};
    bool fresh_{};
};

} // namespace fw
