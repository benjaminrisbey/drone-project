// The chip's analog-to-digital converter: it measures a voltage, on a pin or on one of two things
// inside the chip, as a share of the chip's own analog supply.
//
// A reading is a count from 0 (0 V) to kAdcFullScale (the supply's voltage, about 3.3 V). What
// the supply is exactly, the converter can find out for itself: the chip has a reference voltage
// inside it that doesn't move with the supply, and a reading of that the factory took at a known
// supply is stored in the chip. Read the reference, and supply_volts() gives the supply now.
//
// Not every chip family has this driver: a board that measures something names it in
// BOARD_CHIP_EXTRAS (bsp/<board>/board.cmake). A chip has one converter as far as this goes, so
// every Adc is the same one.
#pragma once

#include <cstdint>
#include <optional>

namespace hal {

// What a reading is out of.
inline constexpr float kAdcFullScale = 65535.0F;

// One of the converter's inputs, by the number the chip gives it. Which pin is which input is in
// the chip's datasheet, so a board says both (board.hpp).
struct AdcInput {
    std::uint8_t channel{};
};

class Adc {
public:
    // The two inputs inside the chip: its reference voltage and its temperature sensor.
    [[nodiscard]] static AdcInput reference() noexcept;
    [[nodiscard]] static AdcInput temperature() noexcept;

    // Powers the converter, gives it a clock and has it calibrate itself, which takes about 7 ms.
    // False if any of that didn't happen in the time it should take; nothing else works then.
    // Pins it will read must be set to analog (hal::gpio_analog) by whoever asks.
    bool init() noexcept;

    // Starts a reading of `input` and returns at once. False if the converter isn't running, the
    // input isn't one it has, or the reading before hasn't been taken.
    bool start(AdcInput input) noexcept;

    // The reading start() began, once it is finished; until then, nothing. Each is given once.
    [[nodiscard]] std::optional<std::uint16_t> result() noexcept;

    // Gives up the reading start() began, without waiting: the converter is told to stop it,
    // and start() refuses until it has. Nothing to do if no reading is going.
    void abandon() noexcept;

    // Both of those, waiting between them: about 35 us. Nothing if start() refused, or the
    // reading hasn't finished after 1 ms: it is then stopped, which can take as long again.
    [[nodiscard]] std::optional<std::uint16_t> read(AdcInput input) noexcept;

    // The supply's voltage, from a reading of reference(). 0 if the reading is 0.
    [[nodiscard]] static float supply_volts(std::uint16_t reference) noexcept;

    // The chip's temperature in degrees Celsius, from a reading of temperature() and the supply's
    // voltage when it was taken. Good to a few degrees.
    [[nodiscard]] static float temperature_c(std::uint16_t reading, float supply_volts) noexcept;

    // The converter's own clock, in Hz: 0 until init() has set it.
    [[nodiscard]] static std::uint32_t clock_hz() noexcept;
};

} // namespace hal
