// The Lucid's battery voltage (hal/battery.hpp), read with the chip's converter (hal/adc.hpp).
//
// The battery reaches pin PC0 through a divider on the board that leaves an eleventh of it
// (board::kBatteryVoltageScale), so a 6S pack's 25.2 V is 2.3 V at the pin, inside the 3.3 V the
// chip can measure.
//
// A reading every 10 ms, started on one pass of the main loop and collected on a later one: the
// loop never waits for the converter (fw::BatteryReadings, which also says what becomes of a
// reading that doesn't come). Every hundredth reading is of the chip's own reference voltage
// instead, which says what the chip's supply is: a reading is a share of that supply, so the
// supply's exact voltage is part of every answer. It is a regulator's 3.3 V, and they differ by
// a per cent or two from one board to the next.

#include "hal/battery.hpp"
#include "board.hpp"
#include "hal/adc.hpp"
#include "hal/gpio.hpp"

#include <fw/battery.hpp>

#include <cstdint>
#include <optional>

namespace hal {
namespace {

// How many readings of the reference init() takes, to start with a steady figure.
constexpr int kFirstReadings = 8;

Adc g_adc;

// The chip's converter as fw::BatteryReadings asks for it.
class Converter final : public fw::BatteryConverter {
public:
    bool start(Input input) override {
        input_ = input;
        return g_adc.start(input == Input::Reference ? Adc::reference()
                                                     : board::kBatteryVoltageInput);
    }
    std::optional<float> result() override {
        const auto counts = g_adc.result();
        if (!counts) {
            return std::nullopt;
        }
        return input_ == Input::Reference ? Adc::supply_volts(*counts)
                                          : static_cast<float>(*counts) / kAdcFullScale;
    }
    void abandon() override {
        g_adc.abandon();
    }

private:
    Input input_{Input::Battery};
};

Converter g_converter;
fw::BatteryReadings g_readings{g_converter, board::kBatteryVoltageScale};
// The converter started, and measured a supply near 3.3 V.
bool g_working = false;

} // namespace

bool Battery::init() noexcept {
    g_working = false;
    g_readings.reset();
    gpio_analog(board::kBatteryVoltage);
    if (!g_adc.init()) {
        return false;
    }
    for (int i = 0; i < kFirstReadings; ++i) {
        const auto reference = g_adc.read(Adc::reference());
        if (!reference) {
            return false;
        }
        g_readings.add_supply(Adc::supply_volts(*reference));
    }
    // A supply that isn't near 3.3 V means the converter isn't measuring: better no voltage
    // than a wrong one.
    g_working = g_readings.supply_volts().has_value();
    return g_working;
}

void Battery::poll(std::uint32_t now_ms) noexcept {
    if (g_working) {
        g_readings.poll(now_ms);
    }
}

std::uint16_t Battery::millivolts() const noexcept {
    return g_working ? g_readings.millivolts() : 0;
}

} // namespace hal
