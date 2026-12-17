// The Lucid's battery voltage (hal/battery.hpp), read with the chip's converter (hal/adc.hpp).
//
// The battery reaches pin PC0 through a divider on the board that leaves an eleventh of it
// (board::kBatteryVoltageScale), so a 6S pack's 25.2 V is 2.3 V at the pin, inside the 3.3 V the
// chip can measure.
//
// A reading every 10 ms, started on one pass of the main loop and collected on a later one: the
// loop never waits for the converter. Every hundredth reading is of the chip's own reference
// voltage instead, which says what the chip's supply is: a reading is a share of that supply,
// so the supply's exact voltage is part of every answer. It is a regulator's 3.3 V, and they
// differ by a per cent or two from one board to the next.

#include "hal/battery.hpp"
#include "board.hpp"
#include "hal/adc.hpp"
#include "hal/gpio.hpp"

#include <fw/battery.hpp>

#include <cstdint>

namespace hal {
namespace {

constexpr std::uint32_t kEveryMs = 10;
// One reading in this many is of the reference: once a second.
constexpr std::uint32_t kReferenceEvery = 100;
// A reading takes about 35 us. One that hasn't come after this long never will.
constexpr std::uint32_t kGiveUpMs = 100;
// How many readings of the reference init() takes, to start with a steady figure.
constexpr int kFirstReadings = 8;

enum class Reading : std::uint8_t { None, Battery, Reference };

Adc g_adc;
fw::BatteryMeter g_meter{board::kBatteryVoltageScale};
fw::SupplyMeter g_supply;
Reading g_reading = Reading::None;
std::uint32_t g_started_ms = 0;
std::uint32_t g_count = 0;
bool g_working = false;

} // namespace

bool Battery::init() noexcept {
    g_working = false;
    g_reading = Reading::None;
    g_meter = fw::BatteryMeter{board::kBatteryVoltageScale};
    g_supply = fw::SupplyMeter{};
    g_started_ms = 0;
    g_count = 0;
    gpio_analog(board::kBatteryVoltage);
    if (!g_adc.init()) {
        return false;
    }
    for (int i = 0; i < kFirstReadings; ++i) {
        const auto reference = g_adc.read(Adc::reference());
        if (!reference) {
            return false;
        }
        g_supply.add(Adc::supply_volts(*reference));
    }
    // A supply that isn't near 3.3 V means the converter isn't measuring: better no voltage
    // than a wrong one.
    g_working = g_supply.volts().has_value();
    return g_working;
}

void Battery::poll(std::uint32_t now_ms) noexcept {
    if (!g_working) {
        return;
    }
    if (g_reading != Reading::None) {
        const auto counts = g_adc.result();
        if (!counts) {
            // Not finished yet, which is as it should be for the 35 us a reading takes.
            if (now_ms - g_started_ms > kGiveUpMs) {
                g_working = false;
            }
            return;
        }
        if (g_reading == Reading::Reference) {
            g_supply.add(Adc::supply_volts(*counts));
        } else if (const auto supply = g_supply.volts()) {
            g_meter.add(static_cast<float>(*counts) / kAdcFullScale * *supply);
        }
        g_reading = Reading::None;
        return;
    }
    if (now_ms - g_started_ms < kEveryMs) {
        return;
    }
    const bool reference = (g_count % kReferenceEvery) == kReferenceEvery - 1U;
    if (g_adc.start(reference ? Adc::reference() : board::kBatteryVoltageInput)) {
        g_reading = reference ? Reading::Reference : Reading::Battery;
        g_started_ms = now_ms;
        ++g_count;
    } else {
        g_working = false;
    }
}

std::uint16_t Battery::millivolts() const noexcept {
    return g_working ? g_meter.millivolts() : 0;
}

} // namespace hal
