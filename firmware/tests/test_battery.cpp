// The pack's voltage from the battery pin's readings (fw/battery.hpp).

#include <fw/battery.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

TEST_CASE("The battery reads 0 until its first reading") {
    const fw::BatteryMeter meter{11.0F};
    CHECK(meter.millivolts() == 0);
}

TEST_CASE("The first reading is taken whole, multiplied by the board's scale") {
    fw::BatteryMeter meter{11.0F};
    meter.add(1.5F); // a 4S pack at 16.5 V, through a divider that leaves an eleventh
    CHECK(meter.millivolts() == 16500);
}

TEST_CASE("Later readings move the voltage an eighth of the way each") {
    fw::BatteryMeter meter{10.0F};
    meter.add(1.0F); // 10 V
    meter.add(1.8F); // 18 V: an eighth of the 8 V between
    CHECK(meter.millivolts() == 11000);
    meter.add(1.8F); // and an eighth of the 7 V left
    CHECK(meter.millivolts() == 11875);
}

TEST_CASE("The voltage settles on a steady reading, from above and from below") {
    fw::BatteryMeter rising{11.0F};
    fw::BatteryMeter falling{11.0F};
    rising.add(0.0F);
    falling.add(3.0F);
    for (int i = 0; i < 200; ++i) {
        rising.add(1.5F);
        falling.add(1.5F);
    }
    CHECK(rising.millivolts() == 16500);
    CHECK(falling.millivolts() == 16500);
}

TEST_CASE("A reading that isn't a voltage is dropped") {
    fw::BatteryMeter meter{11.0F};
    meter.add(std::numeric_limits<float>::quiet_NaN());
    meter.add(-0.1F);
    meter.add(std::numeric_limits<float>::infinity());
    CHECK(meter.millivolts() == 0);

    // And it doesn't count as the first: the next one is still taken whole.
    meter.add(1.0F);
    CHECK(meter.millivolts() == 11000);
    meter.add(std::numeric_limits<float>::quiet_NaN());
    meter.add(-1.0F);
    CHECK(meter.millivolts() == 11000);
}

TEST_CASE("The voltage is given to the nearest millivolt, and stops at what its field holds") {
    fw::BatteryMeter meter{1.0F};
    meter.add(1.2344F);
    CHECK(meter.millivolts() == 1234);
    fw::BatteryMeter up{1.0F};
    up.add(1.2346F);
    CHECK(up.millivolts() == 1235);

    fw::BatteryMeter high{100.0F};
    high.add(3.3F); // 330 V, more than 65.535
    CHECK(high.millivolts() == 65535);
}

TEST_CASE("The supply has no voltage until it is measured") {
    const fw::SupplyMeter supply;
    CHECK_FALSE(supply.volts().has_value());
}

TEST_CASE("The supply's first measurement is taken whole, and later ones an eighth each") {
    fw::SupplyMeter supply;
    supply.add(3.30F);
    REQUIRE(supply.volts().has_value());
    CHECK_THAT(*supply.volts(), Catch::Matchers::WithinAbs(3.30, 1e-6));
    supply.add(3.38F);
    CHECK_THAT(*supply.volts(), Catch::Matchers::WithinAbs(3.31, 1e-5));
}

TEST_CASE("A supply measurement far from 3.3 V is dropped") {
    fw::SupplyMeter supply;
    supply.add(0.0F);
    supply.add(2.99F);
    supply.add(3.61F);
    supply.add(std::numeric_limits<float>::quiet_NaN());
    supply.add(std::numeric_limits<float>::infinity());
    CHECK_FALSE(supply.volts().has_value());

    // The ends of what is believed are believed.
    supply.add(fw::SupplyMeter::kLeast);
    REQUIRE(supply.volts().has_value());
    CHECK_THAT(*supply.volts(), Catch::Matchers::WithinAbs(3.0, 1e-6));

    // And a wild one afterwards changes nothing.
    supply.add(5.0F);
    supply.add(-1.0F);
    CHECK_THAT(*supply.volts(), Catch::Matchers::WithinAbs(3.0, 1e-6));

    fw::SupplyMeter high;
    high.add(fw::SupplyMeter::kMost);
    CHECK(high.volts().has_value());
}

// ---------------------------------------------------------------------------
// BatteryGauge: Betaflight's cell count and percentage, for the radio
// ---------------------------------------------------------------------------

namespace {

// Feeds `mv` every 10 ms, as the battery is read, from `from_ms` up to `to_ms`.
void hold(fw::BatteryGauge& gauge, std::uint16_t mv, std::uint32_t from_ms, std::uint32_t to_ms) {
    for (std::uint32_t t = from_ms; t < to_ms; t += 10) {
        gauge.update(mv, t);
    }
}

} // namespace

TEST_CASE("Battery gauge: nothing until the first reading, which is taken whole") {
    fw::BatteryGauge gauge;
    CHECK(gauge.millivolts() == 0);
    gauge.update(0, 0); // a board that hasn't measured yet
    CHECK(gauge.millivolts() == 0);
    gauge.update(25000, 10);
    CHECK(gauge.millivolts() == 25000);
}

TEST_CASE("Battery gauge: a 6S pack is counted once its voltage has held for a second") {
    fw::BatteryGauge gauge;
    hold(gauge, 25000, 0, 900);
    CHECK(gauge.cells() == 0);
    CHECK(gauge.percent() == 0);
    hold(gauge, 25000, 900, 1100);
    CHECK(gauge.cells() == 6);
    // Between 6 x 3.3 = 19.8 V and 6 x 4.3 = 25.8 V: 5.2 of 6 V, 86.7 %.
    CHECK(gauge.percent() == 86);
}

TEST_CASE("Battery gauge: cells are counted as Betaflight counts them, the voltage over 4.3 V "
          "plus one") {
    for (const auto& [mv, cells] : {std::pair{4200, 1},
                                    {8400, 2},
                                    {12600, 3},
                                    {16800, 4},
                                    {21000, 5},
                                    {25200, 6},
                                    {16000, 4},
                                    {22200, 6}}) {
        CAPTURE(mv);
        fw::BatteryGauge gauge;
        hold(gauge, static_cast<std::uint16_t>(mv), 0, 1500);
        CHECK(gauge.cells() == cells);
    }
}

TEST_CASE("Battery gauge: USB alone, a volt or two at the pin, is no pack") {
    fw::BatteryGauge gauge;
    hold(gauge, 2500, 0, 5000);
    CHECK(gauge.cells() == 0);
    CHECK(gauge.percent() == 0);
    CHECK(gauge.millivolts() == 2500);
}

TEST_CASE("Battery gauge: a pack plugged in after USB is counted once the voltage settles") {
    // The smoothed voltage climbs from 2.5 V for about two seconds: no count from part of the way.
    fw::BatteryGauge gauge;
    hold(gauge, 2500, 0, 3000);
    hold(gauge, 25000, 3000, 4500);
    CHECK(gauge.cells() == 0);
    hold(gauge, 25000, 4500, 8000);
    CHECK(gauge.cells() == 6);
}

TEST_CASE("Battery gauge: unplugged, it is no pack once the reading has settled again") {
    fw::BatteryGauge gauge;
    hold(gauge, 25000, 0, 2000);
    REQUIRE(gauge.cells() == 6);
    hold(gauge, 2500, 2000, 3000);
    CHECK(gauge.cells() == 6); // still falling
    hold(gauge, 2500, 3000, 10000);
    CHECK(gauge.cells() == 0);
}

TEST_CASE("Battery gauge: a short sag moves the smoothed voltage only part of the way") {
    // 0.1 s at 3 V lower moves a 1/3 Hz low-pass by 1 - e^(-0.1 / 0.477) of it: about 0.57 V.
    fw::BatteryGauge gauge;
    hold(gauge, 25000, 0, 2000);
    hold(gauge, 22000, 2000, 2100);
    CHECK(gauge.millivolts() > 24350);
    CHECK(gauge.millivolts() < 24550);
    CHECK(gauge.cells() == 6);
}

TEST_CASE("Battery gauge: the percentage stays within 0 to 100") {
    fw::BatteryGauge gauge;
    hold(gauge, 25200, 0, 2000);
    REQUIRE(gauge.cells() == 6);
    hold(gauge, 26500, 2000, 8000); // above 4.3 V a cell
    CHECK(gauge.percent() == 100);
    hold(gauge, 19000, 8000, 14000); // below 3.3
    CHECK(gauge.percent() == 0);
    CHECK(gauge.cells() == 6);
}
