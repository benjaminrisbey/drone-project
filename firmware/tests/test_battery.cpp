// The pack's voltage from the battery pin's readings (fw/battery.hpp).

#include <fw/battery.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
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

TEST_CASE("Battery gauge: counting takes a part-used 6-cell pack for a full 5-cell one") {
    // Why a board says how many cells its pack has. 21.0 V is 3.5 V a cell, a fifth left.
    fw::BatteryGauge counting;
    hold(counting, 21000, 0, 1500);
    CHECK(counting.cells() == 5);
    CHECK(counting.percent() == 90);
}

TEST_CASE("Battery gauge: told the pack's cells, it counts none") {
    // The same pack, on a gauge told it has 6 cells: 21.0 of 19.8 to 25.8 V.
    fw::BatteryGauge told{6};
    hold(told, 21000, 0, 900);
    CHECK(told.cells() == 0); // not until the voltage has held, as when counting
    hold(told, 21000, 900, 1500);
    CHECK(told.cells() == 6);
    CHECK(told.percent() == 20);
    // Empty at 3.3 V a cell is 0 %, where counting it as 5 cells would still say 66 %.
    hold(told, 19800, 1500, 12000);
    CHECK(told.cells() == 6);
    CHECK(told.percent() == 0);
    // And full is full.
    fw::BatteryGauge full{6};
    hold(full, 25200, 0, 1500);
    CHECK(full.percent() == 90);
}

TEST_CASE("Battery gauge: told the pack's cells, USB alone is still no pack") {
    fw::BatteryGauge told{6};
    hold(told, 2500, 0, 5000);
    CHECK(told.cells() == 0);
    CHECK(told.percent() == 0);
    // The pack goes in, and comes out again.
    hold(told, 24000, 5000, 12000);
    CHECK(told.cells() == 6);
    hold(told, 2500, 12000, 24000);
    CHECK(told.cells() == 0);
}

TEST_CASE("Battery gauge: told the pack's cells, a smaller pack reads as empty, not as full") {
    // A full 4-cell pack on a gauge told 6: 2.8 V a cell. The voltage itself is still right.
    fw::BatteryGauge told{6};
    hold(told, 16800, 0, 1500);
    CHECK(told.cells() == 6);
    CHECK(told.percent() == 0);
    CHECK(told.millivolts() == 16800);
}

TEST_CASE("Battery gauge: told 0 cells, it counts them") {
    fw::BatteryGauge counting{0};
    hold(counting, 25200, 0, 1500);
    CHECK(counting.cells() == 6);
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

TEST_CASE("Battery gauge: while the voltage isn't measured it shows none, and keeps the cells") {
    fw::BatteryGauge gauge;
    hold(gauge, 24000, 0, 2000);
    REQUIRE(gauge.cells() == 6);
    REQUIRE(gauge.percent() > 0);
    // The readings stop: 0 from the meter. Not the last voltage there was.
    hold(gauge, 0, 2000, 5000);
    CHECK(gauge.millivolts() == 0);
    CHECK(gauge.percent() == 0);
    CHECK(gauge.cells() == 6);
    // They come back, lower: taken whole at once, and it is still the same pack.
    gauge.update(22000, 5000);
    CHECK(gauge.millivolts() == 22000);
    CHECK(gauge.cells() == 6);
    CHECK(gauge.percent() == 36); // (22.0 - 19.8) of the 6.0 V between empty and full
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

namespace {

// A converter that does as it is told: answers on the pass after it is asked, unless it is
// stuck (asked, and never answers) or refusing (won't be asked).
class PretendConverter final : public fw::BatteryConverter {
public:
    bool start(Input input) override {
        ++asked;
        if (refusing) {
            return false;
        }
        going = input;
        (input == Input::Reference ? references : batteries) += 1;
        return true;
    }
    std::optional<float> result() override {
        if (!going || stuck) {
            return std::nullopt;
        }
        const float value = *going == Input::Reference ? supply : share;
        going.reset();
        return value;
    }
    void abandon() override {
        ++abandoned;
        going.reset();
    }

    float supply{3.3F};
    float share{0.5F}; // of the supply, at the battery's pin
    bool stuck{};
    bool refusing{};
    std::optional<Input> going;
    int asked{};
    int batteries{};
    int references{};
    int abandoned{};
};

// The main loop, a pass every millisecond, from `from_ms` for `ms`.
std::uint32_t run(fw::BatteryReadings& readings, std::uint32_t from_ms, std::uint32_t ms) {
    for (std::uint32_t i = 0; i < ms; ++i) {
        readings.poll(from_ms + i);
    }
    return from_ms + ms;
}

// Readings with a supply already measured, as a board's init() leaves them.
struct Readings {
    PretendConverter converter;
    fw::BatteryReadings readings{converter, 10.0F};
    Readings() {
        readings.add_supply(3.3F);
    }
};

} // namespace

TEST_CASE("Readings: the voltage is 0 until the first has been collected") {
    Readings r;
    CHECK(r.readings.millivolts() == 0);
    run(r.readings, 0, 10); // passes at 0 .. 9 ms: not yet time for one
    CHECK(r.converter.asked == 0);
    r.readings.poll(10); // asked for
    CHECK(r.converter.asked == 1);
    CHECK(r.readings.millivolts() == 0);
    r.readings.poll(11); // collected: half of 3.3 V at the pin, ten times that at the pack
    CHECK(r.readings.millivolts() == 16500);
}

TEST_CASE("Readings: one every 10 ms, and every hundredth is of the reference") {
    Readings r;
    run(r.readings, 0, 2005);
    CHECK(r.converter.asked == 200);
    CHECK(r.converter.references == 2);
    CHECK(r.converter.batteries == 198);
    CHECK(r.readings.failed() == 0);
}

TEST_CASE("Readings: the reference's readings move the supply the battery's are worked out with") {
    Readings r;
    r.converter.supply = 3.4F;
    run(r.readings, 0, 20'000); // twenty readings of the reference
    REQUIRE(r.readings.supply_volts());
    CHECK_THAT(*r.readings.supply_volts(), Catch::Matchers::WithinAbs(3.4, 0.02));
    CHECK_THAT(static_cast<float>(r.readings.millivolts()),
               Catch::Matchers::WithinAbs(17000.0, 100.0));
}

TEST_CASE("Readings: one that never comes is given up, and the next is asked for") {
    Readings r;
    std::uint32_t now = run(r.readings, 0, 50);
    CHECK(r.readings.millivolts() == 16500);
    r.converter.stuck = true;
    now = run(r.readings, now, 150); // asked at 50 ms, given up just after 150 ms
    CHECK(r.converter.abandoned == 1);
    CHECK(r.readings.failed() == 1);
    CHECK(r.readings.millivolts() == 16500); // still the last one: it isn't old yet

    // The converter is none the worse: the readings go on as before.
    r.converter.stuck = false;
    r.converter.share = 0.4F;
    const int asked = r.converter.asked;
    run(r.readings, now, 1000);
    CHECK(r.converter.asked > asked + 90);
    CHECK(r.converter.abandoned == 1);
    CHECK_THAT(static_cast<float>(r.readings.millivolts()),
               Catch::Matchers::WithinAbs(13200.0, 5.0));
}

TEST_CASE("Readings: with none for half a second the voltage is 0, until one comes") {
    Readings r;
    std::uint32_t now = run(r.readings, 0, 50);
    r.converter.stuck = true;
    now = run(r.readings, now, 480); // the last came at about 41 ms
    CHECK(r.readings.millivolts() == 16500);
    now = run(r.readings, now, 20);
    CHECK(r.readings.millivolts() == 0);

    // Stuck for five seconds more: asked, and given up, again and again.
    now = run(r.readings, now, 5000);
    CHECK(r.readings.millivolts() == 0);
    CHECK(r.converter.abandoned >= 45);

    // Then it answers, with another voltage: taken whole, not smoothed in from the old one.
    r.converter.stuck = false;
    r.converter.share = 0.25F;
    run(r.readings, now, 150);
    CHECK(r.readings.millivolts() == 8250);
}

TEST_CASE("Readings: a converter that refuses is asked again every 10 ms, not every pass") {
    Readings r;
    r.converter.refusing = true;
    const std::uint32_t now = run(r.readings, 0, 1005);
    CHECK(r.converter.asked == 100);
    CHECK(r.readings.failed() == 100);
    CHECK(r.readings.millivolts() == 0);
    r.converter.refusing = false;
    run(r.readings, now, 30);
    CHECK(r.readings.millivolts() == 16500);
}

TEST_CASE("Readings: with no supply measured, the battery's readings are left out") {
    PretendConverter converter;
    fw::BatteryReadings readings{converter, 10.0F};
    run(readings, 0, 500);
    CHECK(converter.batteries > 40);
    CHECK(readings.millivolts() == 0);
    // The hundredth reading is of the reference, and then the battery's count.
    run(readings, 500, 600);
    CHECK(readings.millivolts() == 16500);
}

TEST_CASE("Readings: reset() leaves them as new") {
    Readings r;
    run(r.readings, 0, 50);
    r.readings.reset();
    CHECK(r.readings.millivolts() == 0);
    CHECK_FALSE(r.readings.supply_volts());
    CHECK(r.readings.failed() == 0);
}

TEST_CASE("Readings: the millisecond count going round changes nothing") {
    Readings r;
    const std::uint32_t start = 0xFFFFFF00U; // 256 ms before it goes back to 0
    run(r.readings, start, 200);
    CHECK(r.readings.millivolts() == 16500);
    r.converter.stuck = true;
    std::uint32_t now = run(r.readings, start + 200U, 300); // across the wrap
    CHECK(r.converter.abandoned == 2);
    CHECK(r.readings.millivolts() == 16500);
    now = run(r.readings, now, 300);
    CHECK(r.readings.millivolts() == 0);
    r.converter.stuck = false;
    run(r.readings, now, 150);
    CHECK(r.readings.millivolts() == 16500);
}
