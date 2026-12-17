// The pack's voltage from the battery pin's readings (fw/battery.hpp).

#include <fw/battery.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <limits>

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
