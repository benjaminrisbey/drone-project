#include <fw/settings.hpp>
#include <fw/settings_store.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <string>
#include <vector>

// Catch2's checks count as branches for clang-tidy's complexity measure: this test is a sweep.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("Every setting has a unique name and sensible limits around its default") {
    std::set<std::string> names;
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        const auto info = fw::setting_info(i);
        REQUIRE(info);
        INFO(info->name);
        CHECK(names.insert(std::string{info->name}).second);
        CHECK(info->lowest < info->highest);
        CHECK(fw::setting_default(i) >= info->lowest);
        CHECK(fw::setting_default(i) <= info->highest);
    }
    CHECK_FALSE(fw::setting_info(fw::setting_count()));
}

TEST_CASE("Setting a value changes the Config member it names") {
    fc::Config cfg;
    REQUIRE(fw::set_setting(cfg, 7, 0.01F)); // rates.roll.ki
    CHECK(cfg.rates.roll.ki == 0.01F);
    REQUIRE(fw::set_setting(cfg, 2, 900.0F)); // rates.max_rate_dps.yaw
    CHECK(cfg.rates.max_rate_dps.z == 900.0F);
    CHECK(fw::setting_value(cfg, 2) == 900.0F);
}

TEST_CASE("Values are held inside the limits, and non-numbers are refused") {
    fc::Config cfg;
    CHECK(fw::set_setting(cfg, 3, -5.0F) == 10.0F);
    CHECK(fw::set_setting(cfg, 3, 1e9F) == 80.0F);
    CHECK_FALSE(fw::set_setting(cfg, 3, std::numeric_limits<float>::quiet_NaN()));
    CHECK_FALSE(fw::set_setting(cfg, 3, std::numeric_limits<float>::infinity()));
    CHECK_FALSE(fw::set_setting(cfg, 99, 1.0F));
    CHECK(cfg.angle.max_tilt_deg == 80.0F);
}

TEST_CASE("Settings survive a trip through the flash record") {
    fc::Config cfg;
    (void)fw::set_setting(cfg, 6, 0.007F);
    (void)fw::set_setting(cfg, 25, 90.0F);
    // A buffer of the record's size is all a record needs: nothing is left over.
    std::array<std::uint8_t, fw::kSettingsRecordSize> record{};
    const auto size = fw::encode_settings(cfg, record);
    REQUIRE(size == record.size());
    REQUIRE(size == fw::settings_record_size());
    fc::Config loaded;
    REQUIRE(fw::decode_settings(record, loaded));
    CHECK(fw::same_settings(cfg, loaded));
}

TEST_CASE("A buffer a byte short of the record takes none of it") {
    std::array<std::uint8_t, fw::kSettingsRecordSize - 1> small{};
    CHECK(fw::encode_settings(fc::Config{}, small) == 0);
}

TEST_CASE("The table has as many settings as the firmware says it has") {
    CHECK(fw::setting_count() == fw::kSettingCount);
    CHECK(fw::setting_info(fw::kSettingCount - 1));
    CHECK_FALSE(fw::setting_info(fw::kSettingCount));
}

TEST_CASE("Erased flash, or a damaged record, leaves the settings alone") {
    std::vector<std::uint8_t> erased(fw::settings_record_size(), 0xFF);
    fc::Config cfg;
    cfg.angle.kp = 3.0F;
    CHECK_FALSE(fw::decode_settings(erased, cfg));
    CHECK(cfg.angle.kp == 3.0F);

    std::array<std::uint8_t, 256> record{};
    const auto size = fw::encode_settings(fc::Config{}, record);
    record[20] ^= 0x01U;
    CHECK_FALSE(fw::decode_settings(std::span{record}.first(size), cfg));
    CHECK(cfg.angle.kp == 3.0F);
}

TEST_CASE("A record too small to hold the settings is refused") {
    std::array<std::uint8_t, 8> small{};
    CHECK(fw::encode_settings(fc::Config{}, small) == 0);
    fc::Config cfg;
    CHECK_FALSE(fw::decode_settings(small, cfg));
}
