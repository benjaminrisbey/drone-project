#include <fw/settings.hpp>
#include <fw/settings_store.hpp>

#include <catch2/catch_test_macros.hpp>
#include <proto/bytes.hpp>
#include <proto/crc.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <span>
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

namespace {

// A good record of the default settings, in a sector's worth of erased flash.
std::vector<std::uint8_t> flash_with_a_record() {
    std::vector<std::uint8_t> flash(1024, 0xFF);
    REQUIRE(fw::encode_settings(fc::Config{}, flash) == fw::kSettingsRecordSize);
    return flash;
}

// A record as a firmware with `count` settings and another list would have saved it: the
// magic, a layout that isn't ours, the count, a value each, and the CRC of all that.
std::vector<std::uint8_t> flash_with_another_lists_record(std::uint16_t count) {
    std::vector<std::uint8_t> flash(1024, 0xFF);
    const std::size_t size = 10U + (4U * count) + 4U;
    proto::ByteWriter w{std::span{flash}.first(size)};
    w.u32(fw::kSettingsMagic);
    w.u32(0x12345678U);
    w.u16(count);
    for (std::uint16_t i = 0; i < count; ++i) {
        w.f32(1.0F);
    }
    w.u32(proto::crc32(w.written()));
    REQUIRE(w.ok());
    return flash;
}

} // namespace

TEST_CASE("Loading says what became of the record: loaded") {
    fc::Config saved;
    (void)fw::set_setting(saved, 3, 42.0F);
    std::vector<std::uint8_t> flash(1024, 0xFF);
    REQUIRE(fw::encode_settings(saved, flash) > 0);
    fc::Config cfg;
    CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Loaded);
    CHECK(fw::same_settings(cfg, saved));
}

TEST_CASE("Loading says what became of the record: nothing saved yet") {
    const std::vector<std::uint8_t> erased(1024, 0xFF);
    fc::Config cfg;
    CHECK(fw::load_settings(erased, cfg) == fw::SettingsLoad::Nothing);
    CHECK(fw::same_settings(cfg, fc::Config{}));
}

TEST_CASE("Loading says what became of the record: for another settings list") {
    fc::Config cfg;
    // Shorter than ours, longer than ours, and as long but with other names.
    CHECK(fw::load_settings(flash_with_another_lists_record(20), cfg) ==
          fw::SettingsLoad::OtherList);
    CHECK(fw::load_settings(flash_with_another_lists_record(60), cfg) ==
          fw::SettingsLoad::OtherList);
    CHECK(fw::load_settings(flash_with_another_lists_record(fw::kSettingCount), cfg) ==
          fw::SettingsLoad::OtherList);
    CHECK(fw::same_settings(cfg, fc::Config{}));
}

TEST_CASE("Loading says what became of the record: damaged") {
    fc::Config cfg;
    SECTION("a bit changed in a value") {
        auto flash = flash_with_a_record();
        flash[20] ^= 0x01U;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("a bit changed in the layout, which the CRC covers too") {
        auto flash = flash_with_a_record();
        flash[5] ^= 0x01U;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("not a record at all") {
        const std::vector<std::uint8_t> zeros(1024, 0x00);
        CHECK(fw::load_settings(zeros, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("flash that couldn't be read: nothing handed over") {
        CHECK(fw::load_settings({}, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("a count whose record would run past the end of the flash") {
        auto flash = flash_with_a_record();
        flash[8] = 0xFF;
        flash[9] = 0xFF;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("only its first byte written, as a save cut short could leave it") {
        std::vector<std::uint8_t> flash(1024, 0xFF);
        flash[0] = 0x44;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    CHECK(fw::same_settings(cfg, fc::Config{}));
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
