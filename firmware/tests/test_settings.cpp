#include <fw/settings.hpp>
#include <fw/settings_store.hpp>

#include <catch2/catch_test_macros.hpp>
#include <proto/bytes.hpp>
#include <proto/crc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <span>
#include <string>
#include <string_view>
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

namespace {

// True for the settings that are a rate-loop gain: rates.<axis>.kp, .ki, .kd or .kf.
bool is_rate_gain(std::string_view name) {
    if (!name.starts_with("rates.")) {
        return false;
    }
    return name.ends_with(".kp") || name.ends_with(".ki") || name.ends_with(".kd") ||
           name.ends_with(".kf");
}

// The default of the setting with this name, or 0 if there is none.
float default_named(std::string_view name) {
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        if (fw::setting_info(i)->name == name) {
            return fw::setting_default(i);
        }
    }
    return 0.0F;
}

} // namespace

TEST_CASE("No rate-loop gain can be set to ten times its default: a slipped decimal point") {
    // 0.0144 typed for 0.00144 would fly, on ten times the P. Yaw's D is 0 by default, so its
    // limit is held to roll's default.
    int gains = 0;
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        const fw::SettingInfo info = fw::setting_info(i).value();
        if (!is_rate_gain(info.name)) {
            continue;
        }
        INFO(info.name);
        ++gains;
        const float own = fw::setting_default(i);
        const std::string rolls =
            "rates.roll" + std::string{info.name.substr(info.name.size() - 3)};
        const float base = own > 0.0F ? own : default_named(rolls);
        REQUIRE(base > 0.0F);
        CHECK(info.highest < 10.0F * base);
        CHECK(info.highest >= 2.0F * base); // and still room to tune in
    }
    CHECK(gains == 12); // kp, ki, kd and kf of roll, pitch and yaw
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

// FNV-1a, worked out here and not taken from the firmware: what a name's hash should be.
std::uint32_t fnv1a(std::string_view text, std::uint32_t hash = 2166136261U) {
    for (const char ch : text) {
        hash = (hash ^ static_cast<std::uint8_t>(ch)) * 16777619U;
    }
    return hash;
}

// One saved value: a setting's name and what was saved for it.
struct Saved {
    std::string name;
    float value{};
};

// A record that goes by name, as a firmware whose list was `saved` would have written it.
std::vector<std::uint8_t> flash_with(const std::vector<Saved>& saved) {
    std::vector<std::uint8_t> flash(2048, 0xFF);
    const std::size_t size = 6U + (8U * saved.size()) + 4U;
    proto::ByteWriter w{std::span{flash}.first(size)};
    w.u32(fw::kSettingsMagic);
    w.u16(static_cast<std::uint16_t>(saved.size()));
    for (const auto& one : saved) {
        w.u32(fnv1a(one.name));
        w.f32(one.value);
    }
    w.u32(proto::crc32(w.written()));
    REQUIRE(w.ok());
    return flash;
}

// Every setting of this firmware's list, at `value_of(index)`.
template <typename ValueOf> std::vector<Saved> our_list(ValueOf value_of) {
    std::vector<Saved> saved;
    saved.reserve(fw::kSettingCount);
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        saved.push_back({.name = std::string{fw::setting_info(i)->name}, .value = value_of(i)});
    }
    return saved;
}

// A value inside setting `index`'s limits that isn't its default.
float off_default(std::size_t index) {
    const auto info = *fw::setting_info(index);
    return fw::setting_default(index) == info.lowest ? info.highest : info.lowest;
}

// The record from before records went by name, as a firmware with `count` settings would have
// saved it: the old magic, the layout's number, the count, a value each, and the CRC of all
// that. `layout` 0 stands for the number of a list that was this firmware's first `count`
// settings: its own list, if `count` is all of them.
std::vector<std::uint8_t> flash_with_an_old_record(std::uint16_t count, std::uint32_t layout,
                                                   float value = 1.0F) {
    if (layout == 0) {
        layout = 2166136261U;
        for (std::size_t i = 0; i < std::min<std::size_t>(count, fw::kSettingCount); ++i) {
            layout = fnv1a(fw::setting_info(i)->name, layout) * 16777619U; // and a 0 after each
        }
    }
    std::vector<std::uint8_t> flash(1024, 0xFF);
    const std::size_t size = 10U + (4U * count) + 4U;
    proto::ByteWriter w{std::span{flash}.first(size)};
    w.u32(fw::kOldSettingsMagic);
    w.u32(layout);
    w.u16(count);
    for (std::uint16_t i = 0; i < count; ++i) {
        w.f32(value);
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

TEST_CASE("A setting's name hash is FNV-1a of its name, and finds the setting again") {
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        const std::uint32_t hash = fnv1a(fw::setting_info(i)->name);
        CHECK(fw::setting_name_hash(i) == hash);
        CHECK(fw::setting_with_name_hash(hash) == i);
    }
    CHECK(fw::setting_name_hash(fw::kSettingCount) == 0);
    CHECK_FALSE(fw::setting_with_name_hash(fnv1a("no.such.setting")));
}

TEST_CASE("A record of this list, saved in any order, loads whole") {
    auto saved = our_list(off_default);
    std::ranges::reverse(saved);
    fc::Config cfg;
    CHECK(fw::load_settings(flash_with(saved), cfg) == fw::SettingsLoad::Loaded);
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        CHECK(fw::setting_value(cfg, i) == off_default(i));
    }
}

TEST_CASE("A record from a list that has since lost settings still loads whole") {
    // Saved by a firmware that had two settings more than this one has.
    auto saved = our_list(off_default);
    saved.insert(saved.begin() + 3, {.name = "gone.from.this.list", .value = 7.0F});
    saved.push_back({.name = "also.gone", .value = -1.0F});
    fc::Config cfg;
    CHECK(fw::load_settings(flash_with(saved), cfg) == fw::SettingsLoad::Loaded);
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        CHECK(fw::setting_value(cfg, i) == off_default(i));
    }
}

TEST_CASE("A record from a list with fewer settings loads partly: the rest keep their defaults") {
    // Saved by a firmware that didn't yet have settings 0 and 7.
    auto saved = our_list(off_default);
    saved.erase(saved.begin() + 7);
    saved.erase(saved.begin());
    fc::Config cfg;
    CHECK(fw::load_settings(flash_with(saved), cfg) == fw::SettingsLoad::Partly);
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        const bool was_saved = i != 0 && i != 7;
        CHECK(fw::setting_value(cfg, i) == (was_saved ? off_default(i) : fw::setting_default(i)));
    }
}

TEST_CASE("A record with one setting of this list loads that one") {
    fc::Config cfg;
    CHECK(fw::load_settings(flash_with({{.name = "angle.max_tilt_deg", .value = 42.0F}}), cfg) ==
          fw::SettingsLoad::Partly);
    CHECK(cfg.angle.max_tilt_deg == 42.0F);
    fc::Config rest = cfg;
    rest.angle.max_tilt_deg = fc::Config{}.angle.max_tilt_deg;
    CHECK(fw::same_settings(rest, fc::Config{}));
}

TEST_CASE("A saved value outside the limits a setting now has is moved inside them") {
    fc::Config cfg;
    CHECK(fw::load_settings(flash_with({{.name = "angle.max_tilt_deg", .value = 500.0F}}), cfg) ==
          fw::SettingsLoad::Partly);
    CHECK(cfg.angle.max_tilt_deg == fw::setting_info(3)->highest);
    // A gain saved when the limit was 0.05, and past the limit there is now.
    fc::Config tuned;
    CHECK(fw::load_settings(flash_with({{.name = "rates.roll.kp", .value = 0.03F}}), tuned) ==
          fw::SettingsLoad::Partly);
    CHECK(tuned.rates.roll.kp == 0.008F);
}

TEST_CASE("Loading says what became of the record: for another settings list") {
    fc::Config cfg;
    SECTION("by name, with no name this list has") {
        CHECK(fw::load_settings(
                  flash_with({{.name = "a.b", .value = 1.0F}, {.name = "c.d", .value = 2.0F}}),
                  cfg) == fw::SettingsLoad::OtherList);
    }
    SECTION("by name, with no settings at all") {
        CHECK(fw::load_settings(flash_with({}), cfg) == fw::SettingsLoad::OtherList);
    }
    SECTION("the old record, by place: shorter than ours, longer, and as long with other names") {
        CHECK(fw::load_settings(flash_with_an_old_record(20, 0x12345678U), cfg) ==
              fw::SettingsLoad::OtherList);
        CHECK(fw::load_settings(flash_with_an_old_record(60, 0x12345678U), cfg) ==
              fw::SettingsLoad::OtherList);
        CHECK(fw::load_settings(flash_with_an_old_record(fw::kSettingCount, 0x12345678U), cfg) ==
              fw::SettingsLoad::OtherList);
    }
    CHECK(fw::same_settings(cfg, fc::Config{}));
}

TEST_CASE("The old record, which went by place, still loads if it is for this very list") {
    // 0.03 for every setting: inside the limits of some, such as an I gain, and below those of
    // others, such as the first, a rate of at least 100.
    const auto flash = flash_with_an_old_record(fw::kSettingCount, 0, 0.03F);
    fc::Config cfg;
    CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Loaded);
    CHECK(cfg.rates.roll.ki == 0.03F);
    CHECK(cfg.rates.max_rate_dps.x == fw::setting_info(0)->lowest); // moved inside its limits
}

TEST_CASE("The old record still loads into a list that has since had settings added at its end") {
    // As the Lucid's was on 21 December 2026: saved from 35 settings, read by a firmware with 42.
    const std::uint16_t saved_from = 35;
    REQUIRE(saved_from < fw::kSettingCount);
    const auto flash = flash_with_an_old_record(saved_from, 0, 0.03F);
    fc::Config cfg;
    CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Partly);
    CHECK(cfg.rates.roll.ki == 0.03F);
    CHECK(fw::setting_value(cfg, saved_from - 1U) == 0.03F); // the last one it has a value for
    for (std::size_t i = saved_from; i < fw::kSettingCount; ++i) {
        CHECK(fw::setting_value(cfg, i) == fw::setting_default(i));
    }
}

TEST_CASE("The old record isn't loaded by place into a list whose first names aren't its own") {
    fc::Config cfg;
    SECTION("saved from a list one setting shorter, with another number") {
        const auto count = static_cast<std::uint16_t>(fw::kSettingCount - 1U);
        CHECK(fw::load_settings(flash_with_an_old_record(count, 0x12345678U), cfg) ==
              fw::SettingsLoad::OtherList);
    }
    SECTION("saved from a longer list: what its values were for can't be told") {
        const auto count = static_cast<std::uint16_t>(fw::kSettingCount + 1U);
        CHECK(fw::load_settings(flash_with_an_old_record(count, 0), cfg) ==
              fw::SettingsLoad::OtherList);
    }
    SECTION("with no settings in it") {
        CHECK(fw::load_settings(flash_with_an_old_record(0, 0), cfg) ==
              fw::SettingsLoad::OtherList);
    }
    CHECK(fw::same_settings(cfg, fc::Config{}));
}

TEST_CASE("A new save is the record that goes by name") {
    const auto flash = flash_with_a_record();
    CHECK(flash[0] == 'D');
    CHECK(flash[1] == 'R');
    CHECK(flash[2] == 'S');
    CHECK(flash[3] == '2');
    CHECK(fw::kSettingsRecordSize == 6 + (8 * fw::kSettingCount) + 4);
}

TEST_CASE("A new save holds each setting's name hash and value, in the list's order") {
    const auto flash = flash_with_a_record();
    proto::ByteReader r{std::span{flash}.subspan(6)};
    for (std::size_t i = 0; i < fw::kSettingCount; ++i) {
        CHECK(r.u32() == fw::setting_name_hash(i));
        CHECK(r.f32() == fw::setting_default(i));
    }
}

TEST_CASE("Loading says what became of the record: damaged") {
    fc::Config cfg;
    SECTION("a bit changed in a value") {
        auto flash = flash_with_a_record();
        flash[20] ^= 0x01U;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("a bit changed in a name, which the CRC covers too") {
        auto flash = flash_with_a_record();
        flash[7] ^= 0x01U;
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("a value that isn't a number, under a good CRC") {
        const auto flash =
            flash_with({{.name = "angle.kp", .value = std::numeric_limits<float>::quiet_NaN()}});
        CHECK(fw::load_settings(flash, cfg) == fw::SettingsLoad::Damaged);
    }
    SECTION("the old record with a bit changed") {
        auto flash = flash_with_an_old_record(fw::kSettingCount, 0, 0.03F);
        flash[20] ^= 0x01U;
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
        flash[4] = 0xFF;
        flash[5] = 0xFF;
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

    std::array<std::uint8_t, fw::kSettingsRecordSize> record{};
    const auto size = fw::encode_settings(fc::Config{}, record);
    REQUIRE(size == record.size());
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
