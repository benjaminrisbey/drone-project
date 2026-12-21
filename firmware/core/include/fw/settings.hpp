// The settings the settings page can see and change: a table over fc::Config, one entry per
// number, each with its name, unit and limits. The firmware sends this list over the settings
// link (docs/firmware/3-settings-link.md), so the page keeps no list of its own, and the flash
// store saves the same list.
//
// Add a setting by adding a row to the table in settings.cpp, and one to kSettingCount below
// (the build stops until the two agree). Its index is its place in the table. The settings page
// goes by index only within one connection. Its backups go by name, and so do the settings
// saved in flash (settings_store.hpp): a setting that is added starts at its default, one that
// is taken out is dropped, and the rest keep the values that were saved. A setting that is
// renamed counts as one taken out and one added: say so in the release notes.
#pragma once

#include <fc/flight_controller.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace fw {

struct SettingInfo {
    // fc::Config's member path, such as "rates.roll.kp". The one exception: the x, y and z of
    // the vectors (rates.max_rate_dps, rates.center_dps, rates.expo) are named ".roll", ".pitch"
    // and ".yaw".
    std::string_view name;
    std::string_view unit; // "deg", "deg/s", "Hz", or "" for a plain number
    float lowest{};
    float highest{};
};

// How many settings there are: the rows of the table in settings.cpp, which checks this against
// itself as it compiles. Here so that what depends on it, such as the size of the record kept in
// flash (settings_store.hpp), is known while compiling too.
inline constexpr std::size_t kSettingCount = 45;

[[nodiscard]] std::size_t setting_count() noexcept;

// The setting's name, unit and limits, or nothing for an index past the end.
[[nodiscard]] std::optional<SettingInfo> setting_info(std::size_t index) noexcept;

// The setting's value in `cfg` (0 for an index past the end).
[[nodiscard]] float setting_value(const fc::Config& cfg, std::size_t index) noexcept;

// The setting's value in a default fc::Config.
[[nodiscard]] float setting_default(std::size_t index) noexcept;

// Sets the setting in `cfg`, moved inside its limits, and returns the value kept. Returns nothing,
// and changes nothing, for an index past the end or a value that isn't a finite number.
std::optional<float> set_setting(fc::Config& cfg, std::size_t index, float value) noexcept;

// A number that stands for the setting's name: its FNV-1a hash. What the flash store keeps
// beside each value, so that a saved value finds its setting again after the list has changed.
// No two settings share one: the table checks that as it compiles. 0 for an index past the end.
[[nodiscard]] std::uint32_t setting_name_hash(std::size_t index) noexcept;

// The setting whose name has this hash, or nothing.
[[nodiscard]] std::optional<std::size_t> setting_with_name_hash(std::uint32_t hash) noexcept;

// True if every setting in the table has the same value in both.
[[nodiscard]] bool same_settings(const fc::Config& a, const fc::Config& b) noexcept;

} // namespace fw
