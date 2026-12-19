// The settings as they are kept in flash: a small record that survives a restart, and that a
// new firmware with a different settings list can tell isn't meant for it.
//
//   u32 magic "DRST"   u32 layout (a hash of every setting's name, in order)
//   u16 count          f32 value x count          u32 CRC-32 of everything before it
//
// A record whose magic, layout or CRC doesn't match is ignored, and the firmware starts with the
// defaults: load_settings() says which of those it was, so that the pilot can be told. Values
// outside a setting's limits are moved inside them as they load.
#pragma once

#include "fw/settings.hpp"

#include <fc/flight_controller.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace fw {

inline constexpr std::uint32_t kSettingsMagic = 0x54535244; // "DRST" as little-endian bytes

// The size of a record for the current settings list: the magic, the layout and the count, a
// value for each setting, and the CRC. A buffer of this size always takes a record.
inline constexpr std::size_t kSettingsRecordSize = 4 + 4 + 2 + (4 * kSettingCount) + 4;
[[nodiscard]] std::size_t settings_record_size() noexcept;

// Writes the record for `cfg` into `out` and returns its size, or 0 if `out` is too small.
std::size_t encode_settings(const fc::Config& cfg, std::span<std::uint8_t> out) noexcept;

// What reading the record came to, numbered as the settings link sends it (STARTUP).
enum class SettingsLoad : std::uint8_t {
    Loaded = 0,
    Nothing = 1,   // erased flash: nothing has been saved yet
    OtherList = 2, // a good record, for a firmware with another settings list
    Damaged = 3,   // anything else: cut short, unreadable, or not a record at all
};

// Reads a record into `cfg`, starting from what `cfg` already holds. Anything but Loaded leaves
// `cfg` unchanged.
[[nodiscard]] SettingsLoad load_settings(std::span<const std::uint8_t> record,
                                         fc::Config& cfg) noexcept;

// The same, as yes or no: true if the record was loaded.
bool decode_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept;

} // namespace fw
