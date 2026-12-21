// The settings as they are kept in flash: a small record that survives a restart, and that a
// new firmware with a different settings list can still take what it knows from.
//
//   u32 magic "DRS2"   u16 count
//   count x ( u32 the setting's name, as its hash (fw/settings.hpp)   f32 its value )
//   u32 CRC-32 of everything before it
//
// Each value goes to the setting whose name has its hash, wherever that setting now is in the
// list. A value whose setting is gone is dropped, and a setting with no value saved keeps its
// default. Values outside a setting's limits are moved inside them as they load.
//
// The record before this one is still read, and never written:
//
//   u32 magic "DRST"   u32 layout (a hash of every setting's name, in order)
//   u16 count          f32 value x count          u32 CRC-32 of everything before it
//
// It went by place, so it is good for the list it was saved from, and for that list with
// settings added at the end: the layout number says the names its values were for, and when
// those are the first names of this list, in order, each value goes to the setting in its place
// and the added settings keep their defaults. For any other list it is left alone.
//
// A record that isn't either, or whose CRC doesn't match, is ignored, and the firmware starts
// with the defaults: load_settings() says which it was, so that the pilot can be told.
#pragma once

#include "fw/settings.hpp"

#include <fc/flight_controller.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace fw {

inline constexpr std::uint32_t kSettingsMagic = 0x32535244; // "DRS2" as little-endian bytes
// The record before it, which went by place.
inline constexpr std::uint32_t kOldSettingsMagic = 0x54535244; // "DRST"

// The size of a record for the current settings list: the magic and the count, a name and a
// value for each setting, and the CRC. A buffer of this size always takes a record.
inline constexpr std::size_t kSettingsRecordSize = 4 + 2 + (8 * kSettingCount) + 4;
[[nodiscard]] std::size_t settings_record_size() noexcept;

// Writes the record for `cfg` into `out` and returns its size, or 0 if `out` is too small.
std::size_t encode_settings(const fc::Config& cfg, std::span<std::uint8_t> out) noexcept;

// What reading the record came to, numbered as the settings link sends it (STARTUP).
enum class SettingsLoad : std::uint8_t {
    Loaded = 0,    // every setting has its saved value
    Nothing = 1,   // erased flash: nothing has been saved yet
    OtherList = 2, // a good record, but none of it is for this list: the defaults are in use
    Damaged = 3,   // anything else: cut short, unreadable, or not a record at all
    Partly = 4,    // a good record for another list: the settings it has values for are
                   // loaded, and the rest of this list's are at their defaults
};

// Reads a record into `cfg`, starting from what `cfg` already holds. Loaded and Partly change
// `cfg`; anything else leaves it as it was.
[[nodiscard]] SettingsLoad load_settings(std::span<const std::uint8_t> record,
                                         fc::Config& cfg) noexcept;

// The same, as yes or no: true if the record was loaded whole.
bool decode_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept;

} // namespace fw
