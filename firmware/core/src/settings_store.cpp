#include "fw/settings_store.hpp"

#include "fw/settings.hpp"

#include <proto/bytes.hpp>
#include <proto/crc.hpp>

#include <algorithm>
#include <array>

namespace fw {

namespace {

constexpr std::size_t kHeaderSize = 4 + 2;
constexpr std::size_t kEntrySize = 4 + 4;
constexpr std::size_t kCrcSize = 4;
static_assert(kHeaderSize + (kEntrySize * kSettingCount) + kCrcSize == kSettingsRecordSize);

// The old record's layout number, as a firmware whose list was the first `count` settings of
// this one would have worked it out: a hash (FNV-1a) of each of those names, in order, with a 0
// after each so "ab", "c" differs from "a", "bc". It changed whenever a setting was added,
// removed, renamed or moved.
std::uint32_t layout_id(std::size_t count) noexcept {
    constexpr std::uint32_t kFnvOffset = 2166136261U;
    constexpr std::uint32_t kFnvPrime = 16777619U;
    std::uint32_t hash = kFnvOffset;
    for (std::size_t i = 0; i < count; ++i) {
        const auto info = setting_info(i);
        if (!info) {
            break; // can't happen: the caller keeps count within the list
        }
        for (const char ch : info->name) {
            hash = (hash ^ static_cast<std::uint8_t>(ch)) * kFnvPrime;
        }
        hash *= kFnvPrime; // the 0 between names: (hash ^ 0) * prime
    }
    return hash;
}

// True if `record`'s first `size` bytes end in the CRC-32 of the ones before it.
bool crc_matches(std::span<const std::uint8_t> record, std::size_t size) noexcept {
    if (size < kCrcSize || record.size() < size) {
        return false;
    }
    proto::ByteReader crc{record.subspan(size - kCrcSize, kCrcSize)};
    return crc.u32() == proto::crc32(record.first(size - kCrcSize));
}

// The record that goes by name. `r` is past the magic.
SettingsLoad load_by_name(std::span<const std::uint8_t> record, proto::ByteReader& r,
                          fc::Config& cfg) noexcept {
    const std::size_t count = r.u16();
    // The record's own size, from its own count: it may be for a longer list or a shorter.
    if (!crc_matches(record, kHeaderSize + (kEntrySize * count) + kCrcSize)) {
        return SettingsLoad::Damaged;
    }
    fc::Config loaded = cfg;
    std::array<bool, kSettingCount> given{};
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint32_t name = r.u32();
        const float value = r.f32();
        const auto index = setting_with_name_hash(name);
        if (!index) {
            continue; // a setting this list no longer has
        }
        if (!set_setting(loaded, *index, value)) {
            return SettingsLoad::Damaged; // NaN or infinity: no firmware of ours saved that
        }
        given[*index] = true;
    }
    const auto found = static_cast<std::size_t>(std::ranges::count(given, true));
    if (found == 0) {
        return SettingsLoad::OtherList;
    }
    cfg = loaded;
    // Whole if every setting of this list was given its value. What the record holds besides,
    // for settings this list has dropped, takes nothing from that.
    return found == kSettingCount ? SettingsLoad::Loaded : SettingsLoad::Partly;
}

// The record that went by place. `r` is past the magic.
SettingsLoad load_by_place(std::span<const std::uint8_t> record, proto::ByteReader& r,
                           fc::Config& cfg) noexcept {
    constexpr std::size_t kOldHeaderSize = 4 + 4 + 2;
    const std::uint32_t layout = r.u32();
    const std::size_t count = r.u16();
    // Its CRC is what tells a record for another settings list from one that is damaged.
    if (!crc_matches(record, kOldHeaderSize + (4 * count) + kCrcSize)) {
        return SettingsLoad::Damaged;
    }
    // Its layout number says which names its values were for, in which order. If those are the
    // first names of this list, in this order, then this list is that one with settings added
    // at the end, and each value still belongs to the setting in its place.
    if (count == 0 || count > kSettingCount || layout != layout_id(count)) {
        return SettingsLoad::OtherList;
    }
    fc::Config loaded = cfg;
    for (std::size_t i = 0; i < count; ++i) {
        if (!set_setting(loaded, i, r.f32())) {
            return SettingsLoad::Damaged;
        }
    }
    cfg = loaded;
    return count == kSettingCount ? SettingsLoad::Loaded : SettingsLoad::Partly;
}

} // namespace

std::size_t settings_record_size() noexcept {
    return kSettingsRecordSize;
}

std::size_t encode_settings(const fc::Config& cfg, std::span<std::uint8_t> out) noexcept {
    const std::size_t size = settings_record_size();
    if (out.size() < size) {
        return 0;
    }
    proto::ByteWriter w{out.first(size)};
    w.u32(kSettingsMagic);
    w.u16(static_cast<std::uint16_t>(kSettingCount));
    for (std::size_t i = 0; i < kSettingCount; ++i) {
        w.u32(setting_name_hash(i));
        w.f32(setting_value(cfg, i));
    }
    w.u32(proto::crc32(w.written()));
    return w.ok() ? size : 0;
}

SettingsLoad load_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept {
    // The shortest thing that can be a record at all: either kind, with no settings in it.
    constexpr std::size_t kLeast = kHeaderSize + kCrcSize;
    if (record.size() < kLeast) {
        return SettingsLoad::Damaged; // the flash couldn't be read, or isn't there
    }
    // Erased flash is all ones, for as far as any record of ours would have reached.
    const std::size_t looked_at = std::min(record.size(), kSettingsRecordSize);
    if (std::ranges::all_of(record.first(looked_at),
                            [](std::uint8_t byte) { return byte == 0xFF; })) {
        return SettingsLoad::Nothing;
    }
    proto::ByteReader r{record};
    const std::uint32_t magic = r.u32();
    if (magic == kSettingsMagic) {
        return load_by_name(record, r, cfg);
    }
    if (magic == kOldSettingsMagic) {
        return load_by_place(record, r, cfg);
    }
    return SettingsLoad::Damaged;
}

bool decode_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept {
    return load_settings(record, cfg) == SettingsLoad::Loaded;
}

} // namespace fw
