#include "fw/settings_store.hpp"

#include "fw/settings.hpp"

#include <proto/bytes.hpp>
#include <proto/crc.hpp>

#include <algorithm>

namespace fw {

namespace {

constexpr std::size_t kHeaderSize = 4 + 4 + 2;
constexpr std::size_t kCrcSize = 4;
static_assert(kHeaderSize + (4 * kSettingCount) + kCrcSize == kSettingsRecordSize);

// A number that changes whenever a setting is added, removed, renamed or moved: a hash (FNV-1a)
// of every setting's name, in order, with a 0 after each so "ab", "c" differs from "a", "bc".
std::uint32_t layout_id() noexcept {
    constexpr std::uint32_t kFnvOffset = 2166136261U;
    constexpr std::uint32_t kFnvPrime = 16777619U;
    std::uint32_t hash = kFnvOffset;
    for (std::size_t i = 0; i < setting_count(); ++i) {
        const auto info = setting_info(i);
        if (!info) {
            break; // can't happen: i is below the count
        }
        for (const char ch : info->name) {
            hash = (hash ^ static_cast<std::uint8_t>(ch)) * kFnvPrime;
        }
        hash *= kFnvPrime; // the 0 between names: (hash ^ 0) * prime
    }
    return hash;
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
    w.u32(layout_id());
    w.u16(static_cast<std::uint16_t>(setting_count()));
    for (std::size_t i = 0; i < setting_count(); ++i) {
        w.f32(setting_value(cfg, i));
    }
    w.u32(proto::crc32(w.written()));
    return w.ok() ? size : 0;
}

SettingsLoad load_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept {
    const std::size_t size = kSettingsRecordSize;
    if (record.size() < size) {
        return SettingsLoad::Damaged; // the flash couldn't be read, or isn't there
    }
    if (std::ranges::all_of(record.first(size), [](std::uint8_t byte) { return byte == 0xFF; })) {
        return SettingsLoad::Nothing;
    }
    proto::ByteReader r{record};
    if (r.u32() != kSettingsMagic) {
        return SettingsLoad::Damaged;
    }
    const std::uint32_t layout = r.u32();
    const std::size_t count = r.u16();
    // The record's own size, from its own count: its CRC is what tells a record for another
    // settings list from one that is damaged.
    const std::size_t its_size = kHeaderSize + (4 * count) + kCrcSize;
    if (record.size() < its_size) {
        return SettingsLoad::Damaged;
    }
    proto::ByteReader crc_reader{record.subspan(its_size - kCrcSize, kCrcSize)};
    if (crc_reader.u32() != proto::crc32(record.first(its_size - kCrcSize))) {
        return SettingsLoad::Damaged;
    }
    if (layout != layout_id() || count != kSettingCount) {
        return SettingsLoad::OtherList;
    }
    fc::Config loaded = cfg;
    for (std::size_t i = 0; i < kSettingCount; ++i) {
        if (!set_setting(loaded, i, r.f32())) {
            return SettingsLoad::Damaged; // NaN or infinity: not ours
        }
    }
    cfg = loaded;
    return SettingsLoad::Loaded;
}

bool decode_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept {
    return load_settings(record, cfg) == SettingsLoad::Loaded;
}

} // namespace fw
