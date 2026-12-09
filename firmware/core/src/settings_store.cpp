#include "fw/settings_store.hpp"

#include "fw/settings.hpp"

#include <proto/bytes.hpp>
#include <proto/crc.hpp>

namespace fw {

namespace {

constexpr std::size_t kHeaderSize = 4 + 4 + 2;
constexpr std::size_t kCrcSize = 4;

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
    return kHeaderSize + (4 * setting_count()) + kCrcSize;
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

bool decode_settings(std::span<const std::uint8_t> record, fc::Config& cfg) noexcept {
    const std::size_t size = settings_record_size();
    if (record.size() < size) {
        return false;
    }
    record = record.first(size);
    proto::ByteReader r{record};
    if (r.u32() != kSettingsMagic || r.u32() != layout_id() || r.u16() != setting_count()) {
        return false;
    }
    proto::ByteReader crc_reader{record.last(kCrcSize)};
    if (crc_reader.u32() != proto::crc32(record.first(size - kCrcSize))) {
        return false;
    }
    fc::Config loaded = cfg;
    for (std::size_t i = 0; i < setting_count(); ++i) {
        if (!set_setting(loaded, i, r.f32())) {
            return false; // NaN or infinity: not ours
        }
    }
    cfg = loaded;
    return true;
}

} // namespace fw
