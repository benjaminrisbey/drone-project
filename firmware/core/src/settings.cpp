#include "fw/settings.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace fw {

namespace {

// One row of the table: what the settings page is told about a setting, and two functions that
// find the setting's number inside a Config: one to change it, and one to read it from a Config
// that mustn't change.
struct Row {
    using Field = float& (*)(fc::Config&);
    using Value = const float& (*)(const fc::Config&);

    constexpr Row(std::string_view name, std::string_view unit, float lowest, float highest,
                  Field field_of, Value value_of) noexcept
        : info{.name = name, .unit = unit, .lowest = lowest, .highest = highest}, field{field_of},
          value{value_of} {}

    SettingInfo info;
    Field field;
    Value value;
};

// The two functions for one member of a Config, however deeply it is nested, as a Row's last
// two arguments: FW_FIELD(rates.roll.kp) is a function that returns `c.rates.roll.kp` by
// reference, and one that does the same for a const Config. (A lambda that captures nothing
// turns into a plain function pointer.) Returning `float&` means a member that isn't a float
// doesn't compile, instead of being quietly converted.
#define FW_FIELD(path)                                                                             \
    ([](fc::Config& c) -> float& { return c.path; }),                                              \
        ([](const fc::Config& c) -> const float& { return c.path; })

// The most a rate-loop gain may be. Betaflight's own limit is 250 for each, and its defaults (P
// 45, I 80, D 30) are our 0.00144, 0.0196 and 0.000016: so its 250 is our 0.008 for P and
// 0.00013 for D, and I's limit is a little under its 0.061. A decimal point that slips one
// place, 0.0144 for 0.00144, is past the limit, and the settings page refuses it. The test of
// this table holds every gain's limit under ten times its default.
constexpr float kMostKp = 0.008F;
constexpr float kMostKi = 0.05F;
constexpr float kMostKd = 0.00013F;

// The order is the settings' numbers on the link. The limits are what the settings page lets a
// pilot type: wide enough to tune with, narrow enough that a slip of the finger is refused.
constexpr std::array kRows{
    // Flying
    Row{"rates.max_rate_dps.roll", "deg/s", 100.0F, 2000.0F, FW_FIELD(rates.max_rate_dps.x)},
    Row{"rates.max_rate_dps.pitch", "deg/s", 100.0F, 2000.0F, FW_FIELD(rates.max_rate_dps.y)},
    Row{"rates.max_rate_dps.yaw", "deg/s", 100.0F, 2000.0F, FW_FIELD(rates.max_rate_dps.z)},
    Row{"angle.max_tilt_deg", "deg", 10.0F, 80.0F, FW_FIELD(angle.max_tilt_deg)},
    // Not 0: failsafe flies angle mode, and with no gain it wouldn't level.
    Row{"angle.kp", "", 1.0F, 20.0F, FW_FIELD(angle.kp)},
    Row{"angle.max_rate_dps", "deg/s", 50.0F, 1000.0F, FW_FIELD(angle.max_rate_dps)},
    // The rate loop
    Row{"rates.roll.kp", "", 0.0F, kMostKp, FW_FIELD(rates.roll.kp)},
    Row{"rates.roll.ki", "", 0.0F, kMostKi, FW_FIELD(rates.roll.ki)},
    Row{"rates.roll.kd", "", 0.0F, kMostKd, FW_FIELD(rates.roll.kd)},
    Row{"rates.roll.i_limit", "", 0.0F, 1.0F, FW_FIELD(rates.roll.i_limit)},
    Row{"rates.roll.output_limit", "", 0.0F, 1.0F, FW_FIELD(rates.roll.output_limit)},
    Row{"rates.roll.d_cutoff_hz", "Hz", 0.0F, 500.0F, FW_FIELD(rates.roll.d_cutoff_hz)},
    Row{"rates.pitch.kp", "", 0.0F, kMostKp, FW_FIELD(rates.pitch.kp)},
    Row{"rates.pitch.ki", "", 0.0F, kMostKi, FW_FIELD(rates.pitch.ki)},
    Row{"rates.pitch.kd", "", 0.0F, kMostKd, FW_FIELD(rates.pitch.kd)},
    Row{"rates.pitch.i_limit", "", 0.0F, 1.0F, FW_FIELD(rates.pitch.i_limit)},
    Row{"rates.pitch.output_limit", "", 0.0F, 1.0F, FW_FIELD(rates.pitch.output_limit)},
    Row{"rates.pitch.d_cutoff_hz", "Hz", 0.0F, 500.0F, FW_FIELD(rates.pitch.d_cutoff_hz)},
    Row{"rates.yaw.kp", "", 0.0F, kMostKp, FW_FIELD(rates.yaw.kp)},
    Row{"rates.yaw.ki", "", 0.0F, kMostKi, FW_FIELD(rates.yaw.ki)},
    Row{"rates.yaw.kd", "", 0.0F, kMostKd, FW_FIELD(rates.yaw.kd)},
    Row{"rates.yaw.i_limit", "", 0.0F, 1.0F, FW_FIELD(rates.yaw.i_limit)},
    Row{"rates.yaw.output_limit", "", 0.0F, 1.0F, FW_FIELD(rates.yaw.output_limit)},
    Row{"rates.yaw.d_cutoff_hz", "Hz", 0.0F, 500.0F, FW_FIELD(rates.yaw.d_cutoff_hz)},
    Row{"rates.i_throttle_min", "", 0.0F, 0.5F, FW_FIELD(rates.i_throttle_min)},
    // Sensing
    Row{"gyro_cutoff_hz", "Hz", 0.0F, 500.0F, FW_FIELD(gyro_cutoff_hz)},
    // The motors
    Row{"motor_idle", "", 0.0F, 0.2F, FW_FIELD(motor_idle)},
    // Angle mode's level, after the rest so that their numbers stay as they were: set each to
    // what the live view reads with the quad standing level.
    Row{"angle.trim_roll_deg", "deg", -10.0F, 10.0F, FW_FIELD(angle.trim_roll_deg)},
    Row{"angle.trim_pitch_deg", "deg", -10.0F, 10.0F, FW_FIELD(angle.trim_pitch_deg)},
    // The rest of Betaflight's "Actual" rates, beside rates.max_rate_dps at the top, and within
    // Betaflight's own limits for them: its centre sensitivity and its expo.
    Row{"rates.center_dps.roll", "deg/s", 10.0F, 2000.0F, FW_FIELD(rates.center_dps.x)},
    Row{"rates.center_dps.pitch", "deg/s", 10.0F, 2000.0F, FW_FIELD(rates.center_dps.y)},
    Row{"rates.center_dps.yaw", "deg/s", 10.0F, 2000.0F, FW_FIELD(rates.center_dps.z)},
    Row{"rates.expo.roll", "", 0.0F, 1.0F, FW_FIELD(rates.expo.x)},
    Row{"rates.expo.pitch", "", 0.0F, 1.0F, FW_FIELD(rates.expo.y)},
    Row{"rates.expo.yaw", "", 0.0F, 1.0F, FW_FIELD(rates.expo.z)},
    // Feedforward: the push a moving stick gives, per degree a second of its speed each second.
    // Up to four times Betaflight's default.
    Row{"rates.roll.kf", "", 0.0F, 0.00007F, FW_FIELD(rates.roll.kf)},
    Row{"rates.pitch.kf", "", 0.0F, 0.00007F, FW_FIELD(rates.pitch.kf)},
    Row{"rates.yaw.kf", "", 0.0F, 0.00007F, FW_FIELD(rates.yaw.kf)},
    // 0 turns I-term relax off. Betaflight's own limits: 1 to 50.
    Row{"rates.iterm_relax_cutoff_hz", "Hz", 0.0F, 50.0F, FW_FIELD(rates.iterm_relax_cutoff_hz)},
    // How much of D comes off by full throttle, and the throttle it starts at.
    Row{"rates.tpa_rate", "", 0.0F, 1.0F, FW_FIELD(rates.tpa_rate)},
    Row{"rates.tpa_breakpoint", "", 0.0F, 0.99F, FW_FIELD(rates.tpa_breakpoint)},
    // The sticks' smoothing: Betaflight's rc_smoothing_auto_factor, 0 the lightest.
    Row{"sticks.smoothing_factor", "", 0.0F, 250.0F, FW_FIELD(sticks.smoothing_factor)},
    // The accelerometer's level offsets: what CALIBRATE measures (settings_link.hpp). The limit
    // is the flight controller's own.
    Row{"accel.offset_g.x", "g", -fc::kAccelOffsetMaxG, fc::kAccelOffsetMaxG,
        FW_FIELD(accel_offset_g.x)},
    Row{"accel.offset_g.y", "g", -fc::kAccelOffsetMaxG, fc::kAccelOffsetMaxG,
        FW_FIELD(accel_offset_g.y)},
    Row{"accel.offset_g.z", "g", -fc::kAccelOffsetMaxG, fc::kAccelOffsetMaxG,
        FW_FIELD(accel_offset_g.z)},
};

#undef FW_FIELD

static_assert(kRows.size() == kSettingCount,
              "kSettingCount (settings.hpp) must be the number of rows in this table");

// FNV-1a, 32 bits: a hash that is a few lines long and spreads short names well.
constexpr std::uint32_t name_hash(std::string_view name) noexcept {
    constexpr std::uint32_t kFnvOffset = 2166136261U;
    constexpr std::uint32_t kFnvPrime = 16777619U;
    std::uint32_t hash = kFnvOffset;
    for (const char ch : name) {
        hash = (hash ^ static_cast<std::uint8_t>(ch)) * kFnvPrime;
    }
    return hash;
}

constexpr std::array<std::uint32_t, kSettingCount> kNameHashes = [] {
    std::array<std::uint32_t, kSettingCount> hashes{};
    for (std::size_t i = 0; i < kSettingCount; ++i) {
        hashes[i] = name_hash(kRows[i].info.name);
    }
    return hashes;
}();

// A saved value is given to the setting whose name has its hash, so two names with one hash
// would swap or lose values. If a new name ever collides, this stops the build: pick another.
constexpr bool hashes_differ() noexcept {
    for (std::size_t i = 0; i < kSettingCount; ++i) {
        for (std::size_t j = i + 1; j < kSettingCount; ++j) {
            if (kNameHashes[i] == kNameHashes[j]) {
                return false;
            }
        }
    }
    return true;
}
static_assert(hashes_differ(), "two settings' names have the same hash: rename one");

constexpr fc::Config kDefaults{};

} // namespace

std::size_t setting_count() noexcept {
    return kSettingCount;
}

std::optional<SettingInfo> setting_info(std::size_t index) noexcept {
    if (index >= kRows.size()) {
        return std::nullopt;
    }
    return kRows[index].info;
}

float setting_value(const fc::Config& cfg, std::size_t index) noexcept {
    if (index >= kRows.size()) {
        return 0.0F;
    }
    return kRows[index].value(cfg);
}

float setting_default(std::size_t index) noexcept {
    return setting_value(kDefaults, index);
}

std::optional<float> set_setting(fc::Config& cfg, std::size_t index, float value) noexcept {
    if (index >= kRows.size() || !std::isfinite(value)) {
        return std::nullopt;
    }
    const Row& row = kRows[index];
    const float kept = std::clamp(value, row.info.lowest, row.info.highest);
    row.field(cfg) = kept;
    return kept;
}

std::uint32_t setting_name_hash(std::size_t index) noexcept {
    return index < kNameHashes.size() ? kNameHashes[index] : 0U;
}

std::optional<std::size_t> setting_with_name_hash(std::uint32_t hash) noexcept {
    for (std::size_t i = 0; i < kNameHashes.size(); ++i) {
        if (kNameHashes[i] == hash) {
            return i;
        }
    }
    return std::nullopt;
}

bool same_settings(const fc::Config& a, const fc::Config& b) noexcept {
    for (std::size_t i = 0; i < kRows.size(); ++i) {
        if (setting_value(a, i) != setting_value(b, i)) {
            return false;
        }
    }
    return true;
}

} // namespace fw
