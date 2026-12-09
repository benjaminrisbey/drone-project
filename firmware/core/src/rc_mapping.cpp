#include "fw/rc_mapping.hpp"

#include <fc/rc.hpp>

#include <algorithm>
#include <cstddef>

namespace fw {

namespace {

// The same as the simulator's radio (sim/core/src/radio.cpp).
constexpr float kStickDeadband = 0.03F;
constexpr float kStickExpo = 0.7F;

float unit_or(std::span<const std::uint16_t> channels, std::uint8_t index, float fallback) {
    if (index >= channels.size()) {
        return fallback;
    }
    return channel_to_unit(channels[index]);
}

} // namespace

float channel_to_unit(std::uint16_t us) noexcept {
    const float unit = (static_cast<float>(us) - 1500.0F) / 500.0F;
    return std::clamp(unit, -1.0F, 1.0F);
}

fc::RcInput rc_from_channels(std::span<const std::uint16_t> channels_us, bool link_ok,
                             const ChannelMap& map) noexcept {
    const float roll = unit_or(channels_us, map.roll, 0.0F);
    const float pitch = unit_or(channels_us, map.pitch, 0.0F);
    const float yaw = unit_or(channels_us, map.yaw, 0.0F);
    const float throttle = unit_or(channels_us, map.throttle, -1.0F);
    const float arm = unit_or(channels_us, map.arm, -1.0F);
    const float mode = unit_or(channels_us, map.mode, 0.0F);

    fc::RcInput rc{};
    rc.roll = fc::stick_to_command(roll, kStickDeadband, kStickExpo);
    rc.pitch = fc::stick_to_command(pitch, kStickDeadband, kStickExpo);
    rc.yaw = fc::stick_to_command(yaw, kStickDeadband, kStickExpo);
    rc.throttle = std::clamp((throttle + 1.0F) / 2.0F, 0.0F, 1.0F);
    rc.arm_switch = arm > 0.0F;
    rc.mode = mode < -0.5F ? fc::Mode::Acro : fc::Mode::Angle;
    rc.rth_switch = mode > 0.5F;
    rc.link_ok = link_ok;
    return rc;
}

} // namespace fw
