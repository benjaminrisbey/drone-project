#include "sim/radio.hpp"

#include <fc/rc.hpp>

#include <cstddef>
#include <span>

namespace sim {

namespace {

constexpr float kStickDeadband = 0.03F;
// Expo 0.7 with full stick at 670 degrees per second (fc::RateConfig) gives about 200 per second
// per unit of stick around the centre, like the FPV simulators' default rates.
constexpr float kStickExpo = 0.7F;

// Axis `index` of `axes`, or 0 if there is no such axis.
float axis(std::span<const float> axes, int index) {
    if (index < 0 || static_cast<std::size_t>(index) >= axes.size()) {
        return 0.0F;
    }
    return axes[static_cast<std::size_t>(index)];
}

} // namespace

float throttle_from_axis(float axis) {
    // -1..1 shifted to 0..2, then halved to 0..1.
    const float throttle = (axis + 1.0F) / 2.0F;
    if (throttle > 1.0F) {
        return 1.0F;
    }
    if (throttle < 0.0F) {
        return 0.0F;
    }
    return throttle;
}

bool switch_on(float axis) {
    return axis > 0.0F;
}

fc::RcInput rc_input_from_axes(float roll, float pitch, float yaw, float throttle, float arm_switch,
                               float mode_switch) {
    fc::RcInput rc{};
    rc.roll = fc::stick_to_command(roll, kStickDeadband, kStickExpo);
    rc.pitch = fc::stick_to_command(pitch, kStickDeadband, kStickExpo);
    rc.yaw = fc::stick_to_command(yaw, kStickDeadband, kStickExpo);
    rc.throttle = throttle_from_axis(throttle);
    rc.arm_switch = switch_on(arm_switch);
    rc.mode = mode_switch < -0.5F ? fc::Mode::Acro : fc::Mode::Angle;
    rc.rth_switch = mode_switch > 0.5F;
    rc.link_ok = true;
    return rc;
}

fc::RcInput rc_input_from_axes(std::span<const float> axes, const AxisLayout& layout) {
    return rc_input_from_axes(axis(axes, layout.roll), axis(axes, layout.pitch),
                              axis(axes, layout.yaw), axis(axes, layout.throttle),
                              axis(axes, layout.arm), axis(axes, layout.mode));
}

} // namespace sim
