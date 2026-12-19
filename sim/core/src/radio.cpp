#include "sim/radio.hpp"

#include <fc/rc.hpp>

#include <cstddef>
#include <span>

namespace sim {

namespace {

// Axis `index` of `axes`, or `missing` if there is no such axis.
float axis(std::span<const float> axes, int index, float missing = 0.0F) {
    if (index < 0 || static_cast<std::size_t>(index) >= axes.size()) {
        return missing;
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
    // The sticks as they are, as the firmware passes them on (fw::rc_from_channels): the curve
    // that gives them their feel is the rates', in the flight controller (fc::RateConfig).
    fc::RcInput rc{};
    rc.roll = fc::clamp_unit(roll);
    rc.pitch = fc::clamp_unit(pitch);
    rc.yaw = fc::clamp_unit(yaw);
    rc.throttle = throttle_from_axis(throttle);
    rc.arm_switch = switch_on(arm_switch);
    rc.mode = fc::mode_from_switch(mode_switch);
    rc.rth_switch = fc::rth_from_switch(mode_switch);
    rc.link_ok = true;
    return rc;
}

fc::RcInput rc_input_from_axes(std::span<const float> axes, const AxisLayout& layout) {
    return rc_input_from_axes(axis(axes, layout.roll), axis(axes, layout.pitch),
                              axis(axes, layout.yaw), axis(axes, layout.throttle),
                              axis(axes, layout.arm), axis(axes, layout.mode, -1.0F));
}

} // namespace sim
