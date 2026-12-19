#pragma once

// The radio as a joystick: its axes, each -1 .. +1, turned into the pilot's input for the flight
// controller.

#include <fc/types.hpp>

#include <span>

namespace sim {

// Which of a joystick's axes is which stick or switch, counted from 0. The order depends on the
// radio and on how it's connected: the Boxer over USB (the defaults) sends the channels in turn,
// while its ExpressLRS module, as a Bluetooth joystick, sends them in another order.
struct AxisLayout {
    int roll{0};
    int pitch{1};
    int throttle{2};
    int yaw{3};
    int arm{4};
    int mode{5};
};

// The throttle, 0 .. 1, for an axis reading of -1 .. +1.
float throttle_from_axis(float axis);

// Whether a two-position switch is on.
bool switch_on(float axis);

// The pilot's input for six axis readings. The sticks go on as they are, as the firmware passes
// the radio's (their feel is the rates', fc::RateConfig); the mode switch flies angle mode when
// it's down and acro otherwise, as on the real quad (fc::mode_from_switch).
fc::RcInput rc_input_from_axes(float roll, float pitch, float yaw, float throttle, float arm_switch,
                               float mode_switch);

// The pilot's input from all of a joystick's axes, picking out the sticks and switches as `layout`
// says. An axis the joystick doesn't have reads 0, but for the MODE switch, which reads down:
// angle mode.
fc::RcInput rc_input_from_axes(std::span<const float> axes, const AxisLayout& layout);

} // namespace sim
