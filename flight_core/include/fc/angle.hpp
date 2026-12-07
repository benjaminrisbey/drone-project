// Angle mode (roadmap A1.9): the sticks set a tilt angle, and the quad levels itself when they are
// let go. The angle loop is a P controller: angle error times a gain becomes the rate setpoint for
// the rate loop (A1.6), which does the rest. Yaw stays rate-controlled.
//
// Its setpoint is an fc::AttitudeCommand, the type a navigation layer would send too, so the
// pilot's sticks are just one source of commands.
#pragma once

#include "fc/interface.hpp"
#include "fc/quaternion.hpp"
#include "fc/types.hpp"

namespace fc {

struct AngleConfig {
    // Full stick, and the most any command may ask for: the plan's max_tilt. 55 degrees, close to
    // Betaflight's angle mode: tilted that far the quad can accelerate at g tan 55 = 14 m/s^2, so
    // angle mode isn't sluggish. Navigation asks for far less.
    float max_tilt_deg{55.0F};
    // Rate setpoint (dps) per degree of angle error: 6 per second gives about a 0.2 s time
    // constant, so letting go levels the quad well inside a second.
    float kp{6.0F};
    // The most the angle loop asks the rate loop for, so a big error doesn't become a violent flip.
    float max_rate_dps{300.0F};
};

// Angle mode's command from the sticks: roll and pitch angles (stick times max_tilt_deg, through
// fc::stick_demand, so pitch forward is nose down), yaw rate (stick times max_yaw_rate_dps) and
// throttle. t_us is left at 0: the pilot's commands are always fresh.
[[nodiscard]] AttitudeCommand attitude_command_from_rc(const RcInput& rc, const AngleConfig& cfg,
                                                       float max_yaw_rate_dps) noexcept;

// Returns `deg` wrapped into -180 .. 180.
[[nodiscard]] float wrap_deg(float deg) noexcept;

// The body rate setpoint, in dps, that brings `attitude` to `cmd`: for roll and pitch, kp times
// the angle error (the commanded angle first held within max_tilt_deg, the roll error wrapped so
// an upside-down quad rights itself the short way), held within max_rate_dps; for yaw, the
// command's rate as it is.
[[nodiscard]] Vec3 angle_rate_setpoint_dps(const AttitudeCommand& cmd, const Euler& attitude,
                                           const AngleConfig& cfg) noexcept;

} // namespace fc
