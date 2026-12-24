// Angle mode: the sticks set a tilt angle, and the quad levels itself when they are let go. The
// angle loop is a P controller: angle error times a gain becomes the rate setpoint for the rate
// loop (rate_controller.hpp), which does the rest. Yaw stays rate-controlled.
//
// Its setpoint is an fc::AttitudeCommand, the type a navigation layer would send too, so the
// pilot's sticks are just one source of commands.
#pragma once

#include "fc/interface.hpp"
#include "fc/quaternion.hpp"
#include "fc/rate_controller.hpp"
#include "fc/types.hpp"

namespace fc {

struct AngleConfig {
    // Full stick, and the most any command may ask for. 55 degrees is close to Betaflight's angle
    // mode: tilted that far the quad can accelerate at g tan 55 = 14 m/s^2, so angle mode isn't
    // sluggish. Navigation asks for far less.
    float max_tilt_deg{55.0F};
    // Rate setpoint (dps) per degree of angle error: 6 per second gives about a 0.2 s time
    // constant, so letting go levels the quad well inside a second.
    float kp{6.0F};
    // The most the angle loop asks the rate loop for, so a big error doesn't become a violent flip.
    float max_rate_dps{300.0F};
    // The roll and pitch the estimate reads with the quad standing level, which angle mode then
    // holds as level. Without them, an IMU that doesn't sit quite flat in the frame makes angle
    // mode hold that tilt, and the quad drifts. Betaflight's angle trims.
    float trim_roll_deg{};
    float trim_pitch_deg{};
    // After arming, angle mode levels the quad with only a share of its force, in proportion to
    // the throttle (none with it down), until the throttle first reaches this; then in full until
    // it disarms. Standing armed on a slope, the quad would otherwise level itself on the ground:
    // at full force, 10 degrees of slope runs one side's motors at 66 % with the throttle down.
    // Betaflight's air mode starts at the same 25 %. Below it the rate loop still holds the
    // attitude, so a quad that lifts off sooner flies, levelling more gently. 0 means full force
    // at once. In either mode, until then the rate loop's I terms are also cleared while the
    // throttle is below rates.i_throttle_min, as they are in Betaflight before its air mode starts.
    //
    // Failsafe flies with the throttle down, so there the share goes by the highest throttle
    // since arming instead: a quad in the air has had its hover throttle at least. Keep this
    // below the throttle the quad hovers at, and both level in full from the take-off on.
    float takeoff_throttle{0.25F};
};

// Angle mode's command from the sticks, as Betaflight's angle mode reads them (flight/pid.c,
// pidLevel): each stick through the acro rates (fc::rate_setpoint_dps, so pitch forward is nose
// down), as a share of the rate at full stick, times max_tilt_deg for roll and pitch; the yaw
// rate as acro's; and the throttle. So the rates' expo shapes angle mode's sticks too, and full
// stick is max_tilt_deg. t_us is left at 0: the pilot's commands are always fresh.
[[nodiscard]] AttitudeCommand attitude_command_from_rc(const RcInput& rc, const AngleConfig& cfg,
                                                       const RateConfig& rates) noexcept;

// The same from the rate the sticks ask for (fc::rate_setpoint_dps, or that smoothed) and the
// throttle: what attitude_command_from_rc() makes of them.
[[nodiscard]] AttitudeCommand attitude_command_from_rates(Vec3 stick_rate_dps, float throttle,
                                                          const AngleConfig& cfg,
                                                          const RateConfig& rates) noexcept;

// Returns `deg` wrapped into -180 .. 180.
[[nodiscard]] float wrap_deg(float deg) noexcept;

// The body rate setpoint, in dps, that brings `attitude` to `cmd`: for roll and pitch, kp times
// the angle error (the commanded angle first held within max_tilt_deg, the attitude measured from
// the trims, the roll error wrapped so an upside-down quad rights itself the short way), held
// within max_rate_dps; for yaw, the command's rate as it is.
[[nodiscard]] Vec3 angle_rate_setpoint_dps(const AttitudeCommand& cmd, const Euler& attitude,
                                           const AngleConfig& cfg) noexcept;

} // namespace fc
