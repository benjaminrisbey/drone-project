// Shaping the radio's stick values before they become setpoints, and reading its MODE switch.
#pragma once

#include "fc/types.hpp"

namespace fc {

// The MODE switch's position, -1 (down) .. +1 (up), that it reads as angle mode at and below, as
// Betaflight is set up on our Lucid H7 (`aux 1 1 1 900 1200`: angle mode on channel 6 from 900
// to 1200 us, which is -0.6 here). So down is angle mode, and the middle and up are acro.
inline constexpr float kAngleModeAtOrBelow = -0.6F;

// The mode for a MODE switch position, -1 .. +1. The firmware and both simulators read the
// switch through this, so they can't disagree. A position that isn't a number reads as angle.
[[nodiscard]] Mode mode_from_switch(float position) noexcept;

// Whether the MODE switch asks for return to home: up. Nothing acts on it yet.
[[nodiscard]] bool rth_from_switch(float position) noexcept;

// Returns value limited to the range -1 to +1.
[[nodiscard]] float clamp_unit(float value) noexcept;

// Returns the stick value with the deadband removed, still reaching +-1 at full stick.
[[nodiscard]] float apply_deadband(float value, float deadband) noexcept;

// Returns the stick value bent by expo (0: unchanged, 1: cubed).
[[nodiscard]] float apply_expo(float value, float expo) noexcept;

// Returns the command for a raw stick reading: clamped, then deadband, then expo.
[[nodiscard]] float stick_to_command(float raw, float deadband, float expo) noexcept;

// Betaflight's "Actual" rates (fc/rc.c, applyActualRates): the rotation rate, deg/s, for a stick
// at -1 .. +1 (held there). `center_dps` is how fast the rate grows at the centre, per unit of
// stick; `max_dps` is the rate at full stick; `expo`, 0 .. 1, pushes the growth between them out
// towards the ends:
//   rate = stick center + (max - center) |stick| (stick^5 expo + stick (1 - expo))
// With center = max the rate is simply stick max. If center is above max, full stick gives
// center, as in Betaflight.
[[nodiscard]] float actual_rate_dps(float stick, float center_dps, float max_dps,
                                    float expo) noexcept;

} // namespace fc
