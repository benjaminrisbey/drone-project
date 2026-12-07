// Shaping the radio's stick values before they become setpoints.
#pragma once

namespace fc {

// Returns value limited to the range -1 to +1.
float clamp_unit(float value);

// Returns the stick value with the deadband removed, still reaching +-1 at full stick.
float apply_deadband(float value, float deadband);

// Returns the stick value bent by expo (0: unchanged, 1: cubed).
float apply_expo(float value, float expo);

// Returns the command for a raw stick reading: clamped, then deadband, then expo.
float stick_to_command(float raw, float deadband, float expo);

} // namespace fc
