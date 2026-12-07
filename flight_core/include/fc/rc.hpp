// Shaping the radio's stick values before they become setpoints.
#pragma once

namespace fc {

// Returns value limited to the range -1 to +1.
[[nodiscard]] float clamp_unit(float value) noexcept;

// Returns the stick value with the deadband removed, still reaching +-1 at full stick.
[[nodiscard]] float apply_deadband(float value, float deadband) noexcept;

// Returns the stick value bent by expo (0: unchanged, 1: cubed).
[[nodiscard]] float apply_expo(float value, float expo) noexcept;

// Returns the command for a raw stick reading: clamped, then deadband, then expo.
[[nodiscard]] float stick_to_command(float raw, float deadband, float expo) noexcept;

} // namespace fc
