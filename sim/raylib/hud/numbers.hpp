#pragma once

// The numbers at the top left: armed or not and why, the motors, a table of attitude, rates and
// PID terms for each axis, then height and speed, and a note when a hit would have crashed a real
// quad. Only drone_sim links this.

#include "hud/hud.hpp"

namespace sim::hud {

void draw_numbers(const Input& in);

} // namespace sim::hud
