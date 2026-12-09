#pragma once

// The sticks at the bottom middle, as the FPV simulators show them: two boxes, the left for the
// throttle (up and down) and yaw (side to side), the right for pitch and roll, as on a mode 2
// radio. Each dot is where its stick is, before any deadband or expo. Only drone_sim links this.

#include "input/joystick.hpp"

namespace sim::hud {

void draw_sticks(const StickPositions& sticks);

} // namespace sim::hud
