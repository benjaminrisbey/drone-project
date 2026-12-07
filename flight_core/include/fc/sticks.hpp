// The sticks as body-axis demands (roadmap A1.5): the one place the pilot's stick directions meet
// the body frame's.
#pragma once

#include "fc/types.hpp"

namespace fc {

// Returns the sticks as a demand about each body axis, -1 .. +1, in the Forward-Right-Down frame:
// x roll right, y nose up, z yaw right (clockwise seen from above). The pitch stick is the odd one
// out: pushed forward it reads +1 (A1.1) but asks for the nose to go *down*, so it is negated here,
// and nowhere else.
constexpr Vec3 stick_demand(const RcInput& rc) noexcept {
    return {.x = rc.roll, .y = -rc.pitch, .z = rc.yaw};
}

} // namespace fc
