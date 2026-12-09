// The command the angle loop flies: a tilt, a yaw rate and a throttle.
//
// Today it always comes from the pilot's sticks (attitude_command_from_rc, angle.hpp). It is also
// the hook for the possible GPS return-to-home extension: a navigation layer would send this same
// command, under the rules on the wiki's GPS extension page (docs/design/gps-extension.md,
// "Rules"), such as ignoring a command older than 100 ms. Nothing in flight_core applies those
// rules yet.
#pragma once

#include <cstdint>

namespace fc {

struct AttitudeCommand {
    float roll_deg{};     // target roll angle,  + = right side down
    float pitch_deg{};    // target pitch angle, + = nose up
    float yaw_rate_dps{}; // target yaw rate,    + = clockwise seen from above
    float throttle{};     // collective thrust, 0 .. 1
    std::uint32_t t_us{}; // when the command was made, microseconds (0 from the sticks)
};

} // namespace fc
