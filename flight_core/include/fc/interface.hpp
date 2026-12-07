// The contract between stabilisation (flight_core) and navigation (nav_core).
//
// Changing this file changes what both sides rely on. It is listed in
// .github/CODEOWNERS so a change needs review from both workstreams.
// The rules that go with these types are in docs/drone-fc-plan.typ, section
// "Interface between stabilisation and navigation".
#pragma once

#include <cstdint>

namespace fc {

// Produced by the pilot (via the radio) or by navigation; consumed by the angle loop.
struct AttitudeCommand {
    float roll_deg{};     // target roll angle,  + = right side down
    float pitch_deg{};    // target pitch angle, + = nose up
    float yaw_rate_dps{}; // target yaw rate,    + = clockwise seen from above
    float throttle{};     // collective thrust, 0 .. 1
    std::uint32_t t_us{}; // time the command was produced, microseconds
};

enum class NavState : std::uint8_t {
    Idle,
    Climb,
    Turn,
    Return,
    Hover,
    Descend,
    Landed,
    EmergencyDescent,
};

struct NavStatus {
    bool wants_control{}; // navigation is in an active return-to-home state
    bool healthy{};       // estimator converged, GPS fix good, home recorded
    NavState state{NavState::Idle};
};

} // namespace fc
