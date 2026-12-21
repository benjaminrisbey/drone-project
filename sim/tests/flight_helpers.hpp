#pragma once

// Helpers for the closed-loop tests, which fly the whole simulation (sim::step) the way a pilot
// would. They only touch the sticks, the quad's true state and the controller's state, so they keep
// working whatever changes inside the loop.

#include <sim/motor.hpp>
#include <sim/simulation.hpp>

#include <fc/rc.hpp>
#include <fc/types.hpp>

#include <cmath>
#include <optional>
#include <vector>

namespace flight_test {

inline constexpr float kDt = sim::kStepDt; // the simulation's fixed step: 125 us, 8 kHz

// The stick, -1 .. +1, that asks for `rate_dps` through these rates (fc::actual_rate_dps): the
// curve run backwards, by halving, since it only ever rises.
inline float stick_for_rate(float rate_dps, float center_dps, float max_dps, float expo) {
    const float want = std::fabs(rate_dps);
    float low = 0.0F;
    float high = 1.0F;
    for (int i = 0; i < 40; ++i) {
        const float mid = 0.5F * (low + high);
        if (fc::actual_rate_dps(mid, center_dps, max_dps, expo) < want) {
            low = mid;
        } else {
            high = mid;
        }
    }
    const float stick = 0.5F * (low + high);
    return rate_dps < 0.0F ? -stick : stick;
}

// Sticks centred, throttle down, ARM off, the radio link up.
inline fc::RcInput idle(fc::Mode mode = fc::Mode::Acro) {
    fc::RcInput rc;
    rc.mode = mode;
    rc.link_ok = true;
    return rc;
}

// The whole steps in `seconds` of simulated time. The tests say how long, never how many steps:
// a step is whatever the simulation's is.
inline int steps_in(float seconds) {
    return static_cast<int>(std::lround(seconds / kDt));
}

// Steps the simulation for `seconds` with the same sticks. Returns the hits the steps reported
// that would have crashed a real quad (what sim::step returns), in order.
inline std::vector<sim::HardHit> run(sim::SimState& s, const fc::RcInput& rc, float seconds) {
    std::vector<sim::HardHit> hits;
    const int steps = steps_in(seconds);
    for (int i = 0; i < steps; ++i) {
        if (const std::optional<sim::HardHit> hit = sim::step(s, rc, kDt)) {
            hits.push_back(*hit);
        }
    }
    return hits;
}

// The throttle that holds the quad in a hover.
inline float hover_throttle(const sim::SimState& s) {
    return sim::hover_command(s.quad.params());
}

// Arms the way a careful pilot does, and the way the controller insists on: 1.5 s on the ground
// with ARM off and the throttle down (the gyro calibrates in the first second), then ARM on with
// the throttle still down. Then puts the quad `altitude_m` up, still and level, and lets it settle
// for 0.5 s at hover throttle. Returns the sticks it is left flying on.
inline fc::RcInput take_off(sim::SimState& s, fc::Mode mode = fc::Mode::Acro,
                            float altitude_m = 20.0F) {
    fc::RcInput rc = idle(mode);
    run(s, rc, 1.5F);
    rc.arm_switch = true;
    run(s, rc, 0.01F);
    sim::QuadState& q = s.quad.state();
    q.position_m.z = -altitude_m;
    q.on_ground = false;
    rc.throttle = hover_throttle(s);
    run(s, rc, 0.5F);
    return rc;
}

} // namespace flight_test
