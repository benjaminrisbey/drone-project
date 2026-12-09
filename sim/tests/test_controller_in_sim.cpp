#include <catch2/catch_test_macros.hpp>

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

// The simulation adds no control of its own: a second FlightController, fed the same IMU samples
// and sticks as the one inside the simulation, must send exactly the same motor commands, step for
// step, through a whole flight.

namespace {

// Part of a flight: these sticks for this long.
struct Phase {
    float seconds{};
    fc::RcInput rc;
};

// Calibrate, arm, climb, roll in acro, lean and yaw in angle mode, lose the link and get it back,
// then disarm.
std::vector<Phase> flight(float hover_throttle) {
    std::vector<Phase> phases;
    fc::RcInput rc = flight_test::idle(fc::Mode::Acro);
    phases.push_back({.seconds = 1.5F, .rc = rc});
    rc.arm_switch = true;
    phases.push_back({.seconds = 0.2F, .rc = rc});
    rc.throttle = 0.45F;
    phases.push_back({.seconds = 1.0F, .rc = rc});
    rc.throttle = hover_throttle;
    rc.roll = 0.3F;
    phases.push_back({.seconds = 0.3F, .rc = rc});
    rc.roll = -0.3F;
    phases.push_back({.seconds = 0.3F, .rc = rc});
    rc.roll = 0.0F;
    rc.mode = fc::Mode::Angle;
    rc.pitch = 0.5F;
    phases.push_back({.seconds = 1.0F, .rc = rc});
    rc.pitch = 0.0F;
    rc.yaw = 0.4F;
    phases.push_back({.seconds = 0.5F, .rc = rc});
    rc.yaw = 0.0F;
    rc.link_ok = false;
    phases.push_back({.seconds = 0.5F, .rc = rc});
    rc.link_ok = true;
    phases.push_back({.seconds = 0.5F, .rc = rc});
    rc.arm_switch = false;
    phases.push_back({.seconds = 0.2F, .rc = rc});
    return phases;
}

} // namespace

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("controller in the sim: the simulation's motor commands are exactly update()'s",
          "[controller_in_sim]") {
    sim::SimState s;
    fc::FlightController twin(s.controller.config());
    float highest_m = 0.0F;
    bool saw_angle = false;
    bool saw_failsafe = false;
    int hard_hits = 0;
    for (const Phase& phase : flight(flight_test::hover_throttle(s))) {
        const auto steps = std::lround(phase.seconds / flight_test::kDt);
        for (long i = 0; i < steps; ++i) {
            const std::optional<sim::HardHit> hit = sim::step(s, phase.rc, flight_test::kDt);
            const fc::State& fc_state = s.controller.state();
            const fc::MotorOutputs twin_out = twin.update(s.imu_sample, phase.rc, flight_test::kDt);
            REQUIRE(twin_out.m == fc_state.motors.m);
            highest_m = std::max(highest_m, -s.quad.state().position_m.z);
            saw_angle = saw_angle || (fc_state.arm_state != fc::ArmState::Disarmed &&
                                      fc_state.mode == fc::Mode::Angle);
            saw_failsafe = saw_failsafe || fc_state.arm_state == fc::ArmState::Failsafe;
            hard_hits += hit ? 1 : 0;
        }
    }
    // A real flight, through every part of the controller.
    CHECK(highest_m > 1.0F);
    CHECK(saw_angle);
    CHECK(saw_failsafe);
    CHECK(hard_hits == 0); // nothing a real quad wouldn't have survived
}
