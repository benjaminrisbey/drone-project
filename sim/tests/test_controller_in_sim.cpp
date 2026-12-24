#include <catch2/catch_test_macros.hpp>

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>
#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>
#include <sim/step_clock.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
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
            // What the simulation's radio sent: the sticks, with the frame's count.
            const fc::MotorOutputs twin_out =
                twin.update(s.imu_sample, s.rc_sent, flight_test::kDt);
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

// ---------------------------------------------------------------------------
// The same controller at 8 kHz, the rate our board's firmware flies it at and the simulation
// steps at, and at 1 kHz, the step fc::Config has unless told another
// ---------------------------------------------------------------------------

namespace {

// The simulation with its controller set up for a step of `dt`, as the firmware sets it up
// (app/main.cpp) and sim::controller_config() does for the simulation's own step: told the step
// it will be given, and how many gyro readings make the second its calibration averages.
sim::SimState set_up_for(float dt) {
    sim::SimState s;
    fc::Config cfg;
    cfg.loop_dt = dt;
    cfg.calibration.samples = static_cast<std::uint32_t>(std::lround(1.0F / dt));
    s.controller = fc::FlightController{cfg};
    return s;
}

int run_at(sim::SimState& s, const fc::RcInput& rc, float seconds, float dt) {
    int hard_hits = 0;
    const int steps = static_cast<int>(std::lround(seconds / dt));
    for (int i = 0; i < steps; ++i) {
        hard_hits += sim::step(s, rc, dt) ? 1 : 0;
    }
    return hard_hits;
}

struct FlownAt {
    bool calibrated_early{}; // 0.9 s after power-up
    bool calibrated{};       // 1.1 s after
    float hover_tilt_deg{};  // the most, over 5 s of hovering hands-off in angle mode
    float roll_rate_dps{};   // 0.3 s into a 200 deg/s roll, in acro
    int hard_hits{};
};

// The careful pilot's start (flight_helpers.hpp), a hover in angle mode, then a roll in acro, all
// at one step.
FlownAt fly_at(float dt) {
    FlownAt out;
    sim::SimState s = set_up_for(dt);
    fc::RcInput rc = flight_test::idle(fc::Mode::Angle);
    out.hard_hits += run_at(s, rc, 0.9F, dt);
    out.calibrated_early = s.controller.state().calibrated;
    out.hard_hits += run_at(s, rc, 0.2F, dt);
    out.calibrated = s.controller.state().calibrated;
    out.hard_hits += run_at(s, rc, 0.4F, dt);
    rc.arm_switch = true;
    out.hard_hits += run_at(s, rc, 0.01F, dt);
    s.quad.state().position_m.z = -100.0F;
    s.quad.state().on_ground = false;
    rc.throttle = flight_test::hover_throttle(s);
    const int steps = static_cast<int>(std::lround(5.0F / dt));
    for (int i = 0; i < steps; ++i) {
        out.hard_hits += sim::step(s, rc, dt) ? 1 : 0;
        out.hover_tilt_deg =
            std::max(out.hover_tilt_deg, fc::rad_to_deg(fc::tilt_rad(s.quad.state().attitude)));
    }
    const fc::RateConfig r;
    rc.mode = fc::Mode::Acro;
    rc.roll = flight_test::stick_for_rate(200.0F, r.center_dps.x, r.max_rate_dps.x, r.expo.x);
    out.hard_hits += run_at(s, rc, 0.3F, dt);
    out.roll_rate_dps = fc::rad_to_deg(s.quad.state().rate_rps.x);
    return out;
}

} // namespace

TEST_CASE("controller in the sim: the simulation's radio sends a new frame 150 times a second",
          "[controller_in_sim]") {
    // The controller takes the sticks in once a frame, as it does a real radio's: the frames
    // are counted from 1, one at a time, and a second of steps sees 150 of them.
    sim::SimState s;
    const fc::RcInput rc{};
    sim::step(s, rc, sim::kStepDt);
    CHECK(s.rc_sent.frame == 1);
    std::uint32_t last = s.rc_sent.frame;
    int new_frames = 0;
    for (int i = 1; i < sim::kStepHz; ++i) {
        sim::step(s, rc, sim::kStepDt);
        if (s.rc_sent.frame != last) {
            REQUIRE(s.rc_sent.frame == last + 1);
            ++new_frames;
            last = s.rc_sent.frame;
        }
    }
    // The 150th comes at the very end of the second, give or take a step's rounding.
    CHECK(new_frames >= 149);
    CHECK(new_frames <= 150);
}

TEST_CASE("controller in the sim: with its radio's rate at 0, the simulation passes on the "
          "caller's own frame count",
          "[controller_in_sim]") {
    // For a window that knows when it read the sticks, and counts the frames itself.
    sim::SimState s;
    s.radio_hz = 0.0F;
    fc::RcInput rc{};
    rc.frame = 41;
    sim::step(s, rc, sim::kStepDt);
    CHECK(s.rc_sent.frame == 41);
    rc.frame = 42;
    sim::step(s, rc, sim::kStepDt);
    CHECK(s.rc_sent.frame == 42);
}

TEST_CASE("controller in the sim: at 8 kHz the gyro's calibration still takes a second",
          "[controller_in_sim]") {
    const FlownAt fast = fly_at(sim::kStepDt);
    CHECK_FALSE(fast.calibrated_early);
    CHECK(fast.calibrated);
}

TEST_CASE("controller in the sim: flown at 8 kHz it hovers and rolls as it does at 1 kHz",
          "[controller_in_sim]") {
    // Nothing in the controller counts steps for time: every filter and timer is given the
    // step. So the same settings fly the same at either rate.
    const FlownAt slow = fly_at(0.001F);
    const FlownAt fast = fly_at(sim::kStepDt);
    INFO("1 kHz: tilt " << slow.hover_tilt_deg << " deg, roll " << slow.roll_rate_dps << " dps");
    INFO("8 kHz: tilt " << fast.hover_tilt_deg << " deg, roll " << fast.roll_rate_dps << " dps");
    CHECK(slow.hard_hits == 0);
    CHECK(fast.hard_hits == 0);
    CHECK(slow.hover_tilt_deg < 1.0F);
    CHECK(fast.hover_tilt_deg < 1.0F);
    CHECK(std::fabs(slow.roll_rate_dps - 200.0F) < 20.0F);
    CHECK(std::fabs(fast.roll_rate_dps - 200.0F) < 20.0F);
    CHECK(std::fabs(fast.roll_rate_dps - slow.roll_rate_dps) < 5.0F);
}
