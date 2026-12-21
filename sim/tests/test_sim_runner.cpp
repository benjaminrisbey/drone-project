#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/motor.hpp>
#include <sim/sim_runner.hpp>
#include <sim/simulation.hpp>
#include <sim/step_clock.hpp>
#include <sim/world.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

// SimRunner (sim_runner.hpp) runs the simulation for the raylib window and Unreal. Its frames must
// run exactly the steps of a plain loop of StepClock and sim::step, so the last test flies a long
// session through a SimRunner and through such a loop written out by hand, and checks they agree
// to the last bit after every frame.

namespace {

constexpr float k60Fps = 1.0F / 60.0F;

struct Flight {
    sim::SimSnapshot last;
    int frames{};
    int steps{};
    int hard_hit_events{}; // frames with a hit that would have crashed a real quad
    int left_map_events{};
    float highest_m{}; // the highest the quad got, at the end of any frame
};

// Flies `seconds` of 60 fps frames with the same sticks, `commands` in the first frame only.
Flight fly(sim::SimRunner& runner, const fc::RcInput& rc, float seconds,
           const sim::SimCommands& commands = {}) {
    Flight f;
    const auto frames = std::lround(seconds / k60Fps);
    for (long i = 0; i < frames; ++i) {
        f.last = runner.advance(k60Fps, rc, i == 0 ? commands : sim::SimCommands{});
        f.highest_m = std::max(f.highest_m, -f.last.quad.position_m.z);
        ++f.frames;
        f.steps += f.last.steps;
        f.hard_hit_events += f.last.events.hard_hit ? 1 : 0;
        f.left_map_events += f.last.events.left_map ? 1 : 0;
    }
    return f;
}

// Arms on the pad the way a careful pilot does: ARM off and the throttle down while the gyro
// calibrates, then ARM on. Returns the sticks it is left on.
fc::RcInput arm(sim::SimRunner& runner, fc::Mode mode = fc::Mode::Angle) {
    fc::RcInput rc = flight_test::idle(mode);
    fly(runner, rc, 1.6F);
    rc.arm_switch = true;
    fly(runner, rc, 0.1F);
    return rc;
}

float hover_throttle(const sim::SimRunner& runner) {
    return sim::hover_command(runner.quad_params());
}

// The 12 triangles of the box from corner `lo` to corner `hi`.
std::vector<sim::Triangle> box(fc::Vec3 lo, fc::Vec3 hi) {
    const auto corner = [&](int i) {
        return fc::Vec3{.x = (i & 1) != 0 ? hi.x : lo.x,
                        .y = (i & 2) != 0 ? hi.y : lo.y,
                        .z = (i & 4) != 0 ? hi.z : lo.z};
    };
    constexpr std::array<std::array<int, 4>, 6> kFaces{
        {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}}};
    std::vector<sim::Triangle> out;
    for (const auto& f : kFaces) {
        out.push_back({.a = corner(f[0]), .b = corner(f[1]), .c = corner(f[2])});
        out.push_back({.a = corner(f[0]), .b = corner(f[2]), .c = corner(f[3])});
    }
    return out;
}

// A ceiling 0.2 m thick, its underside height_m up, over the pad.
sim::World ceiling(float height_m) {
    return sim::World(box({.x = -5.0F, .y = -5.0F, .z = -height_m - 0.2F},
                          {.x = 5.0F, .y = 5.0F, .z = -height_m}));
}

} // namespace

// ---------------------------------------------------------------------------
// A new runner, and the frames' steps
// ---------------------------------------------------------------------------

TEST_CASE("sim runner: a new runner has the quad on the pad, disarmed, with nothing run yet",
          "[sim_runner]") {
    const sim::SimRunner runner;
    const sim::SimSnapshot s = runner.snapshot();
    CHECK(s.quad.position_m.x == 0.0F);
    CHECK(s.quad.position_m.y == 0.0F);
    CHECK(s.quad.position_m.z == 0.0F);
    CHECK(s.quad.on_ground);
    CHECK(s.rotor_speeds == std::array<float, 4>{});
    CHECK(s.controller.arm_state == fc::ArmState::Disarmed);
    CHECK(s.time_us == 0);
    CHECK(s.total_steps == 0);
    CHECK(s.steps == 0);
    CHECK_FALSE(s.paused);
    CHECK(s.noise_on);
    CHECK_FALSE(s.events.hard_hit);
    CHECK_FALSE(s.events.left_map);
}

TEST_CASE("sim runner: a second of frames runs a second of steps at any frame rate",
          "[sim_runner]") {
    const float fps = GENERATE(30.0F, 60.0F, 144.0F);
    CAPTURE(fps);
    sim::SimRunner runner;
    int steps = 0;
    for (int frame = 0; frame < static_cast<int>(fps); ++frame) {
        steps += runner.advance(1.0F / fps, flight_test::idle(), {}).steps;
    }
    CHECK(steps >= sim::kStepHz - 1);
    CHECK(steps <= sim::kStepHz + 1);
    const sim::SimSnapshot s = runner.snapshot();
    CHECK(s.total_steps == steps);
    CHECK(s.time_us == static_cast<std::uint64_t>(steps) * 125U); // a step is 125 us
}

TEST_CASE("sim runner: a slow frame adds at most a quarter of a second of steps", "[sim_runner]") {
    sim::SimRunner runner;
    const sim::SimSnapshot s = runner.advance(2.0F, flight_test::idle(), {});
    // 0.25 s, give or take a step of float rounding (step_clock.hpp).
    CHECK(s.steps >= (sim::kStepHz / 4) - 1);
    CHECK(s.steps <= sim::kStepHz / 4);
    // And the next frame is back to normal: a sixtieth of a second's steps, 133.3.
    const sim::SimSnapshot next = runner.advance(k60Fps, flight_test::idle(), {});
    CHECK(next.steps >= sim::kStepHz / 60);
    CHECK(next.steps <= (sim::kStepHz / 60) + 1);
}

// ---------------------------------------------------------------------------
// Commands, and the radio
// ---------------------------------------------------------------------------

TEST_CASE("sim runner: paused, frames run no steps until it resumes", "[sim_runner]") {
    sim::SimRunner runner;
    fly(runner, flight_test::idle(), 0.5F);
    const sim::SimSnapshot before = runner.snapshot();

    const Flight paused = fly(runner, flight_test::idle(), 0.5F, {.toggle_pause = true});
    CHECK(paused.last.paused);
    CHECK(paused.steps == 0);
    CHECK(paused.last.time_us == before.time_us);

    const Flight resumed = fly(runner, flight_test::idle(), 0.5F, {.toggle_pause = true});
    CHECK_FALSE(resumed.last.paused);
    CHECK(resumed.steps >= (sim::kStepHz / 2) - 1);
}

TEST_CASE("sim runner: a reset puts the quad back on the pad, disarmed, and keeps the settings",
          "[sim_runner]") {
    sim::SimRunner runner;
    fc::RcInput rc = arm(runner);
    rc.throttle = hover_throttle(runner) + 0.1F;
    fly(runner, rc, 1.0F);
    REQUIRE(runner.snapshot().quad.position_m.z < -0.5F); // flying

    fc::Config tuned = runner.config();
    tuned.rates.roll.kp *= 1.25F;
    tuned.gyro_cutoff_hz = 0.0F; // the gyro filter off
    runner.set_config(tuned);
    runner.set_noise_enabled(false);
    runner.set_ground_z(3.0F);
    runner.advance(k60Fps, rc, {.toggle_pause = true});

    const sim::SimSnapshot s = runner.advance(k60Fps, rc, {.reset = true});
    CHECK(s.quad.position_m.x == 0.0F);
    CHECK(s.quad.position_m.y == 0.0F);
    CHECK(s.quad.position_m.z == 0.0F);
    CHECK(s.quad.on_ground);
    CHECK(s.controller.arm_state == fc::ArmState::Disarmed);
    CHECK_FALSE(s.controller.calibrated); // powered up afresh
    CHECK(s.time_us == 0);
    CHECK(s.total_steps == 0);
    // Kept: the settings, the noise switch, the flat ground's height and the pause.
    CHECK(runner.config().rates.roll.kp == tuned.rates.roll.kp);
    CHECK(runner.config().gyro_cutoff_hz == 0.0F);
    CHECK_FALSE(s.noise_on);
    CHECK(s.paused);
    // With the flat ground 3 m below and no floor at the pad, the quad falls once it runs on.
    const Flight fallen = fly(runner, flight_test::idle(), 2.0F, {.toggle_pause = true});
    CHECK(fallen.last.quad.position_m.z == 3.0F);
}

TEST_CASE("sim runner: with no radio the controller sees no link", "[sim_runner]") {
    sim::SimRunner runner;
    fc::RcInput rc = flight_test::idle();
    rc.link_ok = false;
    const Flight f = fly(runner, rc, 2.0F);
    CHECK_FALSE(f.last.sticks.link_ok);
    CHECK(f.last.controller.arm_block == fc::ArmBlock::NoLink);
}

// ---------------------------------------------------------------------------
// Events and the map
// ---------------------------------------------------------------------------

TEST_CASE("sim runner: a hit that would have crashed is an event in the frame it happens in, and "
          "only then",
          "[sim_runner]") {
    // A second's hard climb, then ARM off: the quad falls and lands at about 17 m/s, bounces up and
    // lands again at about 5 m/s, both hard, then bounces a little more and comes to rest.
    sim::SimRunner runner;
    fc::RcInput rc = arm(runner);
    rc.throttle = 0.6F;
    fly(runner, rc, 1.0F);
    REQUIRE(runner.snapshot().quad.position_m.z < -3.0F);
    rc.arm_switch = false;
    std::vector<sim::HardHit> hits;
    for (int frame = 0; frame < 300; ++frame) {
        const sim::SimSnapshot s = runner.advance(k60Fps, rc, {});
        if (s.events.hard_hit) {
            hits.push_back(*s.events.hard_hit);
        }
    }
    REQUIRE(hits.size() == 2); // frames apart
    CHECK(hits[0].what == sim::HardHit::What::Ground);
    CHECK(hits[0].speed_mps > 10.0F);
    CHECK(hits[1].speed_mps < hits[0].speed_mps);
    const sim::SimSnapshot s = runner.snapshot();
    CHECK(s.quad.on_ground);
    CHECK_FALSE(s.events.hard_hit);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("sim runner: past the map's edge the quad goes back on the pad, disarmed",
          "[sim_runner]") {
    // Leaning right in angle mode, it drifts east past the edge 4 m out.
    sim::SimRunner runner;
    runner.set_bounds(sim::Bounds{
        .north_min_m = -10.0F, .north_max_m = 10.0F, .east_min_m = -4.0F, .east_max_m = 4.0F});
    fc::RcInput rc = arm(runner);
    rc.throttle = hover_throttle(runner) + 0.08F;
    rc.roll = 0.5F;
    std::optional<sim::SimSnapshot> left;
    for (int frame = 0; frame < 300 && !left; ++frame) {
        const sim::SimSnapshot s = runner.advance(k60Fps, rc, {});
        if (s.events.left_map) {
            left = s;
        }
    }
    REQUIRE(left);
    CHECK(left->quad.position_m.x == 0.0F);
    CHECK(left->quad.position_m.y == 0.0F);
    CHECK(left->quad.position_m.z == 0.0F);
    CHECK(left->controller.arm_state == fc::ArmState::Disarmed);
    CHECK(left->total_steps == 0);
    // ARM is still on, but once the gyro has calibrated again the quad stays on the pad. With the
    // throttle still up, the throttle is what blocks arming first...
    const Flight after = fly(runner, rc, 2.0F);
    CHECK(after.left_map_events == 0);
    CHECK(after.last.quad.on_ground);
    CHECK(after.last.controller.arm_state == fc::ArmState::Disarmed);
    CHECK(after.last.controller.arm_block == fc::ArmBlock::ThrottleHigh);
    // ...and with it down, ARM left on doesn't arm the quad: the switch must be cycled.
    rc.throttle = 0.0F;
    const Flight lowered = fly(runner, rc, 0.5F);
    CHECK(lowered.last.controller.arm_state == fc::ArmState::Disarmed);
    CHECK(lowered.last.controller.arm_block == fc::ArmBlock::SwitchNotCycled);
}

TEST_CASE("sim runner: with no edges the quad flies on as far as it likes", "[sim_runner]") {
    sim::SimRunner runner;
    fc::RcInput rc = arm(runner);
    rc.throttle = hover_throttle(runner) + 0.08F;
    rc.roll = 0.5F;
    const Flight f = fly(runner, rc, 4.0F);
    CHECK(f.left_map_events == 0);
    CHECK(f.last.quad.position_m.y > 8.0F);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("sim runner: the quad hits the surfaces it is given", "[sim_runner]") {
    // Climbing hard under a ceiling 2 m up: it hits it faster than 3 m/s, which is reported,
    // bounces off, and the thrust holds it up against it.
    const sim::World roof = ceiling(2.0F);
    const bool with_ceiling = GENERATE(true, false);
    CAPTURE(with_ceiling);
    sim::SimRunner runner;
    runner.set_surfaces(with_ceiling ? &roof : nullptr);
    fc::RcInput rc = arm(runner);
    rc.throttle = 0.6F;
    const Flight f = fly(runner, rc, 1.5F);
    if (with_ceiling) {
        CHECK(f.hard_hit_events == 1);
        CHECK(f.highest_m <= 2.0F - sim::kQuadRadiusM + 1e-3F);
        CHECK(-f.last.quad.position_m.z > 2.0F - sim::kQuadRadiusM - 0.01F);
        CHECK_FALSE(f.last.quad.on_ground);
    } else {
        CHECK(f.hard_hit_events == 0);
        CHECK(f.highest_m > 4.0F);
    }
}

// ---------------------------------------------------------------------------
// Exactly the steps of a plain loop of StepClock and sim::step
// ---------------------------------------------------------------------------

namespace {

// One frame of a session at a window: how long it took, the sticks, the commands and any settings
// changed in it.
struct WindowFrame {
    float frame_time_s{k60Fps};
    fc::RcInput rc{};
    sim::SimCommands commands{}; // pause and reset
    bool toggle_noise{};         // turns the IMU's noise on or off
    float gain_scale{1.0F};      // scales the roll and pitch P gains
    bool map_on{true};           // the map's surfaces and edges, or neither
};

// A plain loop of StepClock and sim::step, written out by hand: what SimRunner must match to the
// last bit.
struct OldWindowLoop {
    sim::StepClock clock;
    sim::SimState state;
    std::uint32_t frames{}; // the sticks are read once a frame: one reading of the radio's

    void reset() {
        const fc::Config tuned = state.controller.config();
        const bool noise = state.imu.noise_enabled();
        clock.reset();
        state = sim::SimState{};
        state.controller.set_config(tuned);
        state.imu.set_noise_enabled(noise);
    }

    // Returns the steps the frame ran; `left_map` says whether it ended with the quad put back,
    // and `hit` the hardest hit its steps reported.
    int frame(const WindowFrame& f, const sim::World& map, const sim::Bounds& bounds,
              bool& left_map, std::optional<sim::HardHit>& hit) {
        // The commands, pause then reset as SimRunner takes them, then the settings.
        if (f.commands.toggle_pause) {
            clock.toggle_pause();
        }
        if (f.commands.reset) {
            reset();
        }
        if (f.toggle_noise) {
            state.imu.set_noise_enabled(!state.imu.noise_enabled());
        }
        if (f.gain_scale != 1.0F) {
            fc::Config cfg = state.controller.config();
            cfg.rates.roll.kp *= f.gain_scale;
            cfg.rates.pitch.kp *= f.gain_scale;
            state.controller.set_config(cfg);
        }
        // The steps the frame paid for.
        state.surfaces = f.map_on ? &map : nullptr;
        const int steps = clock.advance(f.frame_time_s);
        hit = std::nullopt;
        fc::RcInput sticks = f.rc;
        sticks.frame = ++frames;
        state.radio_hz = 0.0F; // the window's own count stands
        for (int i = 0; i < steps; ++i) {
            hit = sim::harder(hit, sim::step(state, sticks, sim::kStepDt));
        }
        left_map = state.surfaces != nullptr && !sim::within(bounds, state.quad.state().position_m);
        if (left_map) {
            reset();
        }
        return steps;
    }
};

// A session's frames, built up a stretch of time at a time.
class Session {
public:
    // `seconds` of frames at the current frame rate, all with the current sticks.
    void hold(float seconds) {
        const auto count = std::lround(seconds / frame_time_s);
        for (long i = 0; i < count; ++i) {
            frames_.push_back(next());
        }
    }
    // One frame, to give commands or change settings in.
    WindowFrame& frame() {
        frames_.push_back(next());
        return frames_.back();
    }
    [[nodiscard]] const std::vector<WindowFrame>& frames() const {
        return frames_;
    }

    float frame_time_s{k60Fps};
    fc::RcInput rc{flight_test::idle(fc::Mode::Angle)};
    bool map_on{true};

private:
    [[nodiscard]] WindowFrame next() const {
        return {.frame_time_s = frame_time_s, .rc = rc, .map_on = map_on};
    }

    std::vector<WindowFrame> frames_;
};

// Calibrate and arm at changing frame rates; climb; lose the radio link and get it back; noise and
// a gain changed; a slow frame; pause and resume; climb hard into the ceiling, a hit that would
// have crashed a real quad; reset with settings changed in the same frame; drift past the map's
// edge; fly with the map off, far past where its edge was, and turn it back on.
std::vector<WindowFrame> long_session(float hover) {
    Session s;
    s.hold(0.7F);
    s.frame_time_s = 1.0F / 30.0F;
    s.hold(0.6F);
    s.frame_time_s = 1.0F / 144.0F;
    s.hold(0.4F);
    s.rc.arm_switch = true;
    s.hold(0.2F);
    s.frame_time_s = 0.0123F;
    s.rc.throttle = hover + 0.03F;
    s.hold(1.0F);
    s.rc.link_ok = false;
    s.hold(0.4F);
    s.rc.link_ok = true;
    s.hold(0.3F);
    s.frame().toggle_noise = true;
    s.frame().gain_scale = 1.25F;
    s.hold(0.3F);
    s.frame().frame_time_s = 0.4F;
    s.frame_time_s = k60Fps;
    s.frame().commands.toggle_pause = true;
    s.hold(0.15F);
    s.frame().commands.toggle_pause = true;
    s.rc.throttle = 0.7F;
    s.hold(1.5F);
    WindowFrame& restart = s.frame();
    restart.commands.reset = true;
    restart.toggle_noise = true;
    restart.gain_scale = 0.8F;
    s.rc = flight_test::idle(fc::Mode::Angle);
    s.hold(1.8F);
    s.rc.arm_switch = true;
    s.hold(0.2F);
    s.rc.throttle = hover + 0.08F;
    s.rc.roll = 0.5F;
    s.hold(3.0F);
    s.map_on = false;
    s.rc = flight_test::idle(fc::Mode::Angle);
    s.hold(1.8F);
    s.rc.arm_switch = true;
    s.hold(0.2F);
    s.rc.throttle = hover + 0.08F;
    s.rc.roll = 0.5F;
    s.hold(3.0F);
    s.map_on = true;
    s.hold(0.2F);
    return s.frames();
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this has one for
// every number in the state.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void require_same_quad(const sim::QuadState& a, const sim::QuadState& b) {
    REQUIRE(a.position_m.x == b.position_m.x);
    REQUIRE(a.position_m.y == b.position_m.y);
    REQUIRE(a.position_m.z == b.position_m.z);
    REQUIRE(a.velocity_mps.x == b.velocity_mps.x);
    REQUIRE(a.velocity_mps.y == b.velocity_mps.y);
    REQUIRE(a.velocity_mps.z == b.velocity_mps.z);
    REQUIRE(a.attitude.w == b.attitude.w);
    REQUIRE(a.attitude.x == b.attitude.x);
    REQUIRE(a.attitude.y == b.attitude.y);
    REQUIRE(a.attitude.z == b.attitude.z);
    REQUIRE(a.rate_rps.x == b.rate_rps.x);
    REQUIRE(a.rate_rps.y == b.rate_rps.y);
    REQUIRE(a.rate_rps.z == b.rate_rps.z);
    REQUIRE(a.specific_force_mps2.x == b.specific_force_mps2.x);
    REQUIRE(a.specific_force_mps2.y == b.specific_force_mps2.y);
    REQUIRE(a.specific_force_mps2.z == b.specific_force_mps2.z);
    REQUIRE(a.on_ground == b.on_ground);
}

} // namespace

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("sim runner: a long session flies exactly as a plain loop of steps does",
          "[sim_runner]") {
    const sim::World map = ceiling(8.0F);
    const sim::Bounds bounds{
        .north_min_m = -10.0F, .north_max_m = 10.0F, .east_min_m = -4.0F, .east_max_m = 4.0F};
    sim::SimRunner runner;
    OldWindowLoop old;
    sim::SimSnapshot last = runner.snapshot();

    bool saw_armed = false;
    bool saw_failsafe = false;
    bool saw_paused = false;
    int hard_hits = 0;
    int left_map = 0;
    float east_most_m = 0.0F;
    const std::vector<WindowFrame> session = long_session(hover_throttle(runner));
    for (std::size_t i = 0; i < session.size(); ++i) {
        CAPTURE(i);
        const WindowFrame& f = session[i];

        // As a window drives the runner: settings straight in, pause and reset as commands.
        if (f.toggle_noise) {
            runner.set_noise_enabled(!last.noise_on);
        }
        if (f.gain_scale != 1.0F) {
            fc::Config cfg = runner.config();
            cfg.rates.roll.kp *= f.gain_scale;
            cfg.rates.pitch.kp *= f.gain_scale;
            runner.set_config(cfg);
        }
        runner.set_surfaces(f.map_on ? &map : nullptr);
        runner.set_bounds(f.map_on ? std::optional<sim::Bounds>(bounds) : std::nullopt);
        last = runner.advance(f.frame_time_s, f.rc, f.commands);

        bool old_left_map = false;
        std::optional<sim::HardHit> old_hit;
        const int old_steps = old.frame(f, map, bounds, old_left_map, old_hit);

        REQUIRE(last.steps == old_steps);
        REQUIRE(last.events.left_map == old_left_map);
        REQUIRE(last.events.hard_hit.has_value() == old_hit.has_value());
        require_same_quad(last.quad, old.state.quad.state());
        for (std::size_t m = 0; m < last.rotor_speeds.size(); ++m) {
            REQUIRE(last.rotor_speeds[m] == old.state.quad.motors()[m].speed());
        }
        REQUIRE(last.thrusts_n == old.state.quad.thrusts_n());
        const fc::State& fc_old = old.state.controller.state();
        REQUIRE(last.controller.motors.m == fc_old.motors.m);
        REQUIRE(last.controller.arm_state == fc_old.arm_state);
        REQUIRE(last.controller.attitude.w == fc_old.attitude.w);
        REQUIRE(last.controller.attitude.x == fc_old.attitude.x);
        REQUIRE(last.imu.gyro_dps.x == old.state.imu_sample.gyro_dps.x);
        REQUIRE(last.imu.accel_g.z == old.state.imu_sample.accel_g.z);
        REQUIRE(last.imu.t_us == old.state.imu_sample.t_us);
        REQUIRE(last.time_us == old.state.time_us);
        REQUIRE(last.total_steps == old.clock.total_steps());
        REQUIRE(last.paused == old.clock.paused());
        REQUIRE(last.noise_on == old.state.imu.noise_enabled());
        REQUIRE(runner.config().rates.roll.kp == old.state.controller.config().rates.roll.kp);

        saw_armed = saw_armed || last.controller.arm_state == fc::ArmState::Armed;
        saw_failsafe = saw_failsafe || last.controller.arm_state == fc::ArmState::Failsafe;
        saw_paused = saw_paused || (last.paused && last.steps == 0);
        hard_hits += last.events.hard_hit ? 1 : 0;
        left_map += last.events.left_map ? 1 : 0;
        east_most_m = std::max(east_most_m, last.quad.position_m.y);
    }
    // The session went through everything it was meant to.
    CHECK(saw_armed);
    CHECK(saw_failsafe);
    CHECK(saw_paused);
    // Two hard hits on the ceiling: the climb into it, then the throttle pushing the quad back up
    // after it bounces off.
    CHECK(hard_hits == 2);
    CHECK(left_map == 2);
    CHECK(east_most_m > 6.0F); // with the map off, past where its edge was
}
