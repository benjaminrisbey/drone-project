#include <catch2/catch_test_macros.hpp>

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/quad_layout.hpp>
#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/fc_link.hpp>
#include <sim/imu_model.hpp>
#include <sim/quad.hpp>
#include <sim/random.hpp>
#include <sim/simulation.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// Runaway takeoff prevention, flown in the whole simulation, from both sides. A sound quad flown
// hard while the guard is still watching must stay armed: disarming it in the air is a crash. A
// quad put together wrong must be disarmed as it takes off, as soon as it ever was.
//
// Each flight is also made under Betaflight's rule (answer_dps 0), which is what the guard was
// before it went by which way the quad turns: that is what shows the flights here are ones the
// guard has something to say about.

namespace {

using flight_test::kDt;

// The controller's settings for the simulation, with the guard's answer_dps as given. `watching`
// keeps the guard from ever standing down, so a flight is judged by its trigger alone.
fc::Config config(float answer_dps, bool watching) {
    fc::Config cfg = sim::controller_config();
    cfg.runaway.answer_dps = answer_dps;
    if (watching) {
        cfg.runaway.stand_down_s = 1e9F;
    }
    return cfg;
}

constexpr float kBetaflights = 0.0F; // answer_dps for Betaflight's rule
constexpr float kOurs = fc::RunawayConfig{}.answer_dps;

// ---- A sound quad ----------------------------------------------------------------------------

struct Flight {
    bool disarmed{};
    fc::ArmBlock block{fc::ArmBlock::None};
};

// What is flown: the controller's settings, the mode, and the quad itself.
struct Flown {
    fc::Config cfg;
    fc::Mode mode{fc::Mode::Acro};
    sim::QuadParams quad{};
    std::uint64_t seed{1}; // of the IMU's noise
};

// Takes off, then flies `seconds` on the sticks `at(t, rc)` sets, and says whether it was
// disarmed on the way.
template <typename SticksAt> Flight fly(const Flown& flown, float seconds, SticksAt&& at) {
    const fc::Config& cfg = flown.cfg;
    const fc::Mode mode = flown.mode;
    sim::SimState s;
    s.quad = sim::Quad{flown.quad};
    s.imu = sim::ImuModel{sim::ImuNoise{}, flown.seed};
    s.controller = fc::FlightController{cfg};
    fc::RcInput rc = flight_test::take_off(s, mode, 200.0F);
    const int steps = flight_test::steps_in(seconds);
    for (int i = 0; i < steps; ++i) {
        at(static_cast<float>(i) * kDt, rc);
        sim::step(s, rc, kDt);
        if (s.controller.state().arm_state == fc::ArmState::Disarmed) {
            return {.disarmed = true, .block = s.controller.state().arm_block};
        }
    }
    return {};
}

// The yaw stick at `first` for `hold_s`, then at `second`.
struct YawFlick {
    float first{};
    float hold_s{};
    float second{};
};

Flight fly_yaw_flick(const Flown& flown, YawFlick flick) {
    return fly(flown, flick.hold_s + 1.0F, [flick](float t, fc::RcInput& rc) {
        rc.yaw = t < flick.hold_s ? flick.first : flick.second;
    });
}

// Every stick thrown about for `seconds`: full yaw one way and the other, roll and pitch with it,
// the throttle up and down. `seed` picks the moves, and the IMU's noise.
Flight fly_thrown_about(Flown flown, float seconds, std::uint64_t seed) {
    flown.seed = seed;
    const fc::Mode mode = flown.mode;
    sim::Random random{seed};
    float next_move_s = 0.0F;
    return fly(flown, seconds, [&](float t, fc::RcInput& rc) {
        if (t < next_move_s) {
            return;
        }
        // A third of the time hard over one way, a third the other, or else anywhere.
        const auto hard_over = [&random] {
            const float pick = random.uniform();
            if (pick < 0.33F) {
                return -1.0F;
            }
            return pick < 0.66F ? 1.0F : random.uniform(-1.0F, 1.0F);
        };
        // In acro full roll or pitch held would only tumble it: yaw is what is being tried.
        const float lean = mode == fc::Mode::Acro ? 0.3F : 1.0F;
        rc.roll = lean * hard_over();
        rc.pitch = lean * hard_over();
        rc.yaw = hard_over();
        rc.throttle = random.uniform(0.1F, 0.6F);
        next_move_s = t + random.uniform(0.05F, 0.3F);
    });
}

// The three yaw flicks every sound quad here is put through.
constexpr std::array kFlicks{YawFlick{.first = 1.0F, .hold_s = 0.5F, .second = -1.0F},
                             YawFlick{.first = 1.0F, .hold_s = 0.3F, .second = 0.0F},
                             YawFlick{.first = -1.0F, .hold_s = 0.15F, .second = 1.0F}};

// ---- A quad put together wrong ---------------------------------------------------------------

// How the IMU sits, or is read, other than as it should.
enum class ImuAs : std::uint8_t { Right, Turned90, Turned180, Turned270, XBackwards, YBackwards };

struct Fault {
    std::string name;
    std::array<std::size_t, 4> output{0, 1, 2, 3}; // motor i gets the controller's output[i]
    bool every_motor_backwards{}; // and its propeller to match: yaw goes the other way
    ImuAs imu{ImuAs::Right};
};

fc::Vec3 read_as(fc::Vec3 v, ImuAs imu) {
    switch (imu) {
    case ImuAs::Turned90:
        return {.x = v.y, .y = -v.x, .z = v.z};
    case ImuAs::Turned180:
        return {.x = -v.x, .y = -v.y, .z = v.z};
    case ImuAs::Turned270:
        return {.x = -v.y, .y = v.x, .z = v.z};
    case ImuAs::XBackwards:
        return {.x = -v.x, .y = v.y, .z = v.z};
    case ImuAs::YBackwards:
        return {.x = v.x, .y = -v.y, .z = v.z};
    case ImuAs::Right:
        break;
    }
    return v;
}

// The controller, wired to the quad with a fault between them.
class FaultyLink final : public sim::FcLink {
public:
    FaultyLink(fc::FlightController& controller, Fault fault)
        : controller_(controller), fault_(std::move(fault)) {}

    fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) override {
        fc::ImuSample seen = imu;
        seen.gyro_dps = read_as(imu.gyro_dps, fault_.imu);
        seen.accel_g = read_as(imu.accel_g, fault_.imu);
        const fc::MotorOutputs asked = controller_.update(seen, rc, dt);
        fc::MotorOutputs given;
        for (std::size_t i = 0; i < given.m.size(); ++i) {
            given.m[i] = asked.m[fault_.output[i]];
        }
        if (fault_.every_motor_backwards) {
            // The part of the commands that turns the quad in yaw, turned round: what the same
            // commands do when every motor spins the other way.
            float yaw = 0.0F;
            for (std::size_t i = 0; i < given.m.size(); ++i) {
                yaw += 0.25F * fc::kQuadX[i].spin * given.m[i];
            }
            for (std::size_t i = 0; i < given.m.size(); ++i) {
                given.m[i] = std::clamp(given.m[i] - (2.0F * fc::kQuadX[i].spin * yaw), 0.0F, 1.0F);
            }
        }
        return given;
    }
    [[nodiscard]] const fc::State& state() const override {
        return controller_.state();
    }
    [[nodiscard]] const fc::Config& config() const override {
        return controller_.config();
    }
    void set_config(const fc::Config& cfg) override {
        controller_.set_config(cfg);
    }

private:
    fc::FlightController& controller_;
    Fault fault_;
};

std::vector<Fault> motor_faults() {
    std::vector<Fault> faults;
    for (std::size_t a = 0; a < 4; ++a) {
        for (std::size_t b = a + 1; b < 4; ++b) {
            Fault fault{.name = "motors " + std::to_string(a + 1) + " and " +
                                std::to_string(b + 1) + " swapped"};
            std::swap(fault.output[a], fault.output[b]);
            faults.push_back(fault);
        }
    }
    faults.push_back({.name = "the motors one place round", .output = {2, 0, 3, 1}});
    faults.push_back({.name = "every motor turning the wrong way", .every_motor_backwards = true});
    return faults;
}

std::vector<Fault> imu_faults() {
    return {{.name = "the IMU turned 90 degrees", .imu = ImuAs::Turned90},
            {.name = "the IMU turned 180 degrees", .imu = ImuAs::Turned180},
            {.name = "the IMU turned 270 degrees", .imu = ImuAs::Turned270},
            {.name = "the IMU's x read backwards", .imu = ImuAs::XBackwards},
            {.name = "the IMU's y read backwards", .imu = ImuAs::YBackwards}};
}

struct TakeOff {
    bool disarmed{};
    float after_s{}; // from the throttle leaving the bottom
    fc::ArmBlock block{fc::ArmBlock::None};
};

// Arms the faulty quad on the ground and brings the throttle up to 45 % in 0.3 s, as a pilot
// taking off does. `fighting`: the pilot throws the sticks about as it goes wrong.
TakeOff take_off_with(const Fault& fault, float answer_dps, fc::Mode mode, bool fighting) {
    fc::Config cfg = config(answer_dps, /*watching=*/false);
    // A tenth of a second of gyro calibration, not a whole one: the flights here are short, and
    // there are many of them.
    cfg.calibration.samples /= 10;
    sim::SimState s;
    s.controller = fc::FlightController{cfg};
    FaultyLink link{s.controller, fault};
    fc::RcInput rc = flight_test::idle(mode);
    for (int i = 0; i < flight_test::steps_in(0.3F); ++i) {
        sim::step(s, link, rc, kDt);
    }
    rc.arm_switch = true;

    sim::Random random{7};
    float next_move_s = 0.0F;
    bool armed = false;
    const int steps = flight_test::steps_in(3.0F);
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * kDt;
        rc.throttle = std::min(t / 0.3F, 1.0F) * 0.45F;
        if (fighting && t >= next_move_s) {
            rc.roll = random.uniform(-1.0F, 1.0F);
            rc.pitch = random.uniform(-1.0F, 1.0F);
            rc.yaw = random.uniform(-1.0F, 1.0F);
            next_move_s = t + random.uniform(0.1F, 0.3F);
        }
        sim::step(s, link, rc, kDt);
        const fc::State& state = s.controller.state();
        armed = armed || state.arm_state == fc::ArmState::Armed;
        if (armed && state.arm_state == fc::ArmState::Disarmed) {
            return {.disarmed = true, .after_s = t, .block = state.arm_block};
        }
    }
    return {};
}

// One take-off with the fault: disarmed by the guard, and little later than under Betaflight's
// rule.
void check_still_caught(const Fault& fault, fc::Mode mode, bool fighting) {
    CAPTURE(fault.name, mode == fc::Mode::Angle, fighting);
    const TakeOff before = take_off_with(fault, kBetaflights, mode, fighting);
    const TakeOff now = take_off_with(fault, kOurs, mode, fighting);
    REQUIRE(before.disarmed);
    REQUIRE(now.disarmed);
    CHECK(now.block == fc::ArmBlock::RunawayTakeoff);
    CHECK(now.after_s < 1.0F);
    // With the sticks left alone the fault is all there is, and it is caught on the same step
    // here: one more 75 ms is the most the guard's rules allow it (a quad that had hardly moved
    // yet). A pilot fighting it can make it look, for one 75 ms more, like a quad answering.
    CHECK(now.after_s <= before.after_s + (fighting ? 0.16F : 0.08F));
}

// Every fault, in both modes, with the pilot's hands still and fighting it.
void check_still_caught(const std::vector<Fault>& faults) {
    for (const Fault& fault : faults) {
        for (const fc::Mode mode : {fc::Mode::Acro, fc::Mode::Angle}) {
            check_still_caught(fault, mode, /*fighting=*/false);
            check_still_caught(fault, mode, /*fighting=*/true);
        }
    }
}

} // namespace

TEST_CASE("runaway in flight: a full yaw flick from a gentle hover doesn't disarm a sound quad",
          "[runaway in flight]") {
    // The take-off leaves it hovering under 40 % throttle with the sticks centred, which never
    // stands the guard down. Then the yaw stick goes hard over, and back.
    const fc::Config cfg = sim::controller_config();
    for (const YawFlick flick : kFlicks) {
        CAPTURE(flick.first, flick.hold_s, flick.second);
        CHECK_FALSE(fly_yaw_flick({.cfg = cfg, .mode = fc::Mode::Acro}, flick).disarmed);
        CHECK_FALSE(fly_yaw_flick({.cfg = cfg, .mode = fc::Mode::Angle}, flick).disarmed);
    }
}

TEST_CASE("runaway in flight: under Betaflight's rule the same flick disarmed it in the air",
          "[runaway in flight]") {
    // Why the guard goes by which way the quad turns. If this stops disarming, the test above
    // no longer shows anything: the flick isn't hard enough to reach the trigger.
    fc::Config cfg = sim::controller_config();
    cfg.runaway.answer_dps = kBetaflights;
    const Flight flight = fly_yaw_flick({.cfg = cfg}, kFlicks[0]);
    REQUIRE(flight.disarmed);
    CHECK(flight.block == fc::ArmBlock::RunawayTakeoff);
}

TEST_CASE("runaway in flight: every stick thrown about while the guard watches, and it stays armed",
          "[runaway in flight]") {
    // The guard never standing down, so all 4 s of each flight are watched.
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
        CAPTURE(seed);
        const fc::Mode mode = seed % 2 == 0 ? fc::Mode::Angle : fc::Mode::Acro;
        const Flown flown{.cfg = config(kOurs, /*watching=*/true), .mode = mode};
        CHECK_FALSE(fly_thrown_about(flown, 4.0F, seed).disarmed);
        // And the flight is one that reaches the trigger: Betaflight's rule disarms it.
        const Flown betaflights{.cfg = config(kBetaflights, /*watching=*/true), .mode = mode};
        CHECK(fly_thrown_about(betaflights, 4.0F, seed).disarmed);
    }
}

TEST_CASE("runaway in flight: a quad that yaws half as readily stays armed through the same",
          "[runaway in flight]") {
    // The real quad's yaw hasn't been measured, and may be slower than the simulated one's. This
    // one has twice the inertia about yaw: half the answer to the same push.
    sim::QuadParams heavy_in_yaw;
    heavy_in_yaw.inertia_kgm2.z *= 2.0F;
    const fc::Config watching = config(kOurs, /*watching=*/true);
    for (const YawFlick flick : kFlicks) {
        CAPTURE(flick.first, flick.hold_s, flick.second);
        CHECK_FALSE(fly_yaw_flick({.cfg = watching, .quad = heavy_in_yaw}, flick).disarmed);
    }
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
        CAPTURE(seed);
        const fc::Mode mode = seed % 2 == 0 ? fc::Mode::Angle : fc::Mode::Acro;
        const Flown flown{.cfg = watching, .mode = mode, .quad = heavy_in_yaw};
        CHECK_FALSE(fly_thrown_about(flown, 4.0F, seed).disarmed);
    }
}

TEST_CASE("runaway in flight: motors in the wrong places or turning the wrong way are still caught "
          "as it takes off",
          "[runaway in flight]") {
    check_still_caught(motor_faults());
}

TEST_CASE("runaway in flight: an IMU turned or read backwards is still caught as it takes off",
          "[runaway in flight]") {
    check_still_caught(imu_faults());
}
