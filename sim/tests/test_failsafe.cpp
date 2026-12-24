#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <fc/arming.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>

#include <algorithm>

// Arming and failsafe, flown in the whole simulation: the motors only spin on purpose, and they
// stop when the radio link is lost.

namespace {

bool motors_off(const sim::SimState& s) {
    return std::ranges::all_of(s.controller.state().motors.m, [](float m) { return m == 0.0F; });
}

float tilt_deg(const sim::SimState& s) {
    return fc::rad_to_deg(fc::tilt_rad(s.quad.state().attitude));
}

} // namespace

TEST_CASE("failsafe: with ARM on from power-up the motors never start", "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::idle();
    rc.arm_switch = true;
    for (int i = 0; i < flight_test::steps_in(5.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        REQUIRE(motors_off(s));
    }
    CHECK(s.controller.state().arm_block == fc::ArmBlock::SwitchNotCycled);
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("failsafe: arming with the throttle up doesn't start the motors", "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::idle();
    flight_test::run(s, rc, 1.5F);
    rc.arm_switch = true;
    rc.throttle = 0.5F;
    for (int i = 0; i < flight_test::steps_in(2.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        REQUIRE(motors_off(s));
    }
    CHECK(s.controller.state().arm_block == fc::ArmBlock::ThrottleHigh);
}

TEST_CASE("failsafe: without the radio link the motors never start", "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::idle();
    rc.link_ok = false;
    flight_test::run(s, rc, 1.5F);
    rc.arm_switch = true;
    for (int i = 0; i < flight_test::steps_in(2.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        REQUIRE(motors_off(s));
    }
    CHECK(s.controller.state().arm_block == fc::ArmBlock::NoLink);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("failsafe: losing the link levels the quad with the throttle down, then stops the motors",
          "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 50.0F);
    rc.roll = 0.3F;
    rc.throttle = 1.0F;            // full throttle as the link goes: it mustn't fly on at that
    flight_test::run(s, rc, 0.2F); // tilted, in acro
    REQUIRE(tilt_deg(s) > 10.0F);

    // The link drops; whatever the receiver last said is ignored.
    rc.link_ok = false;
    rc.roll = -1.0F;
    const float down_mps_at_loss = s.quad.state().velocity_mps.z;
    flight_test::run(s, rc, 0.8F);
    CHECK(s.controller.state().arm_state == fc::ArmState::Failsafe);
    CHECK(s.controller.state().mode == fc::Mode::Angle);
    CHECK(tilt_deg(s) < 3.0F);                            // levelled itself
    CHECK(s.controller.state().command.throttle == 0.0F); // as Betaflight's first stage
    // Not flying on at full throttle, which would still be speeding it up: in 0.8 s it has slowed
    // by most of the 7.8 m/s gravity alone would take off it (6.7 here; z is down).
    CHECK(s.quad.state().velocity_mps.z - down_mps_at_loss > 5.0F);
    CHECK_FALSE(s.quad.state().on_ground);

    int stopped_after_ms = -1;
    for (int i = 0; i < flight_test::steps_in(0.45F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        if (motors_off(s)) {
            stopped_after_ms = 800 + static_cast<int>(std::lround(static_cast<float>(i + 1) *
                                                                  flight_test::kDt * 1000.0F));
            break;
        }
    }
    INFO("motor commands went to zero " << stopped_after_ms << " ms after the link dropped");
    CHECK(stopped_after_ms >= 1000); // flew on, levelling, for the hold time
    CHECK(stopped_after_ms <= 1250); // and stopped within the 1.25 s target
    CHECK(s.controller.state().arm_state == fc::ArmState::Disarmed);
}

TEST_CASE("failsafe: a quad that has only flown below the take-off throttle is levelled too",
          "[failsafe]") {
    // Angle mode's levelling goes by the throttle until it first reaches angle.takeoff_throttle
    // (flight_controller.hpp), and failsafe flies with the throttle down. Here that setting is
    // above this quad's hover, as it is for a quad with more power than the setting allows for:
    // it has flown, and never got there.
    fc::Config cfg = sim::controller_config();
    cfg.angle.takeoff_throttle = 0.6F;
    sim::SimState s;
    s.controller = fc::FlightController{cfg};
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 50.0F);
    REQUIRE(rc.throttle < cfg.angle.takeoff_throttle - 0.2F); // hovering well under it
    rc.roll = 0.3F;
    flight_test::run(s, rc, 0.2F); // tilted, in acro
    const float tilt_at_loss_deg = tilt_deg(s);
    REQUIRE(tilt_at_loss_deg > 10.0F);

    rc.link_ok = false;
    flight_test::run(s, rc, 0.8F);
    CHECK(s.controller.state().arm_state == fc::ArmState::Failsafe);
    INFO("tilted " << tilt_at_loss_deg << " degrees when the link went, " << tilt_deg(s)
                   << " after 0.8 s");
    CHECK(tilt_deg(s) < 5.0F);
}

TEST_CASE("failsafe: the link back within a second gives the pilot control again", "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 50.0F);
    rc.link_ok = false;
    flight_test::run(s, rc, 0.5F);
    REQUIRE(s.controller.state().arm_state == fc::ArmState::Failsafe);
    rc.link_ok = true;
    rc.roll = 0.3F; // acro again: the quad rolls on the pilot's stick
    flight_test::run(s, rc, 0.3F);
    CHECK(s.controller.state().arm_state == fc::ArmState::Armed);
    CHECK(s.controller.state().mode == fc::Mode::Acro);
    CHECK(tilt_deg(s) > 10.0F);
}

TEST_CASE("failsafe: after it stops the motors, ARM must be cycled to fly again", "[failsafe]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 50.0F);
    rc.link_ok = false;
    flight_test::run(s, rc, 1.5F);
    REQUIRE(s.controller.state().arm_state == fc::ArmState::Disarmed);
    // The link back, ARM still on and the throttle down: all set to arm but for the switch.
    rc.link_ok = true;
    rc.throttle = 0.0F;
    flight_test::run(s, rc, 1.0F);
    CHECK(s.controller.state().arm_state == fc::ArmState::Disarmed);
    CHECK(motors_off(s));
}

TEST_CASE("failsafe: ARM off stops the motor commands on the very next step", "[failsafe]") {
    // The target is 10 ms: this is one step, 125 us.
    const fc::Mode mode = GENERATE(fc::Mode::Acro, fc::Mode::Angle);
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, mode, 50.0F);
    rc.throttle = 0.6F;
    flight_test::run(s, rc, 0.2F);
    rc.arm_switch = false;
    sim::step(s, rc, flight_test::kDt);
    CHECK(motors_off(s));
    CHECK(s.controller.state().arm_state == fc::ArmState::Disarmed);
}
