#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <fc/arming.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

// At least one test per transition in arming.hpp's table, every way arming must *not* happen, and
// the reasons it gives.

namespace {

constexpr float kDt = 0.001F;

fc::RcInput rc(bool arm, float throttle = 0.0F, bool link = true) {
    fc::RcInput r;
    r.arm_switch = arm;
    r.throttle = throttle;
    r.link_ok = link;
    return r;
}

// Runs `seconds` of updates with the same input; returns the state at the end.
fc::ArmState hold(fc::Arming& a, const fc::RcInput& in, float seconds, bool ready = true) {
    const auto steps = std::lround(seconds / kDt);
    for (long i = 0; i < steps; ++i) {
        a.update(in, ready, kDt);
    }
    return a.state();
}

// An Arming that has seen the switch off and is now armed.
fc::Arming armed() {
    fc::Arming a;
    a.update(rc(false), true, kDt);
    a.update(rc(true), true, kDt);
    REQUIRE(a.state() == fc::ArmState::Armed);
    return a;
}

} // namespace

TEST_CASE("arming starts disarmed", "[arming]") {
    const fc::Arming a;
    CHECK(a.state() == fc::ArmState::Disarmed);
}

// ---------------------------------------------------------------------------
// Disarmed -> Armed, and every way it must not happen
// ---------------------------------------------------------------------------

TEST_CASE("arming: ARM off, then on with the throttle down, arms", "[arming]") {
    fc::Arming a;
    CHECK(a.update(rc(false), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: a switch already on at power-up never arms until it is cycled", "[arming]") {
    fc::Arming a;
    CHECK(hold(a, rc(true), 2.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: the throttle must be down", "[arming]") {
    const float throttle = GENERATE(0.05F, 0.2F, 1.0F);
    CAPTURE(throttle);
    fc::Arming a;
    a.update(rc(false), true, kDt);
    CHECK(hold(a, rc(true, throttle), 0.5F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::ThrottleHigh);
}

TEST_CASE("arming: a throttle that isn't a number isn't down", "[arming]") {
    fc::Arming a;
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true, std::nanf("")), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::ThrottleHigh);
}

TEST_CASE("arming: a flip the throttle blocked doesn't count when the throttle comes down",
          "[arming]") {
    // The switch was seen off first, but it went on with the throttle up. Lowering the throttle
    // with ARM still on must not arm by itself: the pilot flips ARM again (Betaflight's ARMSWITCH).
    fc::Arming a;
    a.update(rc(false), true, kDt);
    a.update(rc(true, 0.5F), true, kDt);
    CHECK(a.update(rc(true, 0.0F), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: the throttle is asked for before the switch", "[arming]") {
    // On from power-up with the throttle up: the switch must be cycled once the throttle is down,
    // so the throttle is the reason to show first.
    fc::Arming a;
    a.update(rc(true, 0.5F), true, kDt);
    CHECK(a.blocked_by() == fc::ArmBlock::ThrottleHigh);
}

TEST_CASE("arming: not while the gyro is calibrating", "[arming]") {
    fc::Arming a;
    a.update(rc(false), false, kDt);
    CHECK(hold(a, rc(true), 0.5F, false) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::NotCalibrated);
    // The calibration ends with ARM still on: that flip was blocked, so it must not arm by itself.
    CHECK(hold(a, rc(true), 1.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: not tilted further than max_tilt_deg, and a flip while tilted doesn't count",
          "[arming]") {
    fc::Arming a;
    a.update(rc(false), true, kDt, 30.0F);
    CHECK(a.blocked_by() == fc::ArmBlock::Tilted);
    CHECK(a.update(rc(true), true, kDt, 30.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::Tilted);
    // Set down level with ARM still on: that flip was blocked, so it must not arm by itself.
    CHECK(a.update(rc(true), true, kDt, 3.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt, 3.0F);
    CHECK(a.update(rc(true), true, kDt, 3.0F) == fc::ArmState::Armed);
}

TEST_CASE("arming: up to max_tilt_deg arms, and a tilt that isn't a number doesn't", "[arming]") {
    const float limit = fc::ArmingConfig{}.max_tilt_deg;
    fc::Arming at_limit;
    at_limit.update(rc(false), true, kDt, limit);
    CHECK(at_limit.update(rc(true), true, kDt, limit) == fc::ArmState::Armed);

    fc::Arming unknown;
    const float nan = std::nanf("");
    unknown.update(rc(false), true, kDt, nan);
    CHECK(unknown.update(rc(true), true, kDt, nan) == fc::ArmState::Disarmed);
    CHECK(unknown.blocked_by() == fc::ArmBlock::Tilted);
}

TEST_CASE("arming: once armed, a tilt doesn't disarm", "[arming]") {
    fc::Arming a = armed();
    CHECK(a.update(rc(true, 0.5F), true, kDt, 120.0F) == fc::ArmState::Armed);
}

TEST_CASE("arming: the tilt limit's default is Betaflight's small_angle, 25 degrees", "[arming]") {
    CHECK(fc::ArmingConfig{}.max_tilt_deg == 25.0F);
}

TEST_CASE("arming: ARM off through the calibration counts as seen off", "[arming]") {
    fc::Arming a;
    hold(a, rc(false), 0.5F, false);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: ARM switched on during a link outage doesn't arm when the link returns",
          "[arming]") {
    // Seen off with the link up, then the link drops: the switch can't be watched, so the "off"
    // is forgotten (Betaflight's NOT_DISARMED).
    fc::Arming a;
    a.update(rc(false), true, kDt);
    hold(a, rc(true, 0.0F, false), 0.1F);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
}

TEST_CASE("arming: not without the link, and an OFF switch read without it isn't trusted",
          "[arming]") {
    fc::Arming a;
    a.update(rc(false, 0.0F, false), true, kDt); // "off", but the receiver's values are stale
    CHECK(a.blocked_by() == fc::ArmBlock::NoLink);
    CHECK(a.update(rc(true, 0.0F, false), true, kDt) == fc::ArmState::Disarmed);
    // Link back with the switch on: it was never seen off, so it still doesn't arm.
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
}

TEST_CASE("arming: with everything ready and ARM off it says so", "[arming]") {
    fc::Arming a;
    a.update(rc(false), true, kDt);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchOff);
}

// ---------------------------------------------------------------------------
// Armed -> Disarmed
// ---------------------------------------------------------------------------

TEST_CASE("arming: ARM off disarms at once, at any throttle", "[arming]") {
    const float throttle = GENERATE(0.0F, 0.5F, 1.0F);
    CAPTURE(throttle);
    fc::Arming a = armed();
    a.update(rc(true, throttle), true, kDt);
    CHECK(a.update(rc(false, throttle), true, kDt) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: after a disarm the switch can arm again straight away", "[arming]") {
    fc::Arming a = armed();
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: raising the throttle while armed stays armed", "[arming]") {
    fc::Arming a = armed();
    CHECK(hold(a, rc(true, 0.8F), 5.0F) == fc::ArmState::Armed);
    CHECK(a.blocked_by() == fc::ArmBlock::None);
}

// ---------------------------------------------------------------------------
// Armed -> Failsafe -> Armed or Disarmed
// ---------------------------------------------------------------------------

TEST_CASE("arming: losing the link while armed enters failsafe", "[arming]") {
    fc::Arming a = armed();
    CHECK(a.update(rc(true, 0.5F, false), true, kDt) == fc::ArmState::Failsafe);
    CHECK(a.blocked_by() == fc::ArmBlock::None);
}

TEST_CASE("arming: losing the link while disarmed changes nothing", "[arming]") {
    fc::Arming a;
    CHECK(hold(a, rc(true, 0.0F, false), 2.0F) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: the link back within a second with ARM on resumes armed flight", "[arming]") {
    fc::Arming a = armed();
    hold(a, rc(true, 0.5F, false), 0.5F);
    REQUIRE(a.state() == fc::ArmState::Failsafe);
    CHECK(a.failsafe_time_s() > 0.4F);
    CHECK(a.update(rc(true, 0.5F), true, kDt) == fc::ArmState::Armed);
    CHECK(a.failsafe_time_s() == 0.0F);
}

TEST_CASE("arming: the link back with ARM off disarms, and arming again is allowed", "[arming]") {
    fc::Arming a = armed();
    hold(a, rc(true, 0.5F, false), 0.3F);
    CHECK(a.update(rc(false), true, kDt) == fc::ArmState::Disarmed);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: failsafe cuts the motors after a second", "[arming]") {
    fc::Arming a = armed();
    CHECK(hold(a, rc(true, 0.5F, false), 0.99F) == fc::ArmState::Failsafe);
    CHECK(hold(a, rc(true, 0.5F, false), 0.02F) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: the switch ignored during failsafe: OFF without the link doesn't disarm",
          "[arming]") {
    fc::Arming a = armed();
    CHECK(a.update(rc(false, 0.0F, false), true, kDt) == fc::ArmState::Failsafe);
}

TEST_CASE("arming: after a failsafe timeout ARM must be cycled before arming again", "[arming]") {
    fc::Arming a = armed();
    hold(a, rc(true, 0.5F, false), 1.5F);
    REQUIRE(a.state() == fc::ArmState::Disarmed);
    // The link is back, ARM still on, throttle down: it must not re-arm by itself.
    CHECK(hold(a, rc(true), 1.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: the link back after the hold time, ARM still on, stays disarmed", "[arming]") {
    fc::Arming a = armed();
    hold(a, rc(true, 0.5F, false), 1.05F);
    CHECK(a.update(rc(true, 0.0F), true, kDt) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: the link back on the very step the hold runs out is too late", "[arming]") {
    // Steps of 1/8 s add up exactly in binary, so the boundary is sharp: the step that enters
    // failsafe counts no time, seven more make 0.875 s, and the link returns on the eighth, as the
    // second runs out.
    constexpr float kStep = 0.125F;
    fc::Arming a = armed();
    a.update(rc(true, 0.5F, false), true, kStep);
    for (int i = 0; i < 7; ++i) {
        a.update(rc(true, 0.5F, false), true, kStep);
    }
    REQUIRE(a.state() == fc::ArmState::Failsafe);
    CHECK(a.update(rc(true, 0.0F), true, kStep) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: the failsafe hold time comes from the config", "[arming]") {
    fc::Arming a({.throttle_low = 0.05F, .failsafe_hold_s = 0.2F});
    a.update(rc(false), true, kDt);
    a.update(rc(true), true, kDt);
    CHECK(hold(a, rc(true, 0.5F, false), 0.19F) == fc::ArmState::Failsafe);
    CHECK(hold(a, rc(true, 0.5F, false), 0.02F) == fc::ArmState::Disarmed);
}

TEST_CASE("arming: the throttle limit comes from the config", "[arming]") {
    fc::Arming a({.throttle_low = 0.2F, .failsafe_hold_s = 1.0F});
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true, 0.15F), true, kDt) == fc::ArmState::Armed);
}

namespace {

// The words of every reason not to arm. Every number a reason could be is tried, so that one
// added later is here too: a number that is no reason reads "?".
std::vector<std::string> reason_texts() {
    std::vector<std::string> texts;
    for (int number = 1; number < 256; ++number) {
        const std::string text = fc::to_string(static_cast<fc::ArmBlock>(number));
        if (text != "?") {
            texts.push_back(text);
        }
    }
    return texts;
}

} // namespace

TEST_CASE("arming: every reason not to arm has words of its own", "[arming]") {
    // For the screen that says why the quad won't arm: no two the same, and none left blank.
    const std::vector<std::string> texts = reason_texts();
    CHECK(texts.size() >= 8); // the eight there were when this was written
    for (const std::string& text : texts) {
        CAPTURE(text);
        CHECK_FALSE(text.empty());
        CHECK(std::ranges::count(texts, text) == 1);
    }
    CHECK(std::string(fc::to_string(fc::ArmBlock::RunawayTakeoff)) != "?");
    // A number that is no reason, or no state, isn't given another's name.
    CHECK(std::string(fc::to_string(static_cast<fc::ArmBlock>(200))) == "?");
    CHECK(std::string(fc::to_string(static_cast<fc::ArmState>(200))) == "?");
}

TEST_CASE("arming: every state and reason has a name", "[arming]") {
    CHECK(std::string(fc::to_string(fc::ArmState::Disarmed)) == "disarmed");
    CHECK(std::string(fc::to_string(fc::ArmState::Armed)) == "armed");
    CHECK(std::string(fc::to_string(fc::ArmState::Failsafe)) == "FAILSAFE");
    CHECK(std::string(fc::to_string(fc::ArmBlock::None)).empty());
    CHECK_FALSE(std::string(fc::to_string(fc::ArmBlock::NoLink)).empty());
    CHECK_FALSE(std::string(fc::to_string(fc::ArmBlock::SwitchNotCycled)).empty());
}

TEST_CASE("arming: a failing sensor is the reason, even before the gyro is calibrated",
          "[arming]") {
    // The calibration waits for good readings, so with none it never ends: "calibrating" would
    // be shown for ever, and it asks the pilot only to keep the quad still.
    fc::Arming a;
    a.update(rc(false), false, kDt, 0.0F, false);
    CHECK(a.blocked_by() == fc::ArmBlock::SensorFault);
    // Good readings, and the calibration still to finish: now that is the reason.
    a.update(rc(false), false, kDt, 0.0F, true);
    CHECK(a.blocked_by() == fc::ArmBlock::NotCalibrated);
    // And a bad reading in the middle of the calibration shows while it lasts.
    a.update(rc(false), false, kDt, 0.0F, false);
    CHECK(a.blocked_by() == fc::ArmBlock::SensorFault);
}

TEST_CASE("arming: not during a sensor fault, and a flip during one doesn't count", "[arming]") {
    fc::Arming a;
    a.update(rc(false), true, kDt, 0.0F, false);
    CHECK(a.blocked_by() == fc::ArmBlock::SensorFault);
    CHECK(a.update(rc(true), true, kDt, 0.0F, false) == fc::ArmState::Disarmed);
    CHECK(a.update(rc(true), true, kDt, 0.0F, true) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchNotCycled);
    a.update(rc(false), true, kDt);
    CHECK(a.update(rc(true), true, kDt) == fc::ArmState::Armed);
}

TEST_CASE("arming: once armed, a sensor fault doesn't disarm", "[arming]") {
    fc::Arming a = armed();
    CHECK(a.update(rc(true, 0.5F), true, kDt, 0.0F, false) == fc::ArmState::Armed);
}

TEST_CASE("arming: disarm_runaway disarms at once, and no arming until ARM is seen off",
          "[arming]") {
    fc::Arming a = armed();
    a.disarm_runaway();
    CHECK(a.state() == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::RunawayTakeoff);
    CHECK(hold(a, rc(true), 1.0F) == fc::ArmState::Disarmed);
    CHECK(a.blocked_by() == fc::ArmBlock::RunawayTakeoff);
    // Off without the link doesn't count: the switch can't be seen.
    a.update(rc(false, 0.0F, false), true, kDt);
    CHECK(a.blocked_by() == fc::ArmBlock::NoLink);
    a.update(rc(true), true, kDt);
    CHECK(a.blocked_by() == fc::ArmBlock::RunawayTakeoff);
    a.update(rc(false), true, kDt);
    CHECK(a.blocked_by() == fc::ArmBlock::SwitchOff);
    a.update(rc(true), true, kDt);
    CHECK(a.state() == fc::ArmState::Armed);
}

TEST_CASE("arming: disarm_runaway works in failsafe too", "[arming]") {
    fc::Arming a = armed();
    a.update(rc(true, 0.0F, false), true, kDt);
    REQUIRE(a.state() == fc::ArmState::Failsafe);
    a.disarm_runaway();
    CHECK(a.state() == fc::ArmState::Disarmed);
    CHECK(a.failsafe_time_s() == 0.0F);
}
