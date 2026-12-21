#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/angle.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>
#include <fc/rc.hpp>
#include <fc/vec3.hpp>

#include "flight_helpers.hpp"
#include "late_link.hpp"
#include <sim/simulation.hpp>

#include <algorithm>
#include <cmath>

using Catch::Matchers::WithinAbs;

// Angle mode, flown in the whole simulation on the attitude estimate, with the IMU's noise on.

namespace {

float roll_deg(const sim::SimState& s) {
    return fc::rad_to_deg(fc::to_euler(s.quad.state().attitude).roll_rad);
}

float pitch_deg(const sim::SimState& s) {
    return fc::rad_to_deg(fc::to_euler(s.quad.state().attitude).pitch_rad);
}

float tilt_deg(const sim::SimState& s) {
    return fc::rad_to_deg(fc::tilt_rad(s.quad.state().attitude));
}

// Angle mode's tilt at full stick.
const float kMaxTiltDeg = fc::AngleConfig{}.max_tilt_deg;

// The tilt a roll or pitch stick asks for: as Betaflight's angle mode, the stick through the
// default rates (70 x + 600 x |x| deg/s), as a share of full stick's 670, times the limit.
double tilt_for_stick_deg(float stick) {
    const auto x = static_cast<double>(stick);
    return static_cast<double>(kMaxTiltDeg) * ((70.0 * x) + (600.0 * x * std::fabs(x))) / 670.0;
}

} // namespace

TEST_CASE("angle mode: full roll stick tilts to the limit and holds it", "[angle mode]") {
    // Flown as a pilot would, with more throttle in the bank to hold altitude: thrust up by
    // 1 / cos tilt, and thrust goes as the throttle squared.
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.roll = 1.0F;
    rc.throttle = flight_test::hover_throttle(s) / std::sqrt(std::cos(fc::deg_to_rad(kMaxTiltDeg)));
    const auto limit = static_cast<double>(kMaxTiltDeg);
    flight_test::run(s, rc, 1.5F);
    CHECK_THAT(roll_deg(s), WithinAbs(limit, 2.0));
    flight_test::run(s, rc, 1.5F);
    CHECK_THAT(roll_deg(s), WithinAbs(limit, 2.0));
}

TEST_CASE("angle mode: at fixed throttle a long full-stick dash leans only a little past the limit",
          "[angle mode]") {
    // With the throttle left at hover the quad sinks as it banks. The accelerometer reads the
    // thrust along the quad's own axis: it can't tell that sideways acceleration from gravity, so
    // whenever the reading is near 1 g it pulls the estimate towards level, and flying on that
    // estimate the real tilt creeps past the limit. Sinking, though, the props meet air from below
    // and push harder, the reading moves away from 1 g, and the estimator, which trusts the
    // accelerometer only near 1 g, ignores most of it. (The reading is filtered first, so it is
    // the quad's acceleration that loses it its trust, not the motors' shaking.)
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.roll = 1.0F;
    float worst = 0.0F;
    for (int i = 0; i < flight_test::steps_in(6.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        worst = std::max(worst, roll_deg(s));
    }
    INFO("worst roll " << worst << " deg");
    CHECK(worst < kMaxTiltDeg + 5.0F);
}

TEST_CASE("angle mode: pitch stick forward tilts the nose down", "[angle mode]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.pitch = 0.6F;
    flight_test::run(s, rc, 1.5F);
    // About 21 degrees, on the estimate the angle loop flies by.
    const float estimate_deg =
        fc::rad_to_deg(fc::to_euler(s.controller.state().attitude).pitch_rad);
    CHECK_THAT(estimate_deg, WithinAbs(-tilt_for_stick_deg(0.6F), 1.0));
    // The quad itself leans a little further. With the throttle left at the hover it speeds
    // away, and the accelerometer, reading close to 1 g along the quad's own mast, pulls the
    // estimate towards level (the next test but one says more).
    CHECK_THAT(pitch_deg(s), WithinAbs(-tilt_for_stick_deg(0.6F), 3.0));
    CHECK(pitch_deg(s) < estimate_deg);
}

TEST_CASE("angle mode: letting go of the sticks levels the quad within a second", "[angle mode]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.roll = 1.0F;
    rc.pitch = -0.7F;
    flight_test::run(s, rc, 1.0F);
    REQUIRE(tilt_deg(s) > 20.0F);
    rc.roll = 0.0F;
    rc.pitch = 0.0F;
    flight_test::run(s, rc, 1.0F);
    CHECK(tilt_deg(s) < 2.0F);
}

TEST_CASE("angle mode: it hovers hands-off for 30 s on the estimate", "[angle mode]") {
    sim::SimState s;
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 20.0F);
    const fc::Vec3 start = s.quad.state().position_m;
    float worst_tilt = 0.0F;
    for (int i = 0; i < flight_test::steps_in(30.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        worst_tilt = std::max(worst_tilt, tilt_deg(s));
    }
    const fc::Vec3 moved = s.quad.state().position_m - start;
    INFO("worst tilt " << worst_tilt << " deg; drifted " << moved.x << " m north, " << moved.y
                       << " m east, " << moved.z << " m down");
    CHECK(worst_tilt < 2.0F); // no oscillation, no flips
    CHECK(std::hypot(moved.x, moved.y) < 5.0F);
    CHECK_FALSE(s.quad.state().on_ground);
}

TEST_CASE("angle mode: it tilts and levels off calmly when the commands reach the rotors late",
          "[angle mode]") {
    // The mode a first hover is flown in, on the quad that leaves the loops least room: motors
    // twice as quick and a frame twice as easy to turn as ours, and the commands 4 ms late. The
    // first roll and pitch gains shook it from the moment it took off.
    flight_test::LateFlight flight(flight_test::quick_quad(), 4);
    fc::RcInput rc = flight.take_off(fc::Mode::Angle, 100.0F);
    rc.roll = 0.5F;
    flight.run(rc, 1.0F);
    CHECK_THAT(roll_deg(flight.s), WithinAbs(tilt_for_stick_deg(0.5F), 2.0));
    rc.roll = 0.0F;
    flight.run(rc, 1.0F);
    CHECK(tilt_deg(flight.s) < 2.0F);

    // Level again, a second of it: the roll and pitch rates stay small.
    double squares = 0.0;
    const int steps = flight_test::steps_in(1.0F);
    for (int i = 0; i < steps; ++i) {
        flight.step(rc);
        const fc::Vec3 rate_dps = flight.s.quad.state().rate_rps * fc::kDegPerRad;
        squares += static_cast<double>((rate_dps.x * rate_dps.x) + (rate_dps.y * rate_dps.y));
    }
    const double rate_rms = std::sqrt(squares / steps);
    INFO("roll and pitch rate together: " << rate_rms << " dps rms");
    CHECK(rate_rms < 3.0);
}

TEST_CASE("angle mode: knocked over to 40 degrees, it rights itself", "[angle mode]") {
    sim::SimState s;
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    // A gust, as it were: tilt the real quad suddenly, the estimate following through the gyro.
    flight_test::run(s, rc, 0.1F);
    sim::QuadState& q = s.quad.state();
    q.rate_rps = {.x = fc::deg_to_rad(400.0F), .y = 0.0F, .z = 0.0F}; // 400 dps of roll, just once
    flight_test::run(s, rc, 1.5F);
    CHECK(tilt_deg(s) < 2.0F);
}

TEST_CASE("angle mode: the yaw stick still sets a rotation rate", "[angle mode]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.yaw = 0.5F;
    flight_test::run(s, rc, 0.5F);
    // Within 5 %: for the first second yaw's I term carries the rate a few percent past.
    const fc::RateConfig rates;
    const auto expected = static_cast<double>(
        fc::actual_rate_dps(0.5F, rates.center_dps.z, rates.max_rate_dps.z, rates.expo.z));
    CHECK_THAT(fc::rad_to_deg(s.quad.state().rate_rps.z), WithinAbs(expected, 0.05 * expected));
    CHECK(tilt_deg(s) < 3.0F);
}

TEST_CASE("angle mode: the angle loop works from the attitude estimate", "[angle mode]") {
    // The flight controller can't see the truth: its rate setpoint must come from its estimate.
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.roll = 0.3F;
    for (int i = 0; i < flight_test::steps_in(0.2F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        const fc::Vec3 expected = fc::angle_rate_setpoint_dps(
            s.controller.state().command, fc::to_euler(s.controller.state().attitude),
            fc::AngleConfig{});
        REQUIRE_THAT(s.controller.state().rate_setpoint_dps.x,
                     WithinAbs(static_cast<double>(expected.x), 1e-3));
        REQUIRE_THAT(s.controller.state().rate_setpoint_dps.y,
                     WithinAbs(static_cast<double>(expected.y), 1e-3));
    }
}

TEST_CASE("angle mode: the view shows the mode and the command", "[angle mode]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    rc.roll = 0.4F;
    flight_test::run(s, rc, 0.1F); // the sticks' smoothing catches up
    CHECK(s.controller.state().mode == fc::Mode::Angle);
    CHECK_THAT(s.controller.state().command.roll_deg, WithinAbs(tilt_for_stick_deg(0.4F), 1e-4));
}

TEST_CASE("angle mode: the MODE switch flips between acro and angle in flight", "[angle mode]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 100.0F);
    rc.roll = 0.3F; // acro: keep rolling, at 75 dps
    flight_test::run(s, rc, 0.3F);
    REQUIRE(roll_deg(s) > 15.0F);
    rc.roll = 0.0F;
    rc.mode = fc::Mode::Angle; // angle: back to level
    flight_test::run(s, rc, 1.0F);
    CHECK(tilt_deg(s) < 2.0F);
}
