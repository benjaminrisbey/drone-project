#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>
#include <fc/vec3.hpp>

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// The gyro calibration and the attitude estimate, flown in the whole simulation with the IMU's
// noise on.

namespace {

// The angle between the estimate's "down" and the true one, degrees: roll and pitch error
// together, heading ignored.
double estimate_error_deg(const sim::SimState& s) {
    const fc::Vec3 down{.x = 0.0F, .y = 0.0F, .z = 1.0F};
    const float c = std::clamp(fc::dot(fc::rotate_inverse(s.controller.state().attitude, down),
                                       fc::rotate_inverse(s.quad.state().attitude, down)),
                               -1.0F, 1.0F);
    return static_cast<double>(fc::rad_to_deg(std::acos(c)));
}

} // namespace

TEST_CASE("estimate in flight: the motors stay off while the gyro calibrates", "[estimate]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::idle();
    rc.arm_switch = true; // on from power-up
    rc.throttle = 0.5F;
    flight_test::run(s, rc, 0.9F);
    CHECK_FALSE(s.controller.state().calibrated);
    for (const float m : s.controller.state().motors.m) {
        CHECK(m == 0.0F);
    }
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("estimate in flight: the gyro is calibrated a second after power-up", "[estimate]") {
    sim::SimState s;
    flight_test::run(s, flight_test::idle(), 1.1F);
    CHECK(s.controller.state().calibrated);
}

TEST_CASE("estimate in flight: the estimate has settled on the truth before take-off",
          "[estimate]") {
    sim::SimState s;
    flight_test::run(s, flight_test::idle(), 1.5F);
    CHECK(estimate_error_deg(s) < 0.5);
}

TEST_CASE("estimate in flight: the rate loop measures the gyro with its bias taken out",
          "[estimate]") {
    // On average over a hover, the measured rate matches the true rate, though the raw gyro is off
    // by its bias.
    sim::SimState s;
    const fc::RcInput rc = flight_test::take_off(s);
    double measured_off = 0.0;
    const int n = flight_test::steps_in(1.0F);
    for (int i = 0; i < n; ++i) {
        const float truth_dps = fc::rad_to_deg(s.quad.state().rate_rps.y);
        sim::step(s, rc, flight_test::kDt);
        measured_off += static_cast<double>(s.controller.state().gyro_dps.y - truth_dps);
    }
    CHECK_THAT(measured_off / n, WithinAbs(0.0, 0.1));
    CHECK(std::fabs(s.imu.gyro_bias_dps().y) > 0.2F); // so the test means something
}

TEST_CASE("estimate in flight: within 2 degrees of the truth through 20 s of acro flying",
          "[estimate]") {
    // Sines on the rate sticks (90, 72 and 27 dps at their peaks) swing the quad about 30 degrees
    // each way in roll and pitch, with some yaw, 100 m up; a little more throttle than a hover
    // makes up for the tilt. Each stick is the one that asks for its rate through the rates'
    // curve, so the swing stays the same whatever the rates are set to.
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 100.0F);
    const float hover = flight_test::hover_throttle(s);
    const fc::RateConfig r;
    double worst = 0.0;
    int hard_hits = 0;
    const int steps = flight_test::steps_in(20.0F);
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * flight_test::kDt;
        const float two_pi = 2.0F * std::numbers::pi_v<float>;
        rc.roll = flight_test::stick_for_rate(90.0F * std::cos(two_pi * 0.5F * t), r.center_dps.x,
                                              r.max_rate_dps.x, r.expo.x);
        rc.pitch = flight_test::stick_for_rate(72.0F * std::cos((two_pi * 0.4F * t) + 1.0F),
                                               r.center_dps.y, r.max_rate_dps.y, r.expo.y);
        rc.yaw = flight_test::stick_for_rate(27.0F * std::sin(two_pi * 0.2F * t), r.center_dps.z,
                                             r.max_rate_dps.z, r.expo.z);
        rc.throttle = hover * 1.08F;
        hard_hits += sim::step(s, rc, flight_test::kDt) ? 1 : 0;
        worst = std::max(worst, estimate_error_deg(s));
    }
    INFO("worst estimate error " << worst << " degrees");
    CHECK(worst < 2.0);
    CHECK(hard_hits == 0);
}

namespace {

// The accelerometer's trust, averaged over 10 s of hovering in angle mode, with the motors
// shaking it `vibration_g` at full prop speed and the estimator's filter at `cutoff_hz`.
double hover_trust(float vibration_g, float cutoff_hz) {
    fc::Config cfg = sim::controller_config();
    cfg.attitude.accel_cutoff_hz = cutoff_hz;
    sim::SimState s;
    s.controller = fc::FlightController{cfg};
    sim::ImuNoise noise;
    noise.accel_vibration_g = vibration_g;
    s.imu = sim::ImuModel{noise};
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 100.0F);
    double trust = 0.0;
    const int n = flight_test::steps_in(10.0F);
    for (int i = 0; i < n; ++i) {
        sim::step(s, rc, flight_test::kDt);
        trust += static_cast<double>(s.controller.state().accel_trust) / n;
    }
    return trust;
}

} // namespace

TEST_CASE("estimate in flight: the accelerometer keeps its trust in a hover, the motors shaking it",
          "[estimate]") {
    const float cutoff_hz = fc::AttitudeConfig{}.accel_cutoff_hz;
    const float vibration_g = sim::ImuNoise{}.accel_vibration_g;
    const double trust = hover_trust(vibration_g, cutoff_hz);
    const double unfiltered = hover_trust(vibration_g, 0.0F);
    INFO("trust " << trust << ", unfiltered " << unfiltered);
    CHECK(trust > 0.75);
    CHECK(unfiltered < 0.5);
    // Shaken five times as hard, a rough quad, it is still trusted four times as much as it
    // would be unfiltered. (The simulator's vibration is the same at every frequency. A real
    // quad's is mostly at its motors' speeds, far above the filter, which then takes more out.)
    const double rough = hover_trust(5.0F * vibration_g, cutoff_hz);
    const double rough_unfiltered = hover_trust(5.0F * vibration_g, 0.0F);
    INFO("rough: trust " << rough << ", unfiltered " << rough_unfiltered);
    CHECK(rough > 0.35);
    CHECK(rough_unfiltered < 0.15);
    CHECK(rough > 3.0 * rough_unfiltered);
}

TEST_CASE("estimate in flight: back within 2 degrees soon after a full roll", "[estimate]") {
    sim::SimState s;
    fc::RcInput rc = flight_test::take_off(s, fc::Mode::Acro, 100.0F);
    rc.roll = 1.0F;
    rc.throttle = 0.45F;
    flight_test::run(s, rc, 360.0F / fc::RateConfig{}.max_rate_dps.x); // about a full roll
    rc.roll = 0.0F;
    rc.throttle = flight_test::hover_throttle(s);
    flight_test::run(s, rc, 3.0F);
    CHECK(estimate_error_deg(s) < 2.0);
}
