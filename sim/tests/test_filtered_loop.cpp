#include <catch2/catch_test_macros.hpp>

#include <fc/flight_controller.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>

#include <cmath>
#include <vector>

// The gyro and D-term filters, flown in the whole simulation: the noisy gyro makes the motor
// commands fuzzy (the D term magnifies noise most), and the filters calm them.

namespace {

// The spread (standard deviation) of a series of values.
class Spread {
public:
    void add(double v) {
        sum_ += v;
        squares_ += v * v;
        ++n_;
    }
    [[nodiscard]] double stddev() const {
        const double mean = sum_ / n_;
        return std::sqrt(std::fmax((squares_ / n_) - (mean * mean), 0.0));
    }

private:
    double sum_{};
    double squares_{};
    int n_{};
};

// Turns the controller's gyro filter and every axis's D-term filter off: a cut-off of 0 is off.
void filters_off(sim::SimState& s) {
    fc::Config cfg = s.controller.config();
    cfg.gyro_cutoff_hz = 0.0F;
    cfg.rates.roll.d_cutoff_hz = 0.0F;
    cfg.rates.pitch.d_cutoff_hz = 0.0F;
    cfg.rates.yaw.d_cutoff_hz = 0.0F;
    s.controller.set_config(cfg);
}

// The spread of motor 1's command over a second of hovering in acro.
double motor_noise(bool noise_on, bool filters_on) {
    sim::SimState s;
    s.imu.set_noise_enabled(noise_on);
    if (!filters_on) {
        filters_off(s);
    }
    const fc::RcInput rc = flight_test::take_off(s);
    Spread motor;
    for (int i = 0; i < flight_test::steps_in(1.0F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        motor.add(static_cast<double>(s.controller.state().motors.m[0]));
    }
    return motor.stddev();
}

// The spread of each axis's D term over half a second of hovering in acro.
fc::Vec3 d_term_noise(bool filters_on) {
    sim::SimState s;
    if (!filters_on) {
        filters_off(s);
    }
    const fc::RcInput rc = flight_test::take_off(s);
    Spread roll;
    Spread pitch;
    Spread yaw;
    for (int i = 0; i < flight_test::steps_in(0.5F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        roll.add(static_cast<double>(s.controller.state().pid[0].d));
        pitch.add(static_cast<double>(s.controller.state().pid[1].d));
        yaw.add(static_cast<double>(s.controller.state().pid[2].d));
    }
    return {.x = static_cast<float>(roll.stddev()),
            .y = static_cast<float>(pitch.stddev()),
            .z = static_cast<float>(yaw.stddev())};
}

} // namespace

TEST_CASE("filtered loop: with a perfect gyro the motor commands are steady in a hover",
          "[filtered loop]") {
    CHECK(motor_noise(false, true) < 1e-4);
}

TEST_CASE("filtered loop: filtering makes the noisy motor commands at least 5 times calmer",
          "[filtered loop]") {
    const double raw = motor_noise(true, false);
    const double filtered = motor_noise(true, true);
    INFO("motor 1's command: standard deviation " << raw << " unfiltered, " << filtered
                                                  << " filtered");
    CHECK(raw > 0.03);      // without filters the motors are busy
    CHECK(filtered < 0.01); // with them they aren't
    CHECK(filtered < raw / 5.0);
}

TEST_CASE("filtered loop: the rate loop measures the gyro smoothed", "[filtered loop]") {
    // Against the quad's true rate, the measured rate wanders much less than the raw gyro: a
    // 60 Hz first-order filter shrinks noise drawn 1000 times a second (imu_model.hpp) to about
    // 0.43 of itself.
    sim::SimState s;
    const fc::RcInput rc = flight_test::take_off(s);
    Spread raw_error;
    Spread measured_error;
    for (int i = 0; i < flight_test::steps_in(1.0F); ++i) {
        const float truth_dps = fc::rad_to_deg(s.quad.state().rate_rps.x); // what this step samples
        sim::step(s, rc, flight_test::kDt);
        raw_error.add(static_cast<double>(s.imu_sample.gyro_dps.x - truth_dps));
        measured_error.add(static_cast<double>(s.controller.state().gyro_dps.x - truth_dps));
    }
    INFO("error spread: raw " << raw_error.stddev() << " dps, measured " << measured_error.stddev()
                              << " dps");
    CHECK(measured_error.stddev() < raw_error.stddev() / 2.0);
}

TEST_CASE("filtered loop: with the filters off the rate loop measures the gyro as it is",
          "[filtered loop]") {
    // Unfiltered, the measured rate differs from the raw gyro by a constant at most: the bias the
    // calibration removes.
    sim::SimState s;
    filters_off(s);
    const fc::RcInput rc = flight_test::take_off(s);
    Spread difference;
    for (int i = 0; i < flight_test::steps_in(0.5F); ++i) {
        sim::step(s, rc, flight_test::kDt);
        difference.add(
            static_cast<double>(s.controller.state().gyro_dps.x - s.imu_sample.gyro_dps.x));
    }
    CHECK(difference.stddev() < 1e-3);
}

TEST_CASE("filtered loop: the D-term filter calms roll's and pitch's D terms; yaw has none",
          "[filtered loop]") {
    const fc::Vec3 off = d_term_noise(false);
    const fc::Vec3 on = d_term_noise(true);
    INFO("D-term spread off " << off.x << " " << off.y << " " << off.z << ", on " << on.x << " "
                              << on.y << " " << on.z);
    CHECK(on.x < off.x / 3.0F);
    CHECK(on.y < off.y / 3.0F);
    // Yaw's D gain is 0 (rate_controller.hpp says why), so there is nothing to calm.
    CHECK(off.z == 0.0F);
    CHECK(on.z == 0.0F);
}

TEST_CASE("filtered loop: with noise and filters the quad hovers in acro without tumbling",
          "[filtered loop]") {
    sim::SimState s;
    const fc::RcInput rc = flight_test::take_off(s);
    const std::vector<sim::HardHit> hits = flight_test::run(s, rc, 2.0F);
    // Acro holds the rate at zero; only a gyro bias left over lets the attitude creep.
    CHECK(fc::tilt_rad(s.quad.state().attitude) < fc::deg_to_rad(5.0F));
    CHECK(hits.empty());
}
