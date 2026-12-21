#include <catch2/catch_test_macros.hpp>

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include "flight_helpers.hpp"
#include <sim/fc_link.hpp>
#include <sim/simulation.hpp>

#include <cmath>

// The link to the flight controller (sim/fc_link.hpp): the in-process link must be exactly the
// controller it wraps, and a step must fly whatever is at the other end of its link.

namespace {

// A stand-in for a controller at the other end of a link: it records what it was sent and answers
// with fixed motor commands and a state that says so.
class FakeLink final : public sim::FcLink {
public:
    explicit FakeLink(float command) {
        motors_.m = {command, command, command, command};
        state_.arm_state = fc::ArmState::Armed;
        state_.motors = motors_;
    }

    fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) override {
        ++updates;
        last_imu = imu;
        last_rc = rc;
        last_dt = dt;
        return motors_;
    }
    [[nodiscard]] const fc::State& state() const override {
        return state_;
    }
    [[nodiscard]] const fc::Config& config() const override {
        return config_;
    }
    void set_config(const fc::Config& cfg) override {
        config_ = cfg;
    }

    int updates{};
    fc::ImuSample last_imu{};
    fc::RcInput last_rc{};
    float last_dt{};

private:
    fc::MotorOutputs motors_{};
    fc::State state_{};
    fc::Config config_{};
};

// Calibrate and arm, climb, roll, lose the link: the sticks at each step of a short flight, 3.5 s.
constexpr float kFlightS = 3.5F;
fc::RcInput sticks_at(int step, float hover_throttle) {
    const float t = static_cast<float>(step) * flight_test::kDt;
    fc::RcInput rc = flight_test::idle(fc::Mode::Acro);
    if (t >= 1.5F) {
        rc.arm_switch = true;
    }
    if (t >= 1.7F) {
        rc.throttle = hover_throttle + 0.1F;
    }
    if (t >= 2.5F) {
        rc.roll = 0.3F;
    }
    if (t >= 2.8F) {
        rc.link_ok = false;
    }
    return rc;
}

} // namespace

TEST_CASE("fc link: the in-process link sends exactly the controller's own commands", "[fc_link]") {
    // Two controllers fed the same samples and sticks, one through the link, one directly.
    sim::SimState s;
    fc::FlightController direct(s.controller.config());
    sim::InProcessLink link(s.controller);
    const float hover = flight_test::hover_throttle(s);
    bool saw_armed = false;
    for (int i = 0; i < flight_test::steps_in(kFlightS); ++i) {
        const fc::RcInput rc = sticks_at(i, hover);
        sim::step(s, link, rc, flight_test::kDt);
        // What the simulation's radio sent: the sticks, with the frame's count.
        const fc::MotorOutputs expected = direct.update(s.imu_sample, s.rc_sent, flight_test::kDt);
        REQUIRE(link.state().motors.m == expected.m);
        REQUIRE(link.state().arm_state == direct.state().arm_state);
        saw_armed = saw_armed || link.state().arm_state == fc::ArmState::Armed;
    }
    CHECK(saw_armed);
    CHECK(s.quad.state().position_m.z < -0.5F); // it flew
}

TEST_CASE("fc link: the in-process link is the controller's state and settings", "[fc_link]") {
    fc::FlightController controller;
    sim::InProcessLink link(controller);
    CHECK(&link.state() == &controller.state());
    CHECK(&link.config() == &controller.config());

    fc::Config cfg = link.config();
    cfg.rates.roll.kp *= 2.0F;
    cfg.gyro_cutoff_hz = 0.0F;
    link.set_config(cfg);
    CHECK(controller.config().rates.roll.kp == cfg.rates.roll.kp);
    CHECK(controller.config().gyro_cutoff_hz == 0.0F);
}

TEST_CASE("fc link: a step flies the controller at the other end of its link and no other",
          "[fc_link]") {
    // Full commands from the link: the quad climbs, though the SimState's own controller is
    // disarmed (and never runs).
    sim::SimState s;
    FakeLink link(1.0F);
    fc::RcInput rc = flight_test::idle(fc::Mode::Angle);
    rc.roll = 0.25F;
    const int steps = flight_test::steps_in(0.5F);
    for (int i = 0; i < steps; ++i) {
        sim::step(s, link, rc, flight_test::kDt);
    }
    CHECK(link.updates == steps);
    CHECK(s.quad.state().position_m.z < -0.5F);
    CHECK(s.controller.state().arm_state == fc::ArmState::Disarmed);
    CHECK_FALSE(s.controller.state().calibrated);
}

TEST_CASE("fc link: a step sends the link the IMU sample, the sticks and the step", "[fc_link]") {
    sim::SimState s;
    FakeLink link(0.0F);
    fc::RcInput rc = flight_test::idle(fc::Mode::Acro);
    rc.pitch = -0.4F;
    rc.throttle = 0.2F;
    sim::step(s, link, rc, flight_test::kDt);
    sim::step(s, link, rc, flight_test::kDt);
    // The sample is the one the step took, stamped with the simulated time before the step.
    CHECK(link.last_imu.t_us == 125); // one step in
    CHECK(link.last_imu.gyro_dps.x == s.imu_sample.gyro_dps.x);
    CHECK(link.last_imu.accel_g.z == s.imu_sample.accel_g.z);
    CHECK(link.last_rc.pitch == rc.pitch);
    CHECK(link.last_rc.throttle == rc.throttle);
    CHECK(link.last_rc.mode == rc.mode);
    CHECK(link.last_dt == flight_test::kDt);
    // No commands from the link: the quad stays on the ground.
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("fc link: a step without a link flies the SimState's own controller, in process",
          "[fc_link]") {
    sim::SimState a;
    sim::SimState b;
    sim::InProcessLink link(b.controller);
    const float hover = flight_test::hover_throttle(a);
    for (int i = 0; i < flight_test::steps_in(kFlightS); ++i) {
        const fc::RcInput rc = sticks_at(i, hover);
        sim::step(a, rc, flight_test::kDt);
        sim::step(b, link, rc, flight_test::kDt);
    }
    CHECK(a.quad.state().position_m.x == b.quad.state().position_m.x);
    CHECK(a.quad.state().position_m.y == b.quad.state().position_m.y);
    CHECK(a.quad.state().position_m.z == b.quad.state().position_m.z);
    CHECK(a.quad.state().attitude.w == b.quad.state().attitude.w);
    CHECK(a.controller.state().motors.m == b.controller.state().motors.m);
    CHECK(a.controller.state().arm_state == b.controller.state().arm_state);
}
