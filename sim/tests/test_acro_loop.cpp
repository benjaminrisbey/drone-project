#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>

#include "acro_step.hpp"
#include "flight_helpers.hpp"
#include <sim/fc_link.hpp>
#include <sim/motor.hpp>
#include <sim/quad.hpp>
#include <sim/radio.hpp>
#include <sim/simulation.hpp>

#include <cmath>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <system_error>
#include <vector>

using Catch::Matchers::WithinAbs;

// Acro mode, flown in the whole simulation.

using flight_test::idle;
using flight_test::run;
using flight_test::step_response;
using flight_test::StepResponse;
using flight_test::take_off;

namespace {

float roll_deg(const sim::SimState& s) {
    return fc::rad_to_deg(fc::to_euler(s.quad.state().attitude).roll_rad);
}

// Saves the step responses' numbers for the Unreal project's automation test to compare with its
// own, in Catch2/acro_step.txt under DRONE_UNREAL_SAVED_DIR. Each line is a name and a value, exact
// to the last bit. Through a temporary file, so the Unreal test never reads half of one. Returns
// false if it couldn't.
bool save_for_unreal(const std::vector<flight_test::Number>& numbers) {
    const std::filesystem::path folder = std::filesystem::path(DRONE_UNREAL_SAVED_DIR) / "Catch2";
    const std::filesystem::path temporary = folder / "acro_step.txt.tmp";
    std::error_code error;
    std::filesystem::create_directories(folder, error);
    {
        std::ofstream out(temporary);
        out << "# Catch2's numbers for the acro step responses (sim/tests/test_acro_loop.cpp),\n"
               "# for the Unreal build's automation test to compare with its own.\n"
            << std::setprecision(std::numeric_limits<double>::max_digits10);
        for (const flight_test::Number& n : numbers) {
            out << n.name << ' ' << n.value << '\n';
        }
        out.close();
        if (!out) {
            return false;
        }
    }
    std::filesystem::rename(temporary, folder / "acro_step.txt", error);
    return !error;
}

// The simulation's own controller with its motor commands arriving some steps late. The
// simulator has no delay but the rotors' lag; a real quad's loops also wait a few milliseconds
// for the gyro's own filter and for the ESC.
class LateLink final : public sim::FcLink {
public:
    LateLink(fc::FlightController& controller, int late_steps)
        : controller_(controller), waiting_(static_cast<std::size_t>(late_steps)) {}

    fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) override {
        waiting_.push_back(controller_.update(imu, rc, dt));
        const fc::MotorOutputs out = waiting_.front();
        waiting_.pop_front();
        return out;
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
    std::deque<fc::MotorOutputs> waiting_; // the commands still on their way, oldest first
};

// A second of hovering in acro with the sticks centred: how far the true yaw rate wanders and how
// busy the yaw demand is (both rms).
struct YawInHover {
    double rate_dps{};
    double demand{};
};

// Flies `params` to a hover with the commands late_steps late, as flight_test::take_off does, and
// measures a second of it. roll_pitch_gain scales roll's and pitch's P and D.
YawInHover yaw_in_hover(const sim::QuadParams& params, int late_steps,
                        float roll_pitch_gain = 1.0F) {
    sim::SimState s;
    s.quad = sim::Quad(params);
    fc::Config cfg = s.controller.config();
    cfg.rates.roll.kp *= roll_pitch_gain;
    cfg.rates.roll.kd *= roll_pitch_gain;
    cfg.rates.pitch.kp *= roll_pitch_gain;
    cfg.rates.pitch.kd *= roll_pitch_gain;
    s.controller.set_config(cfg);
    LateLink link(s.controller, late_steps);
    const auto fly = [&](const fc::RcInput& rc, int steps) {
        for (int i = 0; i < steps; ++i) {
            sim::step(s, link, rc, flight_test::kDt);
        }
    };
    fc::RcInput rc = idle();
    fly(rc, 1500);
    rc.arm_switch = true;
    fly(rc, 10);
    s.quad.state().position_m.z = -20.0F;
    s.quad.state().on_ground = false;
    rc.throttle = sim::hover_command(params);
    fly(rc, 500);

    double rate_squares = 0.0;
    double demand_squares = 0.0;
    constexpr int kSteps = 1000;
    for (int i = 0; i < kSteps; ++i) {
        sim::step(s, link, rc, flight_test::kDt);
        const auto rate = static_cast<double>(fc::rad_to_deg(s.quad.state().rate_rps.z));
        const auto demand = static_cast<double>(s.controller.state().pid[2].output);
        rate_squares += rate * rate;
        demand_squares += demand * demand;
    }
    return {.rate_dps = std::sqrt(rate_squares / kSteps),
            .demand = std::sqrt(demand_squares / kSteps)};
}

} // namespace

TEST_CASE("acro: a 200 dps rate step overshoots at most 15 % and settles within 100 ms, yaw "
          "within 150 ms",
          "[acro]") {
    const int axis = GENERATE(0, 1, 2);
    const float target_dps = GENERATE(200.0F, -200.0F);
    const StepResponse r = step_response(axis, target_dps);
    INFO("axis " << axis << ", step " << target_dps << " dps: overshoot " << r.overshoot * 100.0F
                 << " %, settled after " << r.settle_s * 1000.0F << " ms");
    CHECK(r.overshoot <= 0.15F);
    // Yaw gets three quarters of the way in 20 ms, on the rotors' inertia, then waits for the I
    // term and the props' weak drag to finish.
    CHECK(r.settle_s <= (axis == 2 ? 0.150F : 0.100F));
}

TEST_CASE("acro: yaw holds steady in a hover when the commands reach the rotors late", "[acro]") {
    // What the first yaw gains failed, tuned as they were on a simulator with no rotor inertia
    // and no delay: a D term and three times the P. Late by 2 ms, yaw then swung at 20 dps with
    // the demand over half the motors' whole range (and on the bench with no propellers, the
    // motors ran away as soon as the quad was armed).
    SECTION("our quad, 3 ms late") {
        const YawInHover yaw = yaw_in_hover(sim::QuadParams{}, 3);
        INFO("yaw rate " << yaw.rate_dps << " dps rms, demand " << yaw.demand << " rms");
        CHECK(yaw.rate_dps < 2.0);
        CHECK(yaw.demand < 0.02);
    }
    SECTION("rotors with twice the inertia, twice as quick, 4 ms late") {
        // Our numbers for the rotors are sums on paper, so yaw has to hold well past them. Roll and
        // pitch are turned down for this: they'd need less gain themselves on motors that quick.
        sim::QuadParams p;
        p.rotor_inertia_kgm2 *= 2.0F;
        p.motor_tau_s /= 2.0F;
        const YawInHover yaw = yaw_in_hover(p, 4, 0.3F);
        INFO("yaw rate " << yaw.rate_dps << " dps rms, demand " << yaw.demand << " rms");
        CHECK(yaw.rate_dps < 4.0);
        CHECK(yaw.demand < 0.02);
    }
}

TEST_CASE("acro: the step responses fly exactly the same every time", "[acro]") {
    // What lets the Unreal build's test compare its numbers with these: nothing in them comes from
    // anywhere but the code (the IMU's noise is seeded), so a difference can only be the build's.
    const std::vector<flight_test::Number> first = flight_test::acro_step_numbers();
    const std::vector<flight_test::Number> second = flight_test::acro_step_numbers();
    REQUIRE(first.size() == second.size());
    for (std::size_t i = 0; i < first.size(); ++i) {
        CAPTURE(first[i].name);
        CHECK(std::isfinite(first[i].value));
        CHECK(first[i].value == second[i].value);
    }
}

TEST_CASE("acro: the step responses' numbers are saved for the Unreal build to compare with",
          "[acro][unreal]") {
    // Failing to save only matters to the Unreal test, which then says so.
    if (!save_for_unreal(flight_test::acro_step_numbers())) {
        WARN("couldn't save the numbers in " DRONE_UNREAL_SAVED_DIR "/Catch2");
    }
}

TEST_CASE("acro: the sticks turn the quad the way the pilot expects", "[acro]") {
    const int stick = GENERATE(0, 1, 2);
    CAPTURE(stick);
    sim::SimState s;
    fc::RcInput rc = take_off(s);
    if (stick == 0) {
        rc.roll = 0.3F; // right
    } else if (stick == 1) {
        rc.pitch = 0.3F; // forward
    } else {
        rc.yaw = 0.3F; // right
    }
    run(s, rc, 0.2F);
    const fc::Euler e = fc::to_euler(s.quad.state().attitude);
    if (stick == 0) {
        CHECK(e.roll_rad > fc::deg_to_rad(5.0F)); // right side down
    } else if (stick == 1) {
        CHECK(e.pitch_rad < fc::deg_to_rad(-5.0F)); // nose down
    } else {
        CHECK(e.yaw_rad > fc::deg_to_rad(5.0F)); // clockwise from above
    }
}

TEST_CASE("acro: with the sticks centred the quad holds the attitude it was left at", "[acro]") {
    // Acro doesn't level the quad: it only stops it rotating.
    sim::SimState s;
    fc::RcInput rc = take_off(s);
    rc.roll = 0.2F;
    run(s, rc, 0.3F);
    rc.roll = 0.0F;
    run(s, rc, 0.2F);
    const float left_at_deg = roll_deg(s);
    REQUIRE(std::fabs(left_at_deg) > 10.0F);
    run(s, rc, 1.0F);
    CHECK_THAT(roll_deg(s), WithinAbs(static_cast<double>(left_at_deg), 3.0));
}

TEST_CASE("acro: the view reports the setpoint the sticks ask for", "[acro]") {
    sim::SimState s;
    fc::RcInput rc = take_off(s);
    rc.roll = 0.5F;
    rc.pitch = 0.25F;
    sim::step(s, rc, flight_test::kDt);
    const fc::Vec3 max = fc::RateConfig{}.max_rate_dps;
    CHECK_THAT(s.controller.state().rate_setpoint_dps.x,
               WithinAbs(0.5 * static_cast<double>(max.x), 1e-3));
    CHECK_THAT(s.controller.state().rate_setpoint_dps.y,
               WithinAbs(-0.25 * static_cast<double>(max.y), 1e-3));
}

TEST_CASE("acro: ARM off stops the motors on the very next step and resets the loop", "[acro]") {
    sim::SimState s;
    fc::RcInput rc = take_off(s);
    rc.roll = 0.5F;
    run(s, rc, 0.3F);
    rc.arm_switch = false;
    sim::step(s, rc, flight_test::kDt);
    for (const float m : s.controller.state().motors.m) {
        CHECK(m == 0.0F);
    }
    for (const fc::PidTerms& t : s.controller.state().pid) {
        CHECK(t.i == 0.0F);
        CHECK(t.output == 0.0F);
    }
}

TEST_CASE("acro: with ARM off nothing spins, whatever the sticks", "[acro]") {
    sim::SimState s;
    fc::RcInput rc = idle();
    rc.throttle = 1.0F;
    rc.roll = 1.0F;
    rc.yaw = -1.0F;
    run(s, rc, 2.0F);
    for (const sim::Motor& m : s.quad.motors()) {
        CHECK(m.speed() == 0.0F);
    }
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("acro: armed on the ground, the motors only idle until the throttle is raised",
          "[acro]") {
    sim::SimState s;
    fc::RcInput rc = idle();
    run(s, rc, 1.5F);
    rc.arm_switch = true;
    // Full roll and yaw stick, the throttle down: nothing answers them, and nothing winds up.
    rc.roll = 1.0F;
    rc.yaw = 1.0F;
    for (int i = 0; i < 2000; ++i) {
        sim::step(s, rc, flight_test::kDt);
        for (const float m : s.controller.state().motors.m) {
            REQUIRE(m == fc::Config{}.motor_idle);
        }
    }
    CHECK_FALSE(s.controller.state().throttle_raised);
    CHECK(s.controller.state().pid[0].i == 0.0F);
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("acro: back on the ground at low throttle, the I terms hold still", "[acro]") {
    sim::SimState s;
    fc::RcInput rc = idle();
    run(s, rc, 1.5F);
    rc.arm_switch = true;
    run(s, rc, 0.01F);
    // The throttle raised for a moment, not enough to lift off: from here the loops correct.
    rc.throttle = 0.1F;
    run(s, rc, 0.05F);
    REQUIRE(s.controller.state().throttle_raised);
    rc.throttle = 0.02F;
    sim::step(s, rc, flight_test::kDt);
    const float held = s.controller.state().pid[0].i;
    // A small stick: the quad can't roll on the ground, so the rate error stays put (34 dps here),
    // and without the throttle floor (i_throttle_min) the I term would reach its limit in 1.5 s.
    // (A big stick would lift one side: the mixer's air mode spins up the motors that roll it.)
    rc.roll = 0.05F;
    run(s, rc, 2.0F);
    CHECK(s.controller.state().pid[0].i == held);
    CHECK(s.quad.state().on_ground);
}

TEST_CASE("acro: full stick asks for 670 dps, and the middle of the stick stays gentle", "[acro]") {
    // Through the radio's decoding, like the FPV simulators' default rates: the stick past its
    // 0.03 deadband, bent by expo 0.7, times the full-stick rate. A quarter stick is
    // (0.25 - 0.03) / 0.97 = 0.2268 past the deadband, 0.3 x 0.2268 + 0.7 x 0.2268^3 = 0.0762 after
    // the expo: only 51 dps.
    const fc::Vec3 max_dps = fc::RateConfig{}.max_rate_dps;
    const auto roll_dps = [&max_dps](float axis) {
        const fc::RcInput rc = sim::rc_input_from_axes(axis, 0.0F, 0.0F, -1.0F, -1.0F, -1.0F);
        return static_cast<double>(fc::rate_setpoint_dps(rc, max_dps).x);
    };
    CHECK_THAT(roll_dps(1.0F), WithinAbs(670.0, 1e-3));
    CHECK_THAT(roll_dps(-1.0F), WithinAbs(-670.0, 1e-3));
    const double past_deadband = (0.25 - 0.03) / 0.97;
    const double shaped =
        (0.3 * past_deadband) + (0.7 * past_deadband * past_deadband * past_deadband);
    CHECK_THAT(roll_dps(0.25F), WithinAbs(670.0 * shaped, 0.01));
}
