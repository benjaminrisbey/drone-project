#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>

#include "acro_step.hpp"
#include "flight_helpers.hpp"
#include "late_link.hpp"
#include <sim/motor.hpp>
#include <sim/quad.hpp>
#include <sim/radio.hpp>
#include <sim/simulation.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <system_error>
#include <vector>

using Catch::Matchers::WithinAbs;

// Acro mode, flown in the whole simulation.

using flight_test::about_axis;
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

// A second of hovering in acro with the sticks centred: how far each axis's true rate wanders and
// how busy its demand is (both rms; x roll, y pitch, z yaw).
struct Hover {
    fc::Vec3 rate_dps{};
    fc::Vec3 demand{};
};

// Flies `params` to a hover with the commands late_ms milliseconds late, and measures a second
// of it.
Hover hover_late(const sim::QuadParams& params, int late_ms) {
    flight_test::LateFlight flight(params, late_ms);
    const fc::RcInput rc = flight.take_off();
    std::array<double, 3> rate_squares{};
    std::array<double, 3> demand_squares{};
    const int steps = flight_test::steps_in(1.0F);
    for (int i = 0; i < steps; ++i) {
        flight.step(rc);
        const fc::Vec3 rate_dps = flight.s.quad.state().rate_rps * fc::kDegPerRad;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto rate = static_cast<double>(about_axis(rate_dps, static_cast<int>(axis)));
            const auto demand = static_cast<double>(flight.s.controller.state().pid[axis].output);
            rate_squares[axis] += rate * rate;
            demand_squares[axis] += demand * demand;
        }
    }
    const auto rms = [steps](const std::array<double, 3>& squares) {
        return fc::Vec3{.x = static_cast<float>(std::sqrt(squares[0] / steps)),
                        .y = static_cast<float>(std::sqrt(squares[1] / steps)),
                        .z = static_cast<float>(std::sqrt(squares[2] / steps))};
    };
    return {.rate_dps = rms(rate_squares), .demand = rms(demand_squares)};
}

// Flies `params` to a hover with the commands late_ms late, opens the throttle to `throttle`,
// and measures the roll and pitch rates (rms, in x and y) from 0.1 s to 0.5 s after: before the
// climb's own wind takes the props' thrust, and the loop's gain with it, back down.
fc::Vec3 climb_late(const sim::QuadParams& params, int late_ms, float throttle) {
    flight_test::LateFlight flight(params, late_ms);
    fc::RcInput rc = flight.take_off(fc::Mode::Acro, 500.0F);
    rc.throttle = throttle;
    flight.run(rc, 0.1F);
    double roll_squares = 0.0;
    double pitch_squares = 0.0;
    const int steps = flight_test::steps_in(0.4F);
    for (int i = 0; i < steps; ++i) {
        flight.step(rc);
        const fc::Vec3 rate_dps = flight.s.quad.state().rate_rps * fc::kDegPerRad;
        roll_squares += static_cast<double>(rate_dps.x * rate_dps.x);
        pitch_squares += static_cast<double>(rate_dps.y * rate_dps.y);
    }
    return {.x = static_cast<float>(std::sqrt(roll_squares / steps)),
            .y = static_cast<float>(std::sqrt(pitch_squares / steps)),
            .z = 0.0F};
}

// flight_test::step_response, with the commands late_ms late.
StepResponse late_step_response(int axis, float target_dps, int late_ms) {
    flight_test::LateFlight flight(sim::QuadParams{}, late_ms);
    fc::RcInput rc = flight.take_off();
    const fc::RateConfig rates;
    if (axis == 0) {
        rc.roll = flight_test::stick_for_rate(target_dps, rates.center_dps.x, rates.max_rate_dps.x,
                                              rates.expo.x);
    } else if (axis == 1) {
        // Pulling back asks for nose up, + pitch rate.
        rc.pitch = -flight_test::stick_for_rate(target_dps, rates.center_dps.y,
                                                rates.max_rate_dps.y, rates.expo.y);
    } else {
        rc.yaw = flight_test::stick_for_rate(target_dps, rates.center_dps.z, rates.max_rate_dps.z,
                                             rates.expo.z);
    }
    const float sign = target_dps > 0.0F ? 1.0F : -1.0F;
    const float size = std::fabs(target_dps);
    float peak = 0.0F;
    int last_outside = -1;
    const int steps = flight_test::steps_in(0.5F);
    for (int i = 0; i < steps; ++i) {
        flight.step(rc);
        const float r = sign * about_axis(flight.s.quad.state().rate_rps * fc::kDegPerRad, axis);
        peak = std::max(peak, r);
        if (std::fabs(r - size) > 0.05F * size) {
            last_outside = i;
        }
    }
    return {.overshoot = (peak - size) / size,
            .settle_s = static_cast<float>(last_outside + 1) * flight_test::kDt,
            .end = flight.s.quad.state()};
}

} // namespace

TEST_CASE("acro: a 200 dps rate step overshoots at most 15 % and settles within 250 ms, yaw "
          "within 150 ms",
          "[acro]") {
    const int axis = GENERATE(0, 1, 2);
    const float target_dps = GENERATE(200.0F, -200.0F);
    const StepResponse r = step_response(axis, target_dps);
    INFO("axis " << axis << ", step " << target_dps << " dps: overshoot " << r.overshoot * 100.0F
                 << " %, settled after " << r.settle_s * 1000.0F << " ms");
    CHECK(r.overshoot <= 0.15F);
    // Roll and pitch are tuned for room against delay and throttle before speed: the first gains
    // settled in 30 ms here and oscillated on a real quad's delay. Yaw gets three quarters of the
    // way in 20 ms, on the rotors' inertia, then waits for the I term and the props' weak drag to
    // finish.
    CHECK(r.settle_s <= (axis == 2 ? 0.150F : 0.250F));
}

TEST_CASE("acro: yaw holds steady in a hover when the commands reach the rotors late", "[acro]") {
    // What the first yaw gains failed, tuned as they were on a simulator with no rotor inertia
    // and no delay: a D term and three times the P. Late by 2 ms, yaw then swung at 20 dps with
    // the demand over half the motors' whole range (and on the bench with no propellers, the
    // motors ran away as soon as the quad was armed).
    SECTION("our quad, 3 ms late") {
        const Hover hover = hover_late(sim::QuadParams{}, 3);
        INFO("yaw rate " << hover.rate_dps.z << " dps rms, demand " << hover.demand.z << " rms");
        CHECK(hover.rate_dps.z < 2.0F);
        CHECK(hover.demand.z < 0.02F);
    }
    SECTION("rotors with twice the inertia, twice as quick, 4 ms late") {
        // Our numbers for the rotors are sums on paper, so yaw has to hold well past them.
        sim::QuadParams p;
        p.rotor_inertia_kgm2 *= 2.0F;
        p.motor_tau_s /= 2.0F;
        const Hover hover = hover_late(p, 4);
        INFO("yaw rate " << hover.rate_dps.z << " dps rms, demand " << hover.demand.z << " rms");
        CHECK(hover.rate_dps.z < 4.0F);
        CHECK(hover.demand.z < 0.02F);
    }
}

TEST_CASE("acro: roll and pitch hold steady in a hover when the commands reach the rotors late",
          "[acro]") {
    // What the first roll and pitch gains failed: three and a half times the P and nearly four
    // times the D of Betaflight's defaults, tuned on a simulator with no delay. On the quick
    // quad, 1 ms late was enough to set them oscillating.
    SECTION("our quad, 4 ms late") {
        const Hover hover = hover_late(sim::QuadParams{}, 4);
        INFO("rates " << hover.rate_dps.x << " and " << hover.rate_dps.y << " dps rms, demands "
                      << hover.demand.x << " and " << hover.demand.y << " rms");
        CHECK(hover.rate_dps.x < 1.0F);
        CHECK(hover.rate_dps.y < 1.0F);
        CHECK(hover.demand.x < 0.01F);
        CHECK(hover.demand.y < 0.01F);
    }
    SECTION("motors twice as quick and a frame twice as easy to turn, 4 ms late") {
        const Hover hover = hover_late(flight_test::quick_quad(), 4);
        INFO("rates " << hover.rate_dps.x << " and " << hover.rate_dps.y << " dps rms, demands "
                      << hover.demand.x << " and " << hover.demand.y << " rms");
        CHECK(hover.rate_dps.x < 2.0F);
        CHECK(hover.rate_dps.y < 2.0F);
        CHECK(hover.demand.x < 0.01F);
        CHECK(hover.demand.y < 0.01F);
    }
}

TEST_CASE("acro: roll and pitch hold steady with the throttle open and the commands late",
          "[acro]") {
    // Thrust goes as rotor speed squared, so a roll or pitch demand turns the quad harder the
    // faster the rotors are already going: 3.2 times harder at full throttle than in our hover.
    // Gains with room to spare in a hover can oscillate in a climb.
    SECTION("our quad, full throttle, 3 ms late") {
        const fc::Vec3 rate_dps = climb_late(sim::QuadParams{}, 3, 1.0F);
        INFO("rates " << rate_dps.x << " and " << rate_dps.y << " dps rms");
        CHECK(rate_dps.x < 5.0F);
        CHECK(rate_dps.y < 5.0F);
    }
    SECTION("motors twice as quick and a frame twice as easy to turn, 60 % throttle, 2 ms late") {
        // As far as these gains hold on that quad: at full throttle it oscillates. Past here the
        // gains have to come down as the throttle goes up, which the controller doesn't do yet.
        const fc::Vec3 rate_dps = climb_late(flight_test::quick_quad(), 2, 0.6F);
        INFO("rates " << rate_dps.x << " and " << rate_dps.y << " dps rms");
        CHECK(rate_dps.x < 5.0F);
        CHECK(rate_dps.y < 5.0F);
    }
}

TEST_CASE("acro: a 200 dps roll or pitch step still settles with the commands 4 ms late",
          "[acro]") {
    const int axis = GENERATE(0, 1);
    const float target_dps = GENERATE(200.0F, -200.0F);
    const StepResponse r = late_step_response(axis, target_dps, 4);
    INFO("axis " << axis << ", step " << target_dps << " dps: overshoot " << r.overshoot * 100.0F
                 << " %, settled after " << r.settle_s * 1000.0F << " ms");
    CHECK(r.overshoot <= 0.25F);
    CHECK(r.settle_s <= 0.300F);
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
    // Betaflight's default rates: half stick 185 deg/s, a quarter 55 (forward: nose down).
    CHECK_THAT(s.controller.state().rate_setpoint_dps.x, WithinAbs(185.0, 1e-3));
    CHECK_THAT(s.controller.state().rate_setpoint_dps.y, WithinAbs(-55.0, 1e-3));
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
    const int steps = flight_test::steps_in(2.0F);
    for (int i = 0; i < steps; ++i) {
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
    // From the radio's axis to the setpoint, as on the quad: the stick as it is, through
    // Betaflight's default rates, 70 x + 600 x |x|. A quarter stick asks for only 55 dps.
    const fc::RateConfig rates;
    const auto roll_dps = [&rates](float axis) {
        const fc::RcInput rc = sim::rc_input_from_axes(axis, 0.0F, 0.0F, -1.0F, -1.0F, 0.0F);
        return static_cast<double>(fc::rate_setpoint_dps(rc, rates).x);
    };
    CHECK_THAT(roll_dps(1.0F), WithinAbs(670.0, 1e-3));
    CHECK_THAT(roll_dps(-1.0F), WithinAbs(-670.0, 1e-3));
    CHECK_THAT(roll_dps(0.25F), WithinAbs(55.0, 1e-3));
    CHECK_THAT(roll_dps(0.01F), WithinAbs(0.76, 1e-4)); // no deadband: it answers at once
}
