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
// climb's own wind takes the props' thrust, and the loop's gain with it, back down. `tpa_rate`
// is how much of D comes off with the throttle (fc::RateConfig::tpa_rate).
fc::Vec3 climb_late(const sim::QuadParams& params, int late_ms, float throttle,
                    float tpa_rate = fc::RateConfig{}.tpa_rate) {
    flight_test::LateFlight flight(params, late_ms);
    fc::Config cfg = flight.s.controller.config();
    cfg.rates.tpa_rate = tpa_rate;
    flight.s.controller.set_config(cfg);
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
    const fc::RcInput hover = flight.take_off();
    const fc::RcInput rc = flight_test::with_stick_for(hover, axis, target_dps);
    const float sign = target_dps > 0.0F ? 1.0F : -1.0F;
    const float size = std::fabs(target_dps);
    float peak = 0.0F;
    int last_outside = -1;
    const int steps = flight_test::steps_in(0.5F);
    for (int i = 0; i < steps; ++i) {
        flight.step(flight_test::flicking(hover, rc, static_cast<float>(i) * flight_test::kDt));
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

TEST_CASE("acro: a stick flicked to 200 dps overshoots at most 20 % and settles within 250 ms, "
          "yaw 15 % and 500 ms",
          "[acro]") {
    // Betaflight's default gains, with half its feedforward: roll and pitch overshoot 16 % and
    // are within 5 % from 175 ms after the stick set off (40 ms of that is the stick's own
    // journey). With the whole of Betaflight's feedforward they overshoot 23 %; with none, 16 %.
    // Yaw has half the P our first yaw gains had and overshoots 10 %, then takes its I term and
    // the props' weak drag 430 ms to finish.
    const int axis = GENERATE(0, 1, 2);
    const float target_dps = GENERATE(200.0F, -200.0F);
    const StepResponse r = step_response(axis, target_dps);
    INFO("axis " << axis << ", step " << target_dps << " dps: overshoot " << r.overshoot * 100.0F
                 << " %, settled after " << r.settle_s * 1000.0F << " ms");
    CHECK(r.overshoot <= (axis == 2 ? 0.15F : 0.20F));
    CHECK(r.settle_s <= (axis == 2 ? 0.500F : 0.250F));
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
        const fc::Vec3 rate_dps = climb_late(flight_test::quick_quad(), 2, 0.6F);
        INFO("rates " << rate_dps.x << " and " << rate_dps.y << " dps rms");
        CHECK(rate_dps.x < 5.0F);
        CHECK(rate_dps.y < 5.0F);
    }
    SECTION("the same at 80 % throttle: held by D coming down with the throttle, and not without") {
        // Throttle PID attenuation, as Betaflight's: D is 55 % of itself here. With all of it
        // the quick quad's roll and pitch oscillate at 30 and 50 dps; with it down, 6 and 7.
        // As far as it goes: at full throttle that quad oscillates either way. And on our own
        // quad it costs some damping: 4 dps of wobble at full throttle with the commands 3 ms
        // late (the first section here), where all of D leaves 2.
        const fc::Vec3 with = climb_late(flight_test::quick_quad(), 2, 0.8F);
        const fc::Vec3 without = climb_late(flight_test::quick_quad(), 2, 0.8F, 0.0F);
        INFO("rates " << with.x << " and " << with.y << " dps rms; with all of D, " << without.x
                      << " and " << without.y);
        CHECK(with.x < 10.0F);
        CHECK(with.y < 10.0F);
        CHECK(without.x > 2.0F * with.x);
        CHECK(without.y > 2.0F * with.y);
    }
}

namespace {

struct Followed {
    float overshoot{}; // roll's peak past 200 dps, as a share of it
    float error_dps{}; // roll's distance from what the stick asked, rms over the first 0.25 s
    float end_dps{};   // roll's rate half a second on
};

// Roll's answer to the stick moved, over `move_s`, to where it asks for 200 dps, in the whole
// simulation with the rate loop's settings changed by `change` first.
Followed follow_roll(float move_s, void (*change)(fc::RateConfig&)) {
    constexpr float kTargetDps = 200.0F;
    sim::SimState s;
    fc::Config cfg = s.controller.config();
    change(cfg.rates);
    s.controller.set_config(cfg);
    const fc::RcInput hover = take_off(s);
    const fc::RcInput moved = flight_test::with_stick_for(hover, 0, kTargetDps);
    const fc::RateConfig rates;
    Followed out;
    float peak = 0.0F;
    double squares = 0.0;
    const int steps = flight_test::steps_in(0.5F);
    const int error_steps = flight_test::steps_in(0.25F);
    for (int i = 0; i < steps; ++i) {
        const float share =
            std::clamp(static_cast<float>(i) * flight_test::kDt / move_s, 0.0F, 1.0F);
        fc::RcInput rc = moved;
        rc.roll = moved.roll * share;
        sim::step(s, rc, flight_test::kDt);
        const float rate_dps = fc::rad_to_deg(s.quad.state().rate_rps.x);
        peak = std::max(peak, rate_dps);
        if (i < error_steps) {
            const float asked = fc::actual_rate_dps(rc.roll, rates.center_dps.x,
                                                    rates.max_rate_dps.x, rates.expo.x);
            squares += static_cast<double>((asked - rate_dps) * (asked - rate_dps));
        }
        out.end_dps = rate_dps;
    }
    out.overshoot = (peak - kTargetDps) / kTargetDps;
    out.error_dps = static_cast<float>(std::sqrt(squares / error_steps));
    return out;
}

void no_feedforward(fc::RateConfig& rates) {
    rates.roll.kf = 0.0F;
    rates.pitch.kf = 0.0F;
    rates.yaw.kf = 0.0F;
}

} // namespace

TEST_CASE("acro: with feedforward the quad follows a moving stick more closely", "[acro]") {
    // The stick moved to 200 dps over a tenth of a second. Without feedforward the rate loop
    // can only answer the error once the quad is behind; with it, the motors are pushed as the
    // stick moves. Half of Betaflight's, our default, takes a sixth off how far behind the
    // quad is (31 dps rms against 36); the whole of it a quarter (26).
    const Followed without = follow_roll(0.1F, no_feedforward);
    const Followed with = follow_roll(0.1F, [](fc::RateConfig&) {});
    INFO("behind the stick by " << with.error_dps << " dps rms with feedforward, "
                                << without.error_dps << " without; overshoot " << with.overshoot
                                << " and " << without.overshoot);
    CHECK(with.error_dps < 0.9F * without.error_dps);
    // And for no more overshoot than there was.
    CHECK(with.overshoot < without.overshoot + 0.02F);
}

TEST_CASE("acro: Betaflight's whole feedforward alone takes roll all the way to the rate asked",
          "[acro]") {
    // No P, I or D: nothing looks at the gyro. The push the moving stick gives is, on this
    // quad, almost exactly what it takes to reach 200 dps, and nothing slows a roll in still
    // air. That is how its number was chosen for 5-inch quads, and it says our units for it are
    // right; it is also why the whole of it, beside PIDs that push too, overshoots.
    const Followed alone = follow_roll(0.1F, [](fc::RateConfig& rates) {
        rates.roll = {.kf = 0.0000165F, .i_limit = 0.4F, .output_limit = 0.5F};
    });
    INFO("roll ends at " << alone.end_dps << " dps");
    CHECK_THAT(alone.end_dps, WithinAbs(200.0, 20.0));
}

TEST_CASE("acro: without I-term relax a flick overshoots twice as far", "[acro]") {
    // Betaflight's I gain is strong: left to take in the whole error of a quick move, which is
    // only the quad not having got there yet, it carries the quad on past. No feedforward
    // here, so that the I term's part shows alone: 16 % over with relax, 40 % without.
    const Followed relaxed = follow_roll(flight_test::kFlickS, no_feedforward);
    const Followed unrelaxed = follow_roll(flight_test::kFlickS, [](fc::RateConfig& rates) {
        no_feedforward(rates);
        rates.iterm_relax_cutoff_hz = 0.0F;
    });
    INFO("overshoot " << relaxed.overshoot << " with relax, " << unrelaxed.overshoot << " without");
    CHECK(relaxed.overshoot < 0.20F);
    CHECK(unrelaxed.overshoot > 2.0F * relaxed.overshoot);
}

TEST_CASE("acro: a roll or pitch stick flicked to 200 dps still settles with the commands 4 ms "
          "late",
          "[acro]") {
    // 26 % over, and within 5 % after 186 ms. (36 % with the whole of Betaflight's feedforward.)
    const int axis = GENERATE(0, 1);
    const float target_dps = GENERATE(200.0F, -200.0F);
    const StepResponse r = late_step_response(axis, target_dps, 4);
    INFO("axis " << axis << ", step " << target_dps << " dps: overshoot " << r.overshoot * 100.0F
                 << " %, settled after " << r.settle_s * 1000.0F << " ms");
    CHECK(r.overshoot <= 0.30F);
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
    run(s, rc, 0.1F); // the sticks' smoothing catches up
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
    run(s, rc, 0.1F); // the smoothed throttle comes down through the floor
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
