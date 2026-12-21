#pragma once

// The acro step response flown in the whole simulation, and the numbers it gives.
// test_acro_loop.cpp checks the response. The Unreal project's automation test (AcroStepTest.cpp)
// flies the same case with Unreal's own build of sim_core and flight_core, and checks that its
// numbers match the ones from CMake's build. So this is all in a header, and uses nothing but the
// two libraries and the standard library.

#include "flight_helpers.hpp"
#include <sim/simulation.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/rate_controller.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace flight_test {

struct StepResponse {
    float overshoot{};    // fraction of the step
    float settle_s{};     // the last time the rate was more than 5 % off
    sim::QuadState end{}; // the quad when the half second is up
};

// The part of `v` about body axis `axis`: 0 is x, 1 is y, anything else z.
inline float about_axis(const fc::Vec3& v, int axis) {
    if (axis == 0) {
        return v.x;
    }
    return axis == 1 ? v.y : v.z;
}

// The sticks, with the one for body axis `axis` (0 roll, 1 pitch, 2 yaw) where it asks for
// `target_dps` at the default rates.
inline fc::RcInput with_stick_for(fc::RcInput rc, int axis, float target_dps) {
    const fc::RateConfig rates;
    if (axis == 0) {
        rc.roll =
            stick_for_rate(target_dps, rates.center_dps.x, rates.max_rate_dps.x, rates.expo.x);
    } else if (axis == 1) {
        // Pulling back asks for nose up, + pitch rate.
        rc.pitch =
            -stick_for_rate(target_dps, rates.center_dps.y, rates.max_rate_dps.y, rates.expo.y);
    } else {
        rc.yaw = stick_for_rate(target_dps, rates.center_dps.z, rates.max_rate_dps.z, rates.expo.z);
    }
    return rc;
}

// How long the pilot's thumb takes over a quick flick of a stick. No stick jumps: the rate
// loop's feedforward acts on how fast the sticks move, and a jump is a speed no thumb has.
inline constexpr float kFlickS = 0.040F;

// The sticks `t` seconds into a flick from `from` to `to`: on their way in a straight line for
// kFlickS, then there.
inline fc::RcInput flicking(const fc::RcInput& from, const fc::RcInput& to, float t) {
    const float share = std::clamp(t / kFlickS, 0.0F, 1.0F);
    fc::RcInput rc = to;
    rc.roll = std::lerp(from.roll, to.roll, share);
    rc.pitch = std::lerp(from.pitch, to.pitch, share);
    rc.yaw = std::lerp(from.yaw, to.yaw, share);
    rc.throttle = std::lerp(from.throttle, to.throttle, share);
    return rc;
}

// Flicks the stick to where it asks for `target_dps` about body axis `axis` (0 roll, 1 pitch,
// 2 yaw) in acro, and measures how the quad's true body rate responds over the half second from
// when the stick sets off.
inline StepResponse step_response(int axis, float target_dps) {
    sim::SimState s;
    const fc::RcInput hover = take_off(s);
    const fc::RcInput rc = with_stick_for(hover, axis, target_dps);
    const float sign = target_dps > 0.0F ? 1.0F : -1.0F;
    const float size = std::fabs(target_dps);
    float peak = 0.0F;
    int last_outside = -1;
    const int steps = steps_in(0.5F);
    for (int i = 0; i < steps; ++i) {
        sim::step(s, flicking(hover, rc, static_cast<float>(i) * kDt), kDt);
        const fc::Vec3 rate_dps = s.quad.state().rate_rps * fc::kDegPerRad;
        const float r = sign * about_axis(rate_dps, axis);
        peak = std::max(peak, r);
        if (std::fabs(r - size) > 0.05F * size) {
            last_outside = i;
        }
    }
    return {.overshoot = (peak - size) / size,
            .settle_s = static_cast<float>(last_outside + 1) * kDt,
            .end = s.quad.state()};
}

// A number two builds of the same code must agree on, and how far apart they may be. Compilers
// may round the last bit differently (in their maths libraries, or in what they work out while
// compiling), and the closed loop carries such a difference on, but no further than the sensor
// noise it already flies through: far less than these tolerances.
struct Number {
    std::string name;
    double value{};
    double tolerance{};
};

// The six step responses' numbers (each axis, each way): the overshoot and settling time the test
// checks, and the quad's state at the end, which every step before it shaped.
inline std::vector<Number> acro_step_numbers() {
    constexpr std::array<const char*, 3> kAxes{"roll", "pitch", "yaw"};
    std::vector<Number> numbers;
    for (std::size_t axis = 0; axis < kAxes.size(); ++axis) {
        for (const float target_dps : {200.0F, -200.0F}) {
            const StepResponse r = step_response(static_cast<int>(axis), target_dps);
            const std::string prefix =
                std::string(kAxes[axis]) + (target_dps > 0.0F ? "+200." : "-200.");
            const auto add = [&](const char* name, float value, double tolerance) {
                numbers.push_back({.name = prefix + name,
                                   .value = static_cast<double>(value),
                                   .tolerance = tolerance});
            };
            add("overshoot", r.overshoot, 0.005); // half a percent of the step
            add("settle_s", r.settle_s, 0.0015);  // one step of the simulation either way
            const fc::Vec3 rate_dps = r.end.rate_rps * fc::kDegPerRad;
            add("rate_x_dps", rate_dps.x, 0.5);
            add("rate_y_dps", rate_dps.y, 0.5);
            add("rate_z_dps", rate_dps.z, 0.5);
            // As a quaternion, not angles: pitched up 100 degrees, the quad's roll and yaw angles
            // are near 180, where a hair's difference wraps to -180. 0.001 is about 0.1 degrees.
            add("attitude_w", r.end.attitude.w, 0.001);
            add("attitude_x", r.end.attitude.x, 0.001);
            add("attitude_y", r.end.attitude.y, 0.001);
            add("attitude_z", r.end.attitude.z, 0.001);
            add("velocity_x_mps", r.end.velocity_mps.x, 0.01);
            add("velocity_y_mps", r.end.velocity_mps.y, 0.01);
            add("velocity_z_mps", r.end.velocity_mps.z, 0.01);
            add("position_x_m", r.end.position_m.x, 0.01);
            add("position_y_m", r.end.position_m.y, 0.01);
            add("position_z_m", r.end.position_m.z, 0.01);
        }
    }
    return numbers;
}

} // namespace flight_test
