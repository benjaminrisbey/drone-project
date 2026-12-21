#include "sim/simulation.hpp"

#include "sim/surfaces.hpp"
#include "sim/world.hpp"

#include <cmath>
#include <optional>

namespace sim {

namespace {

// The props' mean speed, 0 .. 1. The IMU's vibration noise grows with it.
float vibration(const Quad& quad) {
    float sum = 0.0F;
    for (const Motor& m : quad.motors()) {
        sum += m.speed();
    }
    return sum / static_cast<float>(quad.motors().size());
}

// What the quad stands on this step: the flat ground, or a floor of the map's above it.
Ground ground_under(const SimState& state) {
    const Ground flat{.z_m = state.ground_z_m};
    if (state.surfaces == nullptr) {
        return flat;
    }
    const std::optional<Floor> floor =
        state.surfaces->floor_under(state.quad.state().position_m, kQuadRadiusM);
    if (floor && floor->z_m < state.ground_z_m) { // the higher: z points down
        return Ground{.z_m = floor->z_m, .normal = floor->normal, .floor = true};
    }
    return flat;
}

} // namespace

std::optional<HardHit> step(SimState& state, FcLink& link, const fc::RcInput& rc, float dt) {
    // The IMU's clock is 32-bit microseconds, wrapping after 71 minutes like a microcontroller's.
    const auto t_us = static_cast<std::uint32_t>(state.time_us);
    state.imu_sample = state.imu.sample(state.quad.state(), t_us, dt, vibration(state.quad));
    state.rc_sent = rc;
    if (state.radio_hz > 0.0F) {
        // The frames since the simulation began, and one, so that the first isn't 0.
        const double frames =
            static_cast<double>(state.time_us) * 1e-6 * static_cast<double>(state.radio_hz);
        state.rc_sent.frame = 1U + static_cast<std::uint32_t>(frames);
    }
    const fc::MotorOutputs motors = link.update(state.imu_sample, state.rc_sent, dt);

    std::optional<HardHit> hit = state.quad.step(motors, dt, ground_under(state));
    state.foliage.push_through(state.quad.state(), state.surfaces, dt);
    if (state.surfaces != nullptr) {
        hit = harder(hit, collide(state.quad.state(), state.quad.params(), *state.surfaces, dt));
    }
    state.time_us += static_cast<std::uint64_t>(std::lround(dt * 1e6F));
    return hit;
}

std::optional<HardHit> step(SimState& state, const fc::RcInput& rc, float dt) {
    InProcessLink link(state.controller);
    return step(state, link, rc, dt);
}

} // namespace sim
