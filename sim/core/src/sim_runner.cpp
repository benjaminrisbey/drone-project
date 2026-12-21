#include "sim/sim_runner.hpp"

#include <cstddef>
#include <optional>

namespace sim {

SimSnapshot SimRunner::advance(float frame_time_s, const fc::RcInput& rc,
                               const SimCommands& commands) {
    if (commands.toggle_pause) {
        clock_.toggle_pause();
    }
    if (commands.reset) {
        reset();
    }
    // The sticks were read once for this frame: one reading of the radio's, counted.
    sticks_ = rc;
    sticks_.frame = ++frames_;
    state_.radio_hz = 0.0F; // the count above is the one the controller goes by

    SimEvents events;
    const int steps = clock_.advance(frame_time_s);
    for (int i = 0; i < steps; ++i) {
        events.hard_hit = harder(events.hard_hit, step(state_, link_, sticks_, kStepDt));
    }
    if (bounds_ && !within(*bounds_, state_.quad.state().position_m)) {
        reset();
        events.left_map = true;
    }

    SimSnapshot s = snapshot();
    s.steps = steps;
    s.events = events;
    return s;
}

SimSnapshot SimRunner::snapshot() const {
    SimSnapshot s;
    s.quad = state_.quad.state();
    for (std::size_t i = 0; i < s.rotor_speeds.size(); ++i) {
        s.rotor_speeds[i] = state_.quad.motors()[i].speed();
    }
    s.thrusts_n = state_.quad.thrusts_n();
    s.imu = state_.imu_sample;
    s.sticks = sticks_;
    s.controller = link_.state();
    s.time_us = state_.time_us;
    s.total_steps = clock_.total_steps();
    s.paused = clock_.paused();
    s.noise_on = state_.imu.noise_enabled();
    return s;
}

void SimRunner::set_surfaces(const Surfaces* surfaces) noexcept {
    state_.surfaces = surfaces;
}

void SimRunner::set_ground_z(float z_m) noexcept {
    state_.ground_z_m = z_m;
}

void SimRunner::set_bounds(std::optional<Bounds> bounds) noexcept {
    bounds_ = bounds;
}

void SimRunner::set_noise_enabled(bool on) noexcept {
    state_.imu.set_noise_enabled(on);
}

const fc::Config& SimRunner::config() const {
    return link_.config();
}

void SimRunner::set_config(const fc::Config& cfg) {
    link_.set_config(cfg);
}

const QuadParams& SimRunner::quad_params() const noexcept {
    return state_.quad.params();
}

void SimRunner::reset() {
    const fc::Config tuned = link_.config();
    const bool noise = state_.imu.noise_enabled();
    const Surfaces* surfaces = state_.surfaces;
    const float ground_z = state_.ground_z_m;
    clock_.reset();
    state_ = SimState{}; // the controller too: link_ flies the fresh one
    link_.set_config(tuned);
    state_.imu.set_noise_enabled(noise);
    state_.surfaces = surfaces;
    state_.ground_z_m = ground_z;
}

} // namespace sim
