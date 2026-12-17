#include "sim/motor.hpp"

#include <fc/quad_layout.hpp>
#include <fc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>

namespace sim {

void Motor::update(float command, float tau_s, float dt) noexcept {
    const float target = std::clamp(command, 0.0F, 1.0F);
    // The exact step of a first-order lag over dt, so 63 % after one time constant holds exactly.
    const float alpha = tau_s > 0.0F ? 1.0F - std::exp(-dt / tau_s) : 1.0F;
    speed_ += (target - speed_) * alpha;
}

float Motor::speed() const noexcept {
    return speed_;
}

float Motor::thrust_n(float max_thrust_n) const noexcept {
    return max_thrust_n * speed_ * speed_;
}

void Motor::stop() noexcept {
    speed_ = 0.0F;
}

float steady_thrust_n(float command, float max_thrust_n) noexcept {
    const float c = std::clamp(command, 0.0F, 1.0F);
    return max_thrust_n * c * c;
}

float hover_command(const QuadParams& p) noexcept {
    return std::sqrt(hover_thrust_n(p) / p.max_thrust_n);
}

float prop_thrust_n(float speed, float inflow_mps, const QuadParams& p) noexcept {
    if (p.prop_zero_thrust_speed_mps <= 0.0F) {
        return p.max_thrust_n * speed * speed;
    }
    const float u = std::max(inflow_mps, -kVortexRingSinkMps);
    return std::max(p.max_thrust_n * speed * (speed - (u / p.prop_zero_thrust_speed_mps)), 0.0F);
}

Quad::Quad(const QuadParams& params) noexcept : params_(params) {}

std::optional<HardHit> Quad::step(const fc::MotorOutputs& commands, float dt,
                                  const Ground& ground) noexcept {
    // A clockwise rotor gaining speed turns the body anticlockwise, -z (see motor.hpp).
    const float full_speed_radps =
        params_.full_rotor_speed_rpm * (2.0F * std::numbers::pi_v<float> / 60.0F);
    float reaction_nm = 0.0F;
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const float before = motors_[i].speed();
        motors_[i].update(commands.m[i], params_.motor_tau_s, dt);
        if (dt > 0.0F) {
            const float gain_radps2 = full_speed_radps * (motors_[i].speed() - before) / dt;
            reaction_nm -= fc::kQuadX[i].spin * params_.rotor_inertia_kgm2 * gain_radps2;
        }
    }
    return step_body(state_, params_, thrusts_n(), dt, ground, reaction_nm);
}

void Quad::reset(const QuadState& start) noexcept {
    state_ = start;
    for (Motor& m : motors_) {
        m.stop();
    }
}

const QuadState& Quad::state() const noexcept {
    return state_;
}

QuadState& Quad::state() noexcept {
    return state_;
}

const QuadParams& Quad::params() const noexcept {
    return params_;
}

const std::array<Motor, 4>& Quad::motors() const noexcept {
    return motors_;
}

std::array<float, 4> Quad::thrusts_n() const noexcept {
    // Air flows into the props from above as the quad climbs along its own thrust axis, body -z.
    const float inflow_mps = -fc::rotate_inverse(state_.attitude, state_.velocity_mps).z;
    std::array<float, 4> thrust{};
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        thrust[i] = prop_thrust_n(motors_[i].speed(), inflow_mps, params_);
    }
    return thrust;
}

} // namespace sim
