#include "sim/quad.hpp"

#include <fc/quad_layout.hpp>
#include <fc/vec3.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace sim {

namespace {

constexpr fc::Vec3 kGravity{.x = 0.0F, .y = 0.0F, .z = kStandardGravity}; // world: down is +z

// The air drag on the quad in body axes, for its velocity in body axes (see quad.hpp).
fc::Vec3 drag_body_n(const QuadParams& p, fc::Vec3 v_body, float total_thrust_n) noexcept {
    const float speed = fc::length(v_body);
    fc::Vec3 drag =
        fc::elementwise_product(p.drag_area_m2, v_body) * (-0.5F * kAirDensityKgpm3 * speed);
    const float rotor = p.rotor_drag_ns_per_m * std::sqrt(total_thrust_n / weight_n(p));
    drag.x -= rotor * v_body.x;
    drag.y -= rotor * v_body.y;
    return drag;
}

// Puts the quad at rest on the ground at ground_z_m: level, keeping its heading, with the
// ground's push (1 g up) on the accelerometer.
void rest_on_ground(QuadState& s, float ground_z_m) noexcept {
    s.position_m.z = ground_z_m;
    s.velocity_mps = {};
    s.rate_rps = {};
    s.attitude = fc::from_euler(
        {.roll_rad = 0.0F, .pitch_rad = 0.0F, .yaw_rad = fc::to_euler(s.attitude).yaw_rad});
    s.specific_force_mps2 = -kGravity;
    s.on_ground = true;
}

} // namespace

float weight_n(const QuadParams& p) noexcept {
    return p.mass_kg * kStandardGravity;
}

float hover_thrust_n(const QuadParams& p) noexcept {
    return weight_n(p) / 4.0F;
}

fc::Vec3 motor_position_m(const QuadParams& p, std::size_t motor) noexcept {
    const float offset = p.arm_length_m / std::numbers::sqrt2_v<float>; // 45 degrees off each axis
    const fc::MotorPlacement& m = fc::kQuadX[motor];
    return {.x = m.forward * offset, .y = m.right * offset, .z = 0.0F};
}

std::optional<HardHit> hard_hit(HardHit::What what, float speed_mps, float tilt_rad) noexcept {
    if (speed_mps > kHardHitSpeedMps || tilt_rad > kHardLandingTiltRad) {
        return HardHit{.what = what, .speed_mps = speed_mps, .tilt_rad = tilt_rad};
    }
    return std::nullopt;
}

float severity(const HardHit& hit) noexcept {
    return std::max(hit.speed_mps / kHardHitSpeedMps, hit.tilt_rad / kHardLandingTiltRad);
}

std::optional<HardHit> harder(const std::optional<HardHit>& a,
                              const std::optional<HardHit>& b) noexcept {
    if (!a || (b && severity(*b) > severity(*a))) {
        return b;
    }
    return a;
}

void move(QuadState& s, fc::Vec3 by_m) noexcept {
    // Compensated summation (Kahan's): what the sum was too coarse to take of this movement is
    // worked out and kept, and goes with the next one.
    const fc::Vec3 wanted_m = by_m + s.position_carry_m;
    const fc::Vec3 moved_to_m = s.position_m + wanted_m;
    s.position_carry_m = wanted_m - (moved_to_m - s.position_m);
    s.position_m = moved_to_m;
}

void bounce(QuadState& s, const QuadParams& p, fc::Vec3 normal, float lever_m, float dt) noexcept {
    const float into_mps = -fc::dot(s.velocity_mps, normal);
    if (into_mps <= 0.0F) {
        return;
    }
    // A hit, or only a touch: resting against the surface, or sliding along it.
    const bool hit = into_mps > kReboundMinMps;
    // The push along the way out, as the change of velocity it makes: the motion into the surface
    // stopped, and after a hit some sent back.
    const float push_mps = (1.0F + (hit ? kRestitution : 0.0F)) * into_mps;
    // Friction, against the slide along the surface.
    const fc::Vec3 slide_mps = s.velocity_mps + (normal * into_mps);
    const float slide = fc::length(slide_mps);
    fc::Vec3 change_mps = normal * push_mps;
    if (slide > 0.0F) {
        change_mps -= slide_mps * (std::min(kFriction * push_mps, slide) / slide);
    }
    s.velocity_mps += change_mps;

    // The turn after a hit: torque = r x F, about the centre, with r from the centre to where the
    // surface touches. Only friction turns the quad: the rest of the push points through its
    // centre.
    s.rate_rps *= std::exp(-dt / kTouchSpinDecayS);
    const fc::Vec3 lever_body = fc::rotate_inverse(s.attitude, normal * -lever_m);
    const fc::Vec3 push_body = fc::rotate_inverse(s.attitude, change_mps * p.mass_kg);
    const fc::Vec3 turn_rps =
        fc::elementwise_quotient(fc::cross(lever_body, push_body), p.inertia_kgm2);
    const float turn = fc::length(turn_rps);
    if (hit && turn > 0.0F) {
        const fc::Vec3 axis = turn_rps / turn;
        const float room_rps = std::max(kMaxHitSpinRps - fc::dot(s.rate_rps, axis), 0.0F);
        s.rate_rps += axis * std::min(turn, room_rps);
    }

    if (dt > 0.0F) {
        s.specific_force_mps2 += fc::rotate_inverse(s.attitude, change_mps / dt);
    }
}

std::optional<HardHit> step_body(QuadState& s, const QuadParams& p,
                                 const std::array<float, 4>& thrust_n, float dt,
                                 const Ground& ground, float yaw_torque_nm) noexcept {
    // Forces and torques in the body frame.
    float total_thrust_n = 0.0F;
    fc::Vec3 torque_nm{.x = 0.0F, .y = 0.0F, .z = yaw_torque_nm};
    for (std::size_t i = 0; i < thrust_n.size(); ++i) {
        const float t = std::max(thrust_n[i], 0.0F);
        total_thrust_n += t;
        // Each thrust pushes along body -z at its motor: torque = r x F.
        torque_nm += fc::cross(motor_position_m(p, i), {.x = 0.0F, .y = 0.0F, .z = -t});
        // A prop turning clockwise (seen from above) drags the body the other way: -z.
        torque_nm.z -= fc::kQuadX[i].spin * p.yaw_torque_per_thrust_m * t;
    }

    // Translation, in the world frame. Drag comes from the velocity before the step.
    const fc::Vec3 thrust_world =
        fc::rotate(s.attitude, {.x = 0.0F, .y = 0.0F, .z = -total_thrust_n});
    const fc::Vec3 v_body = fc::rotate_inverse(s.attitude, s.velocity_mps);
    const fc::Vec3 drag_world = fc::rotate(s.attitude, drag_body_n(p, v_body, total_thrust_n));
    const fc::Vec3 specific_force_world = (thrust_world + drag_world) / p.mass_kg;
    s.velocity_mps += (specific_force_world + kGravity) * dt;
    move(s, s.velocity_mps * dt);

    // Rotation, in the body frame: J dw/dt = tau - w x J w.
    const fc::Vec3 angular_momentum = fc::elementwise_product(p.inertia_kgm2, s.rate_rps);
    const fc::Vec3 net_torque = torque_nm - fc::cross(s.rate_rps, angular_momentum);
    s.rate_rps += fc::elementwise_quotient(net_torque, p.inertia_kgm2) * dt;
    s.attitude = fc::integrate(s.attitude, s.rate_rps, dt);

    s.specific_force_mps2 = fc::rotate_inverse(s.attitude, specific_force_world);

    if (s.position_m.z < ground.z_m) {
        s.on_ground = false;
        return std::nullopt;
    }

    // At or below the ground.
    std::optional<HardHit> hit;
    if (!s.on_ground) { // touching down
        const float into_mps = std::max(-fc::dot(s.velocity_mps, ground.normal), 0.0F);
        hit = hard_hit(ground.floor ? HardHit::What::Floor : HardHit::What::Ground, into_mps,
                       fc::tilt_rad(s.attitude));
        if (into_mps > kReboundMinMps) {
            // Coming down hard: it bounces back up, touched at its centre, where it stands.
            s.position_m.z = ground.z_m;
            bounce(s, p, ground.normal, 0.0F, dt);
            return hit;
        }
    }
    if (total_thrust_n < weight_n(p)) {
        rest_on_ground(s, ground.z_m);
        return hit;
    }
    // Enough thrust to lift off: the ground only stops it sinking in.
    s.position_m.z = ground.z_m;
    s.velocity_mps.z = std::min(s.velocity_mps.z, 0.0F);
    s.on_ground = false;
    return hit;
}

} // namespace sim
