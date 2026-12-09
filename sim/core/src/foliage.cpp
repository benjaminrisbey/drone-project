#include "sim/foliage.hpp"

#include "sim/world.hpp"

#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <algorithm>
#include <cmath>

namespace sim {

namespace {

// The shake's own sequence of random numbers, apart from the IMU's noise (stream 1).
constexpr std::uint64_t kShakeStream = 2;

} // namespace

Foliage::Foliage() noexcept : Foliage(FoliageParams{}) {}

Foliage::Foliage(const FoliageParams& params, std::uint64_t seed) noexcept
    : params_(params), random_(seed, kShakeStream) {}

const FoliageParams& Foliage::params() const noexcept {
    return params_;
}

fc::Vec3 Foliage::twist_rps2() const noexcept {
    return twist_rps2_;
}

void Foliage::push_through(QuadState& s, const Surfaces* surfaces, float dt) {
    if (surfaces == nullptr || s.on_ground || dt <= 0.0F) {
        twist_rps2_ = {};
        return;
    }
    const float thickness = std::clamp(surfaces->foliage(s.position_m, kQuadRadiusM), 0.0F, 1.0F);
    if (thickness <= 0.0F) {
        twist_rps2_ = {};
        return;
    }
    const float speed_mps = fc::length(s.velocity_mps);

    // The drag, exactly as dv/dt = -k v over the step, and felt by the accelerometer.
    const float k_per_s = params_.drag_per_s * thickness;
    const fc::Vec3 slowing_mps = s.velocity_mps * (std::exp(-k_per_s * dt) - 1.0F);
    s.velocity_mps += slowing_mps;
    s.specific_force_mps2 += fc::rotate_inverse(s.attitude, slowing_mps / dt);

    // The shake: the twist wanders towards a fresh random one (an Ornstein-Uhlenbeck process, whose
    // spread stays the same however long the quad is in there), and turns the quad.
    const float spread_rps2 = params_.shake_rps2_per_mps * thickness * speed_mps;
    const float keep = params_.shake_time_s > 0.0F ? std::exp(-dt / params_.shake_time_s) : 0.0F;
    const float fresh_rps2 = spread_rps2 * std::sqrt(1.0F - (keep * keep));
    const fc::Vec3 fresh{.x = random_.gaussian(),
                         .y = random_.gaussian(),
                         .z = random_.gaussian() * params_.shake_yaw_share};
    twist_rps2_ = (twist_rps2_ * keep) + (fresh * fresh_rps2);
    s.rate_rps += twist_rps2_ * dt;
}

} // namespace sim
