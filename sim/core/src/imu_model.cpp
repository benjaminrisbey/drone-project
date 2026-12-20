#include "sim/imu_model.hpp"

#include <fc/math.hpp>
#include <fc/vec3.hpp>

#include <algorithm>
#include <cmath>

namespace sim {

namespace {

// Rounds to the sensor's resolution and clips to its range, as a 16-bit reading would.
float quantise(float value, float lsb, float range) {
    return std::clamp(std::round(value / lsb) * lsb, -range, range);
}

fc::Vec3 quantise(fc::Vec3 v, float lsb, float range) {
    return {.x = quantise(v.x, lsb, range),
            .y = quantise(v.y, lsb, range),
            .z = quantise(v.z, lsb, range)};
}

} // namespace

ImuModel::ImuModel() noexcept : ImuModel(ImuNoise{}) {}

ImuModel::ImuModel(const ImuNoise& noise, std::uint64_t seed) noexcept
    : noise_(noise), random_(seed) {
    const float b = noise_.gyro_initial_bias_dps;
    bias_dps_ = {
        .x = random_.uniform(-b, b), .y = random_.uniform(-b, b), .z = random_.uniform(-b, b)};
}

fc::Vec3 ImuModel::gaussian3(float stddev) {
    return fc::Vec3{.x = random_.gaussian(), .y = random_.gaussian(), .z = random_.gaussian()} *
           stddev;
}

fc::ImuSample ImuModel::sample(const QuadState& s, std::uint32_t t_us, float dt, float vibration) {
    fc::ImuSample out;
    out.t_us = t_us;
    out.gyro_dps = s.rate_rps * fc::kDegPerRad;
    out.accel_g = s.specific_force_mps2 / kStandardGravity;

    bias_dps_ += gaussian3(noise_.gyro_bias_walk_dps_per_rts * std::sqrt(dt));

    if (enabled_) {
        // Fresh noise every kImuNoiseDt, the same between (the header says why). Just short of
        // it counts: eight steps of an eighth of a millisecond don't add up to quite one.
        noise_age_s_ += dt;
        if (noise_age_s_ >= 0.999F * kImuNoiseDt) {
            gyro_noise_ = gaussian3(1.0F);
            accel_noise_ = gaussian3(1.0F);
            noise_age_s_ = 0.0F;
        }
        const float v = std::clamp(vibration, 0.0F, 1.0F);
        out.gyro_dps +=
            bias_dps_ + (gyro_noise_ * (noise_.gyro_floor_dps + (noise_.gyro_vibration_dps * v)));
        out.accel_g += accel_noise_ * (noise_.accel_floor_g + (noise_.accel_vibration_g * v));
        out.gyro_dps = quantise(out.gyro_dps, kGyroLsbDps, kGyroRangeDps);
        out.accel_g = quantise(out.accel_g, kAccelLsbG, kAccelRangeG);
    }
    return out;
}

void ImuModel::set_noise_enabled(bool enabled) noexcept {
    enabled_ = enabled;
}

bool ImuModel::noise_enabled() const noexcept {
    return enabled_;
}

fc::Vec3 ImuModel::gyro_bias_dps() const noexcept {
    return bias_dps_;
}

} // namespace sim
