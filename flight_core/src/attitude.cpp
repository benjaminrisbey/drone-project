#include "fc/attitude.hpp"

#include "fc/math.hpp"
#include "fc/vec3.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

GyroCalibrator::GyroCalibrator() noexcept : GyroCalibrator(CalibrationConfig{}) {}

namespace {

// Every axis of v is within limit of zero.
bool within(Vec3 v, float limit) noexcept {
    return std::fabs(v.x) <= limit && std::fabs(v.y) <= limit && std::fabs(v.z) <= limit;
}

} // namespace

GyroCalibrator::GyroCalibrator(const CalibrationConfig& cfg) noexcept
    : cfg_(cfg), half_(std::max<std::uint32_t>((cfg.samples / 2U) + (cfg.samples % 2U), 1U)) {}

void GyroCalibrator::add(Vec3 gyro_dps) noexcept {
    // A knock: a reading far from the average of everything kept so far.
    const std::uint32_t kept = (have_earlier_ ? half_ : 0U) + count_;
    if (kept > 0) {
        const Vec3 average = (earlier_sum_dps_ + sum_dps_) / static_cast<float>(kept);
        if (!within(gyro_dps - average, cfg_.motion_threshold_dps)) {
            drop_readings(); // this reading starts the next attempt
        }
    }
    sum_dps_ += gyro_dps;
    ++count_;
    if (count_ < half_) {
        return;
    }
    // A half is in. Still means its average is the one before's.
    const auto readings = static_cast<float>(half_);
    if (have_earlier_ && within((sum_dps_ - earlier_sum_dps_) / readings, cfg_.steady_dps)) {
        bias_dps_ = (earlier_sum_dps_ + sum_dps_) / (2.0F * readings);
        done_ = true;
    }
    earlier_sum_dps_ = sum_dps_;
    have_earlier_ = true;
    sum_dps_ = {};
    count_ = 0;
}

void GyroCalibrator::restart() noexcept {
    drop_readings();
    bias_dps_ = {};
    done_ = false;
}

void GyroCalibrator::drop_readings() noexcept {
    earlier_sum_dps_ = {};
    have_earlier_ = false;
    sum_dps_ = {};
    count_ = 0;
}

bool GyroCalibrator::done() const noexcept {
    return done_;
}

Vec3 GyroCalibrator::bias_dps() const noexcept {
    return bias_dps_;
}

AccelCalibrator::AccelCalibrator() noexcept : AccelCalibrator(AccelCalibrationConfig{}) {}

AccelCalibrator::AccelCalibrator(const AccelCalibrationConfig& cfg) noexcept : cfg_(cfg) {}

void AccelCalibrator::start() noexcept {
    state_ = State::Measuring;
    first_g_ = {};
    sum_g_ = {};
    count_ = 0;
    elapsed_s_ = 0.0F;
    offset_g_ = {};
}

void AccelCalibrator::abandon() noexcept {
    if (state_ == State::Measuring) {
        state_ = State::Idle;
    }
}

void AccelCalibrator::add(Vec3 accel_g, Vec3 gyro_dps, float dt) noexcept {
    if (state_ != State::Measuring) {
        return;
    }
    if (!finite(accel_g) || !finite(gyro_dps) || !std::isfinite(dt)) {
        state_ = State::Idle;
        return;
    }
    if (!within(gyro_dps, cfg_.still_dps)) {
        state_ = State::Moved;
        return;
    }
    if (count_ == 0) {
        first_g_ = accel_g;
    } else {
        const Vec3 average = first_g_ + (sum_g_ / static_cast<float>(count_));
        if (!within(accel_g - average, cfg_.knock_g)) {
            state_ = State::Moved;
            return;
        }
    }
    sum_g_ += accel_g - first_g_;
    ++count_;
    elapsed_s_ += std::max(dt, 0.0F);
    if (elapsed_s_ < cfg_.duration_s) {
        return;
    }
    // Level and still, the accelerometer reads 1 g up: (0, 0, -1). The rest is the offset.
    const Vec3 average = first_g_ + (sum_g_ / static_cast<float>(count_));
    const Vec3 offset{.x = average.x, .y = average.y, .z = average.z + 1.0F};
    if (!within(offset, kAccelOffsetMaxG)) {
        state_ = State::NotLevel;
        return;
    }
    offset_g_ = offset;
    state_ = State::Done;
}

AccelCalibrator::State AccelCalibrator::state() const noexcept {
    return state_;
}

Vec3 AccelCalibrator::offset_g() const noexcept {
    return offset_g_;
}

Euler tilt_from_accel(Vec3 accel_g) noexcept {
    // At rest the accelerometer reads 1 g up: (0, 0, -1) when level. Rolled right by r it reads
    // (0, -sin r, -cos r); pitched up by p, (sin p, 0, -cos p).
    return {.roll_rad = std::atan2(-accel_g.y, -accel_g.z),
            .pitch_rad =
                std::atan2(accel_g.x, std::sqrt((accel_g.y * accel_g.y) + (accel_g.z * accel_g.z))),
            .yaw_rad = 0.0F};
}

AttitudeEstimator::AttitudeEstimator() noexcept : AttitudeEstimator(AttitudeConfig{}) {}

AttitudeEstimator::AttitudeEstimator(const AttitudeConfig& cfg) noexcept : cfg_(cfg) {}

void AttitudeEstimator::reset(Quat attitude) noexcept {
    q_ = normalized(attitude);
    integral_rps_ = {};
    accel_filter_fed_ = false;
}

void AttitudeEstimator::update(Vec3 gyro_dps, Vec3 accel_raw_g, float dt, bool fast) noexcept {
    Vec3 rate_rps = gyro_dps / kDegPerRad;

    // The accelerometer with the vibration filtered out of it. The first reading is taken whole:
    // a filter that started from nothing would read less than 1 g until it caught up.
    if (dt != accel_filter_dt_) {
        accel_filter_.configure(cfg_.accel_cutoff_hz, dt); // keeps what it holds
        accel_filter_dt_ = dt;
    }
    if (!accel_filter_fed_) {
        accel_filter_.reset(accel_raw_g);
        accel_filter_fed_ = true;
    }
    const Vec3 accel_g = accel_filter_.apply(accel_raw_g);

    // How far to trust it this step.
    const float accel_length_g = length(accel_g);
    trust_ =
        cfg_.accel_band_g > 0.0F
            ? std::clamp(1.0F - (std::fabs(accel_length_g - 1.0F) / cfg_.accel_band_g), 0.0F, 1.0F)
            : 1.0F;
    if (!fast && cfg_.accel_max_rate_dps > 0.0F) {
        trust_ *= std::clamp(1.0F - (length(gyro_dps) / cfg_.accel_max_rate_dps), 0.0F, 1.0F);
    }

    if (trust_ > 0.0F && accel_length_g > 0.0F) {
        // Down as the accelerometer sees it (it reads 1 g *up*), and as our attitude says it is:
        // world down (+z) seen from the body.
        const Vec3 down_measured = -accel_g / accel_length_g;
        const Vec3 down_estimated = rotate_inverse(q_, {.x = 0.0F, .y = 0.0F, .z = 1.0F});
        // The small rotation that would carry the estimate onto the measurement.
        const Vec3 error = cross(down_measured, down_estimated) * trust_;

        if (!fast && length(error) < cfg_.ki_max_error) {
            const float max_rps = cfg_.max_bias_dps / kDegPerRad;
            integral_rps_ += error * (cfg_.ki * dt);
            integral_rps_ = {.x = std::clamp(integral_rps_.x, -max_rps, max_rps),
                             .y = std::clamp(integral_rps_.y, -max_rps, max_rps),
                             .z = std::clamp(integral_rps_.z, -max_rps, max_rps)};
        }
        rate_rps += error * (fast ? cfg_.kp_fast : cfg_.kp);
    }
    rate_rps += integral_rps_;

    q_ = integrate(q_, rate_rps, dt);
}

Quat AttitudeEstimator::attitude() const noexcept {
    return q_;
}

Euler AttitudeEstimator::euler() const noexcept {
    return to_euler(q_);
}

Vec3 AttitudeEstimator::bias_dps() const noexcept {
    return -integral_rps_ * kDegPerRad;
}

float AttitudeEstimator::accel_trust() const noexcept {
    return trust_;
}

} // namespace fc
