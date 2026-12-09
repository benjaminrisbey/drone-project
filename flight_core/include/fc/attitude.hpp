// Which way is up, from the gyro and accelerometer alone (roadmap A1.8): start-up gyro calibration,
// tilt from the accelerometer, and a Mahony complementary filter that fuses the two.
//
// Integrating the gyro gives a smooth, quick attitude that drifts with any gyro bias left over.
// The accelerometer, at rest or in steady flight, feels the reaction to gravity, so it says which
// way is down; it is noisy, and wrong whenever the quad accelerates, but it never drifts. Mahony's
// filter compares "down" from the accelerometer with "down" from its own attitude and feeds the
// difference back into the gyro rate (proportional) and into a bias estimate (integral). Gravity
// says nothing about heading, so yaw is the gyro's alone and drifts slowly.
#pragma once

#include "fc/quaternion.hpp"
#include "fc/types.hpp"

#include <cstdint>

namespace fc {

struct CalibrationConfig {
    std::uint32_t samples{1000};      // 1 s at 1 kHz
    float motion_threshold_dps{8.0F}; // a reading this far from the average means it was moved
};

// Averages the gyro while the quad sits still to find its bias. If it is moved before enough
// samples are in (any axis further than motion_threshold_dps from the average so far), it starts
// again from that sample.
class GyroCalibrator {
public:
    GyroCalibrator() noexcept;
    explicit GyroCalibrator(const CalibrationConfig& cfg) noexcept;

    // Feeds one raw gyro reading. Does nothing once calibration is done.
    void add(Vec3 gyro_dps) noexcept;

    // Throws the samples away and starts again.
    void restart() noexcept;

    [[nodiscard]] bool done() const noexcept;
    // The measured bias, degrees per second (zero until done).
    [[nodiscard]] Vec3 bias_dps() const noexcept;

private:
    CalibrationConfig cfg_;
    Vec3 sum_dps_{};
    std::uint32_t count_{};
    Vec3 bias_dps_{};
    bool done_{};
};

// Roll and pitch from the accelerometer alone, assuming it feels only gravity's reaction (1 g up):
// right only while the quad isn't accelerating. Yaw can't be told from gravity, so it is 0.
[[nodiscard]] Euler tilt_from_accel(Vec3 accel_g) noexcept;

struct AttitudeConfig {
    float kp{0.2F};      // rad/s of correction per unit of "down" error: a 5 s time constant
    float kp_fast{5.0F}; // used instead while `fast` (sitting still, disarmed): 0.2 s
    float ki{0.01F};     // how fast the integral learns a leftover gyro bias
    // The integral only learns while the error is smaller than this (about 6 degrees), and never
    // while `fast`. A leftover bias only ever causes a small, steady error; a big error is a bad
    // start or a fooled accelerometer, and learning it as a "bias" would leave a slow tail.
    float ki_max_error{0.1F};
    // The accelerometer is trusted fully when it reads exactly 1 g, less the further it is from
    // that, and not at all accel_band_g away: then the quad is speeding up, slowing down or
    // turning hard, and the accelerometer is lying.
    float accel_band_g{0.05F};
    // Trusted less the faster the quad rotates, and not at all from this rate up: in a flip the
    // accelerometer reads the thrust swinging round with the quad, not which way is down. Not
    // applied while `fast`.
    float accel_max_rate_dps{50.0F};
    float max_bias_dps{5.0F}; // the integral's bias estimate is held within this
};

class AttitudeEstimator {
public:
    AttitudeEstimator() noexcept;
    explicit AttitudeEstimator(const AttitudeConfig& cfg) noexcept;

    // Starts again from `attitude`, forgetting the learned bias.
    void reset(Quat attitude = Quat{}) noexcept;

    // Advances the estimate by one sample of dt seconds: gyro in degrees per second (with the
    // start-up bias already removed), accelerometer in g, both in the body frame. `fast` trusts the
    // accelerometer far more (kp_fast) and skips the rate gate: right while sitting still before
    // take-off, so the estimate settles in a fraction of a second; wrong in flight.
    void update(Vec3 gyro_dps, Vec3 accel_g, float dt, bool fast = false) noexcept;

    [[nodiscard]] Quat attitude() const noexcept;
    [[nodiscard]] Euler euler() const noexcept;
    // The bias the integral has learned, degrees per second.
    [[nodiscard]] Vec3 bias_dps() const noexcept;
    // How much the last update trusted the accelerometer, 0 .. 1.
    [[nodiscard]] float accel_trust() const noexcept;

private:
    AttitudeConfig cfg_;
    Quat q_{};
    Vec3 integral_rps_{}; // added to the gyro rate: minus the learned bias, rad/s
    float trust_{};
};

} // namespace fc
