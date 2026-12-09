#pragma once

// The simulated IMU: readings as bad as a real gyro and accelerometer's.
//   gyro  = true body rate + bias + noise. The bias starts at a random offset and slowly wanders,
//           which is what the start-up calibration is for.
//   accel = specific force in g + noise: 1 g up (-z) at rest, nothing in free fall.
// Both are then rounded and clipped like our board's MPU6000, set to +-2000 dps and +-16 g.
//
// Most of a real quad's gyro noise is motor and prop vibration, so the noise is a small sensor
// floor plus a part that grows with prop speed. Before take-off the gyro is quiet, which lets the
// calibration measure the bias.

#include "sim/quad.hpp"
#include "sim/random.hpp"

#include <fc/types.hpp>

#include <cstdint>

namespace sim {

struct ImuNoise {
    float gyro_floor_dps{0.05F};              // standard deviation with the motors stopped
    float gyro_vibration_dps{5.0F};           // added at full prop speed
    float gyro_initial_bias_dps{1.5F};        // each axis starts with a bias up to +- this
    float gyro_bias_walk_dps_per_rts{0.005F}; // how fast the bias wanders, dps per root second
    float accel_floor_g{0.005F};              // standard deviation with the motors stopped
    float accel_vibration_g{0.1F};            // added at full prop speed
};

inline constexpr float kGyroRangeDps = 2000.0F;
inline constexpr float kAccelRangeG = 16.0F;
inline constexpr float kGyroLsbDps = kGyroRangeDps / 32768.0F; // 16-bit readings
inline constexpr float kAccelLsbG = kAccelRangeG / 32768.0F;

class ImuModel {
public:
    ImuModel() noexcept; // default noise, seed 1
    explicit ImuModel(const ImuNoise& noise, std::uint64_t seed = 1) noexcept;

    // One sample of a quad in state `s`, stamped t_us, with the props at `vibration` (their mean
    // speed, 0 .. 1). Moves the bias on by dt.
    fc::ImuSample sample(const QuadState& s, std::uint32_t t_us, float dt, float vibration);

    // Off: perfect readings, the true rate and specific force (the bias still wanders, it just
    // isn't added).
    void set_noise_enabled(bool enabled) noexcept;
    [[nodiscard]] bool noise_enabled() const noexcept;
    [[nodiscard]] fc::Vec3 gyro_bias_dps() const noexcept;

private:
    fc::Vec3 gaussian3(float stddev);

    ImuNoise noise_;
    Random random_;
    fc::Vec3 bias_dps_{};
    bool enabled_{true};
};

} // namespace sim
