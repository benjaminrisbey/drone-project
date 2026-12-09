// Raw IMU readings into an fc::ImuSample: counts into degrees a second and g, then the chip's
// axes into the quad's (forward, right, down: docs/flight-controller/1-conventions.md).
//
// Both of our IMUs, the ICM-42688 on the breadboard and the Lucid's MPU6000s, give 16-bit counts
// and are set up for the same ranges: +-2000 deg/s (16.4 counts a deg/s) and +-16 g (2048 counts
// a g).
#pragma once

#include <fc/types.hpp>

#include <array>
#include <cstdint>

namespace fw {

inline constexpr float kGyroCountsPerDps2000 = 16.4F;
inline constexpr float kAccelCountsPerG16 = 2048.0F;

// Readings in the chip's own axes, as counts.
struct ImuRaw {
    std::array<std::int16_t, 3> gyro{};
    std::array<std::int16_t, 3> accel{};
};

// How the chip sits on the board. Body axis i (0 forward, 1 right, 2 down) is chip axis
// `from[i]`, times `sign[i]`.
struct AxisMap {
    std::array<std::uint8_t, 3> from{0, 1, 2};
    std::array<std::int8_t, 3> sign{1, 1, 1};
};

// A chip lying flat, face up, with its X axis pointing forward: its Y points left and its Z up,
// so right is -Y and down is -Z. ArduPilot's ROTATION_NONE for a chip on a flight controller.
inline constexpr AxisMap kChipFlatXForward{.from = {0, 1, 2}, .sign = {1, -1, -1}};

// Applies `map` to a vector in the chip's axes.
[[nodiscard]] fc::Vec3 to_body(const std::array<float, 3>& chip, const AxisMap& map) noexcept;

// The sample for a raw reading.
[[nodiscard]] fc::ImuSample imu_sample(const ImuRaw& raw, float gyro_counts_per_dps,
                                       float accel_counts_per_g, const AxisMap& map,
                                       std::uint32_t t_us) noexcept;

// A 16-bit number sent high byte first, as both IMUs send theirs.
[[nodiscard]] constexpr std::int16_t be_i16(std::uint8_t high, std::uint8_t low) noexcept {
    return static_cast<std::int16_t>(static_cast<std::uint16_t>((high << 8U) | low));
}

} // namespace fw
