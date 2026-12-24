// Raw IMU readings into an fc::ImuSample: counts into degrees a second and g, then the chip's
// axes into the quad's (forward, right, down: docs/flight-controller/1-conventions.md).
//
// The IMU chips give 16-bit counts. How many counts make a degree a second, or a g, depends on
// the range the chip is set to, so it comes from the chip's driver, which sets the range
// (devices/imu.hpp, ImuRange).
#pragma once

#include <fc/types.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>

namespace fw {

// Readings in the chip's own axes, as counts.
struct ImuRaw {
    std::array<std::int16_t, 3> gyro{};
    std::array<std::int16_t, 3> accel{};
};

// One of the chip's three axes. A type of its own, so that a map can't name an axis the chip
// hasn't got.
enum class Axis : std::uint8_t { X, Y, Z };

// How the chip sits on the board. Body axis i (0 forward, 1 right, 2 down) is chip axis
// `from[i]`, times `sign[i]`.
struct AxisMap {
    std::array<Axis, 3> from{Axis::X, Axis::Y, Axis::Z};
    std::array<std::int8_t, 3> sign{1, 1, 1};
};

// A chip lying flat, face up, with its X axis pointing forward: its Y points left and its Z up,
// so right is -Y and down is -Z. ArduPilot's ROTATION_NONE for a chip on a flight controller.
inline constexpr AxisMap kChipFlatXForward{.from = {Axis::X, Axis::Y, Axis::Z},
                                           .sign = {1, -1, -1}};

// Whether `map` only turns the chip's axes: it uses each one once, and leaves forward, right and
// down right-handed, as the chip's X, Y and Z are. A map that doesn't mirrors the readings, so a
// rotation about one axis would come out backwards. Each board checks its own as it compiles.
[[nodiscard]] constexpr bool is_rotation(const AxisMap& map) noexcept {
    const auto& from = map.from;
    if (from[0] == from[1] || from[1] == from[2] || from[0] == from[2]) {
        return false;
    }
    int handedness = 1;
    for (const std::int8_t sign : map.sign) {
        if (sign != 1 && sign != -1) {
            return false;
        }
        handedness *= sign;
    }
    // X, Y, Z in turn (XYZ, YZX, ZXY) keep the handedness; the other three orders swap it.
    const auto number = [](Axis axis) { return static_cast<unsigned>(axis); };
    const bool in_turn = number(from[1]) == (number(from[0]) + 1U) % 3U;
    return (in_turn ? handedness : -handedness) == 1;
}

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

// Whether the bytes read from an IMU's data registers (its temperature, accelerometer and gyro,
// in one go) can be a reading at all. With the chip's data line loose, or its supply gone, the
// bus still clocks bytes in, and every bit of them is the same: all 0xFF or all 0x00. Decoded,
// either is a gyro within a count of 0 on every axis, "not turning", which the controller would
// fly on. A real reading can't be either. Its accelerometer has gravity in it somewhere, and for
// the rest to be alike too, the temperature and every axis of the gyro would have to read the
// same count at once. The driver fails a read of such bytes, which is a sensor fault.
[[nodiscard]] constexpr bool imu_bytes_plausible(std::span<const std::uint8_t> bytes) noexcept {
    const auto all_are = [bytes](std::uint8_t value) {
        return std::ranges::all_of(bytes, [value](std::uint8_t byte) { return byte == value; });
    };
    return !bytes.empty() && !all_are(0xFF) && !all_are(0x00);
}

} // namespace fw
