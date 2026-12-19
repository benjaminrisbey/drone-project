#include "fw/imu_convert.hpp"

namespace fw {

fc::Vec3 to_body(const std::array<float, 3>& chip, const AxisMap& map) noexcept {
    std::array<float, 3> body{};
    for (std::size_t i = 0; i < 3; ++i) {
        body[i] = chip[static_cast<std::size_t>(map.from[i])] * static_cast<float>(map.sign[i]);
    }
    return {.x = body[0], .y = body[1], .z = body[2]};
}

fc::ImuSample imu_sample(const ImuRaw& raw, float gyro_counts_per_dps, float accel_counts_per_g,
                         const AxisMap& map, std::uint32_t t_us) noexcept {
    std::array<float, 3> gyro{};
    std::array<float, 3> accel{};
    for (std::size_t i = 0; i < 3; ++i) {
        gyro[i] = static_cast<float>(raw.gyro[i]) / gyro_counts_per_dps;
        accel[i] = static_cast<float>(raw.accel[i]) / accel_counts_per_g;
    }
    return {.gyro_dps = to_body(gyro, map), .accel_g = to_body(accel, map), .t_us = t_us};
}

} // namespace fw
