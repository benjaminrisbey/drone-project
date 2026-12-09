#include "fc/mixer.hpp"

#include <algorithm>
#include <array>
#include <cstddef>

namespace fc {

namespace {

constexpr std::size_t kMotors = kQuadX.size();

// The motors' rows, worked out once from the layout table.
constexpr std::array<MixerRow, kMotors> kRows{
    mixer_row(kQuadX[0]),
    mixer_row(kQuadX[1]),
    mixer_row(kQuadX[2]),
    mixer_row(kQuadX[3]),
};

} // namespace

MotorOutputs mix(const MixerInput& in) noexcept {
    // Every motor stays within idle .. 1. (`!(x > 0)` is also true for NaN.)
    const float idle = !(in.idle > 0.0F) ? 0.0F : std::min(in.idle, 1.0F);
    const float range = 1.0F - idle;

    // 1. Roll and pitch, shrunk together if they alone need more than the whole range.
    std::array<float, kMotors> diff{};
    for (std::size_t i = 0; i < kMotors; ++i) {
        diff[i] = (kRows[i].roll * in.roll) + (kRows[i].pitch * in.pitch);
    }
    const auto [rp_low, rp_high] = std::ranges::minmax_element(diff);
    const float rp_spread = *rp_high - *rp_low;
    if (rp_spread > range) {
        for (float& d : diff) {
            d = (d * range) / rp_spread;
        }
    }

    // 2. Yaw, limited to the room roll and pitch left. For each pair of motors that yaw pushes
    // apart (one row +1, the other -1), the gap may only grow to the whole range.
    const float yaw_sign = in.yaw < 0.0F ? -1.0F : 1.0F;
    float yaw_size = in.yaw * yaw_sign;
    for (std::size_t i = 0; i < kMotors; ++i) {
        for (std::size_t j = 0; j < kMotors; ++j) {
            const float widening = (kRows[i].yaw - kRows[j].yaw) * yaw_sign; // 2, 0 or -2
            if (widening > 0.0F) {
                const float room = range - (diff[i] - diff[j]);
                yaw_size = std::min(yaw_size, std::max(room, 0.0F) / widening);
            }
        }
    }
    for (std::size_t i = 0; i < kMotors; ++i) {
        diff[i] += kRows[i].yaw * yaw_size * yaw_sign;
    }

    // 3. Throttle, moved by the least amount that fits every motor into idle .. 1. Steps 1 and 2
    // keep the spread within the range, so it is never empty (max() only guards against rounding).
    const auto [low, high] = std::ranges::minmax_element(diff);
    const float lowest_throttle = idle - *low;
    const float highest_throttle = std::max(lowest_throttle, 1.0F - *high);
    const float throttle = std::clamp(in.throttle, lowest_throttle, highest_throttle);

    MotorOutputs out;
    for (std::size_t i = 0; i < kMotors; ++i) {
        out.m[i] = std::clamp(throttle + diff[i], idle, 1.0F); // the clamp only absorbs rounding
    }
    return out;
}

} // namespace fc
