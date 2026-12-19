#include "fc/runaway.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

namespace {

// The push on one axis before its output limit, as Betaflight's pidSum is.
float push(const PidTerms& t) noexcept {
    return std::fabs(t.p + t.i + t.d);
}

} // namespace

RunawayGuard::RunawayGuard() noexcept : RunawayGuard(RunawayConfig{}) {}

RunawayGuard::RunawayGuard(const RunawayConfig& cfg) noexcept : cfg_(cfg) {}

void RunawayGuard::on_arm() noexcept {
    triggering_ = false;
    trigger_time_s_ = 0.0F;
    stable_time_s_ = 0.0F;
}

bool RunawayGuard::update(const std::array<PidTerms, 3>& pid, Vec3 gyro_dps, float throttle,
                          Vec3 sticks, float dt) noexcept {
    if (!watching()) {
        return false;
    }
    const float most_push = std::max({push(pid[0]), push(pid[1]), push(pid[2])});

    // Flying steadily: its time adds up, and enough of it stands the guard down for good.
    const float stick = std::max({std::fabs(sticks.x), std::fabs(sticks.y), std::fabs(sticks.z)});
    const float mid_throttle = std::min(2.0F * cfg_.stable_throttle, cfg_.high_throttle);
    const bool flying = ((throttle >= cfg_.stable_throttle && stick >= cfg_.stable_stick) ||
                         throttle >= mid_throttle) &&
                        most_push < cfg_.stable_pid_sum;
    if (flying) {
        stable_time_s_ += dt;
        const float needed =
            throttle >= cfg_.high_throttle ? 0.5F * cfg_.stand_down_s : cfg_.stand_down_s;
        if (stable_time_s_ > needed) {
            stood_down_ = true;
            return false;
        }
    }

    // A runaway: pushing hard while turning, without a break for trigger_s.
    const bool turning = std::fabs(gyro_dps.x) > cfg_.trigger_rp_dps ||
                         std::fabs(gyro_dps.y) > cfg_.trigger_rp_dps ||
                         std::fabs(gyro_dps.z) > cfg_.trigger_yaw_dps;
    if (most_push < cfg_.trigger_pid_sum || !turning) {
        triggering_ = false;
        trigger_time_s_ = 0.0F;
        return false;
    }
    if (!triggering_) {
        triggering_ = true; // the clock starts from this step
        return false;
    }
    trigger_time_s_ += dt;
    return trigger_time_s_ > cfg_.trigger_s;
}

bool RunawayGuard::watching() const noexcept {
    return cfg_.enabled && !stood_down_;
}

} // namespace fc
