#include "fc/runaway.hpp"

#include "fc/vec3.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace fc {

namespace {

// The push on one axis before its output limit, as Betaflight's pidSum is. Its sign is the way
// the rate loop wants the quad to turn.
float signed_push(const PidTerms& t) noexcept {
    return t.p + t.i + t.d;
}

float push(const PidTerms& t) noexcept {
    return std::fabs(signed_push(t));
}

std::array<float, 3> axes(Vec3 v) noexcept {
    return {v.x, v.y, v.z};
}

} // namespace

RunawayGuard::RunawayGuard() noexcept : RunawayGuard(RunawayConfig{}) {}

RunawayGuard::RunawayGuard(const RunawayConfig& cfg) noexcept : cfg_(cfg) {}

void RunawayGuard::on_arm() noexcept {
    triggering_ = false;
    given_longer_ = false;
    start_clock({});
    stable_time_s_ = 0.0F;
}

void RunawayGuard::start_clock(Vec3 gyro_dps) noexcept {
    trigger_time_s_ = 0.0F;
    pushed_s_ = {};
    answered_dps_ = {};
    last_gyro_dps_ = gyro_dps;
}

void RunawayGuard::note_step(const std::array<PidTerms, 3>& pid, Vec3 gyro_dps, float dt) noexcept {
    const std::array<float, 3> moved = axes(gyro_dps - last_gyro_dps_);
    last_gyro_dps_ = gyro_dps;
    for (std::size_t i = 0; i < pid.size(); ++i) {
        const float pushing = signed_push(pid[i]);
        if (std::fabs(pushing) >= cfg_.trigger_pid_sum) {
            pushed_s_[i] += dt;
            // A sound quad's rate goes the way it is pushed, so this grows. With a motor or the
            // IMU wrong the rate goes the other way, and this falls.
            answered_dps_[i] += pushing < 0.0F ? -moved[i] : moved[i];
        }
    }
}

RunawayGuard::Verdict RunawayGuard::verdict() const noexcept {
    // `!(a > 0)` is also true for a NaN: then nothing is let off, or given longer.
    if (!(cfg_.answer_dps > 0.0F)) {
        return Verdict::Runaway;
    }
    bool any = false;
    bool all_answered = true;
    bool none_against = true;
    for (std::size_t i = 0; i < pushed_s_.size(); ++i) {
        if (pushed_s_[i] < 0.5F * trigger_time_s_) {
            continue; // pushed too briefly to be what the clock ran on
        }
        any = true;
        all_answered = all_answered && answered_dps_[i] >= cfg_.answer_dps;
        // False for a limit that isn't a number too: then nothing is given longer.
        none_against = none_against && answered_dps_[i] > -cfg_.against_dps;
    }
    if (!any) {
        return Verdict::Runaway;
    }
    if (all_answered) {
        return Verdict::Answering;
    }
    return none_against ? Verdict::Unclear : Verdict::Runaway;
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
        given_longer_ = false;
        start_clock(gyro_dps);
        return false;
    }
    trigger_time_s_ += dt;
    note_step(pid, gyro_dps, dt);
    if (!(trigger_time_s_ > cfg_.trigger_s)) {
        return false;
    }
    // Time's up.
    switch (verdict()) {
    case Verdict::Answering:
        // Let off, and it has to go on answering for as long as the push lasts: the clock
        // starts again from here.
        given_longer_ = false;
        start_clock(gyro_dps);
        return false;
    case Verdict::Unclear:
        if (!given_longer_) {
            given_longer_ = true; // one more trigger_s, to show which way it is going
            start_clock(gyro_dps);
            return false;
        }
        break;
    case Verdict::Runaway:
        break;
    }
    return true;
}

bool RunawayGuard::watching() const noexcept {
    return cfg_.enabled && !stood_down_;
}

} // namespace fc
