#include "fc/rate_controller.hpp"

#include "fc/rc.hpp"
#include "fc/sticks.hpp"

namespace fc {

namespace {

Vec3 through_rates(Vec3 sticks, const RateConfig& cfg) noexcept {
    return {.x = actual_rate_dps(sticks.x, cfg.center_dps.x, cfg.max_rate_dps.x, cfg.expo.x),
            .y = actual_rate_dps(sticks.y, cfg.center_dps.y, cfg.max_rate_dps.y, cfg.expo.y),
            .z = actual_rate_dps(sticks.z, cfg.center_dps.z, cfg.max_rate_dps.z, cfg.expo.z)};
}

} // namespace

Vec3 rate_setpoint_dps(const RcInput& rc, const RateConfig& cfg) noexcept {
    return through_rates(stick_demand(rc), cfg);
}

Vec3 full_stick_rate_dps(const RateConfig& cfg) noexcept {
    return through_rates({.x = 1.0F, .y = 1.0F, .z = 1.0F}, cfg);
}

RateController::RateController() noexcept : RateController(RateConfig{}) {}

RateController::RateController(const RateConfig& cfg) noexcept {
    set_config(cfg);
}

Vec3 RateController::update(Vec3 setpoint_dps, Vec3 measured_dps, float throttle,
                            float dt) noexcept {
    const bool integrate = throttle >= cfg_.i_throttle_min;
    return {.x = pid_[0].update(setpoint_dps.x, measured_dps.x, dt, integrate),
            .y = pid_[1].update(setpoint_dps.y, measured_dps.y, dt, integrate),
            .z = pid_[2].update(setpoint_dps.z, measured_dps.z, dt, integrate)};
}

void RateController::reset() noexcept {
    for (Pid& p : pid_) {
        p.reset();
    }
}

void RateController::clear_i() noexcept {
    for (Pid& p : pid_) {
        p.clear_i();
    }
}

void RateController::set_config(const RateConfig& cfg) noexcept {
    cfg_ = cfg;
    pid_[0].set_gains(cfg_.roll);
    pid_[1].set_gains(cfg_.pitch);
    pid_[2].set_gains(cfg_.yaw);
}

const RateConfig& RateController::config() const noexcept {
    return cfg_;
}

std::array<PidTerms, 3> RateController::terms() const noexcept {
    return {pid_[0].terms(), pid_[1].terms(), pid_[2].terms()};
}

} // namespace fc
