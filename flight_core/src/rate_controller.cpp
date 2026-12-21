#include "fc/rate_controller.hpp"

#include "fc/rc.hpp"
#include "fc/sticks.hpp"

#include <algorithm>
#include <cmath>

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

float tpa_factor(float throttle, const RateConfig& cfg) noexcept {
    // `!(a > b)` is also true for a rate that isn't a number, which then takes nothing off.
    if (!(cfg.tpa_rate > 0.0F)) {
        return 1.0F;
    }
    const float rate = std::min(cfg.tpa_rate, 1.0F);
    // Betaflight holds the breakpoint under 0.99 too, so that the slope past it stays finite.
    const float breakpoint = std::clamp(cfg.tpa_breakpoint, 0.0F, 0.99F);
    const float past = std::clamp(throttle, 0.0F, 1.0F) - breakpoint;
    if (!(past > 0.0F)) {
        return 1.0F;
    }
    return 1.0F - (rate * past / (1.0F - breakpoint));
}

float RateController::relax_share(std::size_t axis, float setpoint_dps, bool levelling,
                                  float dt) noexcept {
    if (!(cfg_.iterm_relax_cutoff_hz > 0.0F) || !(dt > 0.0F)) {
        return 1.0F;
    }
    if (cfg_.iterm_relax_cutoff_hz != relax_cutoff_hz_ || dt != relax_dt_) {
        for (Pt1Filter& f : relax_lpf_) {
            f.configure(cfg_.iterm_relax_cutoff_hz, dt); // keeps the filter's output
        }
        relax_cutoff_hz_ = cfg_.iterm_relax_cutoff_hz;
        relax_dt_ = dt;
    }
    // How far the setpoint is from its own low-passed self: how fast it has just been moved.
    const float moved_dps = std::fabs(setpoint_dps - relax_lpf_[axis].apply(setpoint_dps));
    const float threshold = kItermRelaxThresholdDps * (levelling ? kItermRelaxAngleShare : 1.0F);
    return std::max(0.0F, 1.0F - (moved_dps / threshold));
}

Vec3 RateController::update(const RateStep& step, float dt) noexcept {
    const bool integrate = step.throttle >= cfg_.i_throttle_min;
    d_scale_ = tpa_factor(step.throttle, cfg_);
    const std::array<float, 3> setpoint{step.setpoint_dps.x, step.setpoint_dps.y,
                                        step.setpoint_dps.z};
    const std::array<float, 3> measured{step.measured_dps.x, step.measured_dps.y,
                                        step.measured_dps.z};
    const std::array<float, 3> setpoint_rate{step.setpoint_rate_dps_per_s.x,
                                             step.setpoint_rate_dps_per_s.y,
                                             step.setpoint_rate_dps_per_s.z};
    std::array<float, 3> demand{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const bool tilts = axis < 2; // roll and pitch
        // The relax filters run every step, whether or not the I terms may take anything in.
        const float share = tilts ? relax_share(axis, setpoint[axis], step.levelling, dt) : 1.0F;
        if (tilts) {
            i_share_[axis] = share;
        }
        const bool feedforward = !(tilts && step.levelling);
        demand[axis] =
            pid_[axis].update(setpoint[axis], measured[axis], dt,
                              {.i_share = integrate ? share : 0.0F,
                               .d_scale = d_scale_,
                               .setpoint_rate = feedforward ? setpoint_rate[axis] : 0.0F});
    }
    return {.x = demand[0], .y = demand[1], .z = demand[2]};
}

void RateController::reset() noexcept {
    for (Pid& p : pid_) {
        p.reset();
    }
    for (Pt1Filter& f : relax_lpf_) {
        f.reset();
    }
    i_share_ = {1.0F, 1.0F};
    d_scale_ = 1.0F;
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

std::array<float, 2> RateController::i_share() const noexcept {
    return i_share_;
}

float RateController::d_scale() const noexcept {
    return d_scale_;
}

} // namespace fc
