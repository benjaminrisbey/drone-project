#include "fc/rate_controller.hpp"

#include "fc/sticks.hpp"
#include "fc/vec3.hpp"

namespace fc {

Vec3 rate_setpoint_dps(const RcInput& rc, Vec3 max_rate_dps) noexcept {
    return elementwise_product(stick_demand(rc), max_rate_dps);
}

RateController::RateController() noexcept : RateController(RateConfig{}) {}

RateController::RateController(const RateConfig& cfg) noexcept : cfg_(cfg) {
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
