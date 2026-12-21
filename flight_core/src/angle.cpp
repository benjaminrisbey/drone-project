#include "fc/angle.hpp"

#include "fc/math.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

AttitudeCommand attitude_command_from_rc(const RcInput& rc, const AngleConfig& cfg,
                                         const RateConfig& rates) noexcept {
    return attitude_command_from_rates(rate_setpoint_dps(rc, rates), rc.throttle, cfg, rates);
}

AttitudeCommand attitude_command_from_rates(Vec3 stick_rate_dps, float throttle,
                                            const AngleConfig& cfg,
                                            const RateConfig& rates) noexcept {
    const Vec3 rate = stick_rate_dps;
    const Vec3 full = full_stick_rate_dps(rates);
    const auto share = [](float r, float at_full) { return at_full > 0.0F ? r / at_full : 0.0F; };
    AttitudeCommand cmd;
    cmd.roll_deg = share(rate.x, full.x) * cfg.max_tilt_deg;
    cmd.pitch_deg = share(rate.y, full.y) * cfg.max_tilt_deg;
    cmd.yaw_rate_dps = rate.z;
    cmd.throttle = throttle;
    return cmd;
}

float wrap_deg(float deg) noexcept {
    return std::remainder(deg, 360.0F); // deg minus the nearest whole number of turns
}

Vec3 angle_rate_setpoint_dps(const AttitudeCommand& cmd, const Euler& attitude,
                             const AngleConfig& cfg) noexcept {
    const float roll_target = std::clamp(cmd.roll_deg, -cfg.max_tilt_deg, cfg.max_tilt_deg);
    const float pitch_target = std::clamp(cmd.pitch_deg, -cfg.max_tilt_deg, cfg.max_tilt_deg);
    const float roll = rad_to_deg(attitude.roll_rad) - cfg.trim_roll_deg;
    const float pitch = rad_to_deg(attitude.pitch_rad) - cfg.trim_pitch_deg;
    const float roll_error = wrap_deg(roll_target - roll);
    const float pitch_error = pitch_target - pitch; // pitch is +-90, give or take the trim
    const float limit = cfg.max_rate_dps;
    return {.x = std::clamp(roll_error * cfg.kp, -limit, limit),
            .y = std::clamp(pitch_error * cfg.kp, -limit, limit),
            .z = cmd.yaw_rate_dps};
}

} // namespace fc
