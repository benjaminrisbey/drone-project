#include "fc/angle.hpp"

#include "fc/math.hpp"
#include "fc/sticks.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

AttitudeCommand attitude_command_from_rc(const RcInput& rc, const AngleConfig& cfg,
                                         float max_yaw_rate_dps) noexcept {
    const Vec3 demand = stick_demand(rc);
    AttitudeCommand cmd;
    cmd.roll_deg = demand.x * cfg.max_tilt_deg;
    cmd.pitch_deg = demand.y * cfg.max_tilt_deg;
    cmd.yaw_rate_dps = demand.z * max_yaw_rate_dps;
    cmd.throttle = rc.throttle;
    return cmd;
}

float wrap_deg(float deg) noexcept {
    return std::remainder(deg, 360.0F); // deg minus the nearest whole number of turns
}

Vec3 angle_rate_setpoint_dps(const AttitudeCommand& cmd, const Euler& attitude,
                             const AngleConfig& cfg) noexcept {
    const float roll_target = std::clamp(cmd.roll_deg, -cfg.max_tilt_deg, cfg.max_tilt_deg);
    const float pitch_target = std::clamp(cmd.pitch_deg, -cfg.max_tilt_deg, cfg.max_tilt_deg);
    const float roll_error = wrap_deg(roll_target - rad_to_deg(attitude.roll_rad));
    const float pitch_error = pitch_target - rad_to_deg(attitude.pitch_rad); // pitch is +-90
    const float limit = cfg.max_rate_dps;
    return {.x = std::clamp(roll_error * cfg.kp, -limit, limit),
            .y = std::clamp(pitch_error * cfg.kp, -limit, limit),
            .z = cmd.yaw_rate_dps};
}

} // namespace fc
