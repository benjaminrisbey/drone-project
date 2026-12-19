#include "fc/rc.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

Mode mode_from_switch(float position) noexcept {
    return position > kAngleModeAtOrBelow ? Mode::Acro : Mode::Angle; // NaN fails: angle
}

bool rth_from_switch(float position) noexcept {
    return position > 0.5F;
}

float clamp_unit(float value) noexcept {
    if (value > 1.0F) {
        return 1.0F;
    }
    if (value < -1.0F) {
        return -1.0F;
    }
    return value;
}

float apply_deadband(float value, float deadband) noexcept {
    // How far past the edge, stretched so the remaining travel (1 - deadband) maps to 1.
    if (value > deadband) {
        return (value - deadband) / (1.0F - deadband);
    }
    if (value < -deadband) {
        return (value + deadband) / (1.0F - deadband);
    }
    return 0.0F;
}

float apply_expo(float value, float expo) noexcept {
    return (value * (1.0F - expo)) + (value * value * value * expo);
}

float stick_to_command(float raw, float deadband, float expo) noexcept {
    return apply_expo(apply_deadband(clamp_unit(raw), deadband), expo);
}

float actual_rate_dps(float stick, float center_dps, float max_dps, float expo) noexcept {
    const float x = clamp_unit(stick);
    const float x5 = x * x * x * x * x;
    const float curve = std::fabs(x) * ((x5 * expo) + (x * (1.0F - expo)));
    const float above_center = std::max(0.0F, max_dps - center_dps);
    return (x * center_dps) + (above_center * curve);
}

} // namespace fc
