#include "fc/rc.hpp"

namespace fc {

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

} // namespace fc
