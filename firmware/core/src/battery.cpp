#include "fw/battery.hpp"

#include <algorithm>
#include <cmath>

namespace fw {

void BatteryMeter::add(float pin_volts) noexcept {
    if (!(pin_volts >= 0.0F) || std::isinf(pin_volts)) { // NaN fails the comparison too
        return;
    }
    const float volts = pin_volts * scale_;
    volts_ = any_ ? volts_ + ((volts - volts_) * kNewShare) : volts;
    any_ = true;
}

std::uint16_t BatteryMeter::millivolts() const noexcept {
    const float millivolts = std::round(volts_ * 1000.0F);
    return static_cast<std::uint16_t>(std::clamp(millivolts, 0.0F, 65535.0F));
}

void SupplyMeter::add(float volts) noexcept {
    const bool believed = volts >= kLeast && volts <= kMost; // false for NaN too
    if (!believed) {
        return;
    }
    volts_ = any_ ? volts_ + ((volts - volts_) * kNewShare) : volts;
    any_ = true;
}

std::optional<float> SupplyMeter::volts() const noexcept {
    return any_ ? std::optional<float>{volts_} : std::nullopt;
}

} // namespace fw
