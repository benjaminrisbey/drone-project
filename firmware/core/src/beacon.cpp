#include "fw/beacon.hpp"

namespace fw {

bool DshotBeacon::due(std::uint32_t now_ms, bool disarmed, bool link_ok,
                      bool tool_talking) noexcept {
    if (!disarmed) {
        motors_ran_ = true;
        motors_ms_ = now_ms;
        return false;
    }
    if (link_ok || tool_talking || now_ms < kAfterStartMs) {
        return false;
    }
    if (motors_ran_ && now_ms - motors_ms_ < kAfterMotorsMs) {
        return false;
    }
    if (beeped_ && now_ms - beep_ms_ < kEveryMs) {
        return false;
    }
    beeped_ = true;
    beep_ms_ = now_ms;
    return true;
}

} // namespace fw
