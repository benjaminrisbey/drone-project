// The lost-model finder: Betaflight's DShot beacon (io/beeper.c), for a quad with no buzzer.
// With the radio link lost and the quad disarmed, every motor's ESC beeps, about twice a second,
// so a quad down in long grass can be found by ear: after a crash, disarm, switch the radio off
// and follow the beeping. Each beep is one frame of DShot's "beacon 1" command to all four motors
// (proto::kDshotBeacon1), in place of that step's "stop".
//
// As in Betaflight, there is no beep while a tool talks over the settings link, which on the bench
// would mean beeping at the desk; nor in the first seconds after power-up or after disarming;
// nor, of course, with the motors running.
#pragma once

#include <cstdint>

namespace fw {

class DshotBeacon {
public:
    // At most one beep in this long, to leave the ESC time for its tone
    // (DSHOT_BEACON_MODE_INTERVAL_US).
    static constexpr std::uint32_t kEveryMs = 450;
    // None until this long after the motors last ran, so a beep never mixes with arming or
    // disarming (DSHOT_BEACON_GUARD_DELAY_US).
    static constexpr std::uint32_t kAfterMotorsMs = 1200;
    // None until this long after start-up, before which a link not yet up isn't lost: when
    // Betaflight's failsafe starts watching (FAILSAFE_POWER_ON_DELAY_US).
    static constexpr std::uint32_t kAfterStartMs = 5000;

    // Call once a control step, at now_ms since start-up. True if this step's frame is to be the
    // beacon: disarmed, the link down, no tool talking (nor a motor's direction being sent), and
    // the waits above over.
    [[nodiscard]] bool due(std::uint32_t now_ms, bool disarmed, bool link_ok,
                           bool tool_talking) noexcept;

private:
    bool motors_ran_{};
    std::uint32_t motors_ms_{}; // when the motors last ran
    bool beeped_{};
    std::uint32_t beep_ms_{}; // when the last beep went
};

} // namespace fw
