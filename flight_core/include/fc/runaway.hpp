// Runaway takeoff prevention, Betaflight's (fc/core.c, "anti-taz"). A quad whose motors are in
// the wrong places or turn the wrong ways, or whose IMU sits turned in the frame, doesn't lift off
// when it arms and the throttle comes up: it tips and races off, and every correction makes it
// worse, so the corrections grow. This disarms it then: when the rate loop's push on some axis
// has been past trigger_pid_sum for trigger_s, with the quad turning faster than a hand turns it
// on the bench. Once the quad has flown steadily for stand_down_s it stands down, until the
// controller is started again (in Betaflight, until the battery is changed), so hard flying
// never sets it off.
#pragma once

#include "fc/pid.hpp"
#include "fc/types.hpp"

#include <array>

namespace fc {

struct RunawayConfig {
    bool enabled{true}; // runaway_takeoff_prevention

    // What disarms: the push P + I + D, before its output limit, beyond this on any axis
    // (Betaflight's 600 of the mixer's 1000), together with a rate past trigger_rp_dps on roll
    // or pitch or trigger_yaw_dps on yaw, for this long without a break.
    float trigger_pid_sum{0.6F};
    float trigger_rp_dps{15.0F};
    float trigger_yaw_dps{50.0F};
    float trigger_s{0.075F};

    // What counts as flying steadily: the throttle at stable_throttle or more with a stick
    // (roll, pitch or yaw) at least stable_stick from the centre, or the throttle at twice
    // stable_throttle; and the push under stable_pid_sum on every axis. stand_down_s of that,
    // in all, and it stands down: half that, with the throttle at high_throttle or more.
    float stable_throttle{0.2F}; // runaway_takeoff_deactivate_throttle
    float stable_stick{0.15F};
    float stable_pid_sum{0.1F};
    float stand_down_s{0.5F}; // runaway_takeoff_deactivate_delay
    float high_throttle{0.75F};
};

class RunawayGuard {
public:
    RunawayGuard() noexcept; // with the default RunawayConfig
    explicit RunawayGuard(const RunawayConfig& cfg) noexcept;

    // At each arming: the clocks start again, but a guard that has stood down stays down.
    void on_arm() noexcept;

    // One armed step, dt seconds long: the rate loop's terms (roll, pitch, yaw), the rates it
    // measured, the throttle (0 .. 1) and the sticks (roll, pitch, yaw, each -1 .. 1). Returns true
    // if the quad must be disarmed now.
    bool update(const std::array<PidTerms, 3>& pid, Vec3 gyro_dps, float throttle, Vec3 sticks,
                float dt) noexcept;

    // Still watching: enabled, and not stood down.
    [[nodiscard]] bool watching() const noexcept;

private:
    RunawayConfig cfg_;
    bool triggering_{};
    float trigger_time_s_{};
    float stable_time_s_{};
    bool stood_down_{};
};

} // namespace fc
