// Runaway takeoff prevention, Betaflight's (fc/core.c, "anti-taz"). A quad whose motors are in
// the wrong places or turn the wrong ways, or whose IMU sits turned in the frame, doesn't lift off
// when it arms and the throttle comes up: it tips and races off, and every correction makes it
// worse, so the corrections grow. This disarms it then: when the rate loop's push on some axis
// has been past trigger_pid_sum for trigger_s, with the quad turning faster than a hand turns it
// on the bench. Once the quad has flown steadily for stand_down_s it stands down, until the
// controller is started again (in Betaflight, until the battery is changed), so hard flying
// never sets it off after that.
//
// One thing is ours, not Betaflight's. A sound quad answering a hard stick move pushes as hard
// as a runaway does, and yaw, the slow axis, can take longer than trigger_s to get there: a full
// yaw flick made before the guard has stood down would disarm it in the air. What tells the two
// apart is which way the quad goes. A sound quad's rate moves the way it is pushed. A runaway's
// moves the other way, which is why it runs away, or the push lands on another axis. So when
// trigger_s is up the guard looks at how far each pushed axis has turned, and which way:
//   - by answer_dps the way it was pushed: it is answering, and is let off;
//   - by against_dps the other way: a runaway, disarmed as before;
//   - hardly at all (motors still coming round, or at their limit): one more trigger_s to show
//     which it is, and only one.
#pragma once

#include "fc/pid.hpp"
#include "fc/types.hpp"

#include <array>
#include <cstdint>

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

    // When trigger_s is up, what the quad has done about the push decides it. The axes that
    // count are those pushed past trigger_pid_sum for at least half of that time, and what
    // counts for each is how far its rate moved the way it was pushed, while it was pushed that
    // hard.
    //   - Every one of them by answer_dps or more: let off. The clock starts again, and a push
    //     that goes on has to go on being answered.
    //   - Any of them by against_dps or more the other way: disarmed.
    //   - Otherwise it has hardly moved: one more trigger_s, once, at the end of which it is
    //     disarmed unless it has answered.
    // If no axis was pushed for half the time (the push went from one to another), it is
    // disarmed. With answer_dps 0 or less nothing is let off or given longer, which is
    // Betaflight's rule.
    float answer_dps{10.0F};
    float against_dps{25.0F};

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
    // What the quad has done about the push since the trigger's clock started.
    enum class Verdict : std::uint8_t {
        Answering, // turning the way it is pushed
        Unclear,   // hardly turning either way
        Runaway,   // turning the other way, or pushed on no one axis for long enough to tell
    };

    // Starts the trigger's clock, and what is kept to tell an answering quad from a runaway.
    void start_clock(Vec3 gyro_dps) noexcept;
    // Adds one step to what is kept: for each axis pushed past the trigger, the time, and how
    // far its rate moved the way of the push.
    void note_step(const std::array<PidTerms, 3>& pid, Vec3 gyro_dps, float dt) noexcept;
    // Judges the axes pushed for at least half the clock's time: see RunawayConfig::answer_dps.
    [[nodiscard]] Verdict verdict() const noexcept;

    RunawayConfig cfg_;
    bool triggering_{};
    float trigger_time_s_{};
    bool given_longer_{}; // it has had its one more trigger_s, and hasn't answered since
    // Since the trigger's clock last started, for each axis (roll, pitch, yaw): how long it was
    // pushed past the trigger, and how far its rate moved the way of the push in that time.
    std::array<float, 3> pushed_s_{};
    std::array<float, 3> answered_dps_{};
    Vec3 last_gyro_dps_{};
    float stable_time_s_{};
    bool stood_down_{};
};

} // namespace fc
