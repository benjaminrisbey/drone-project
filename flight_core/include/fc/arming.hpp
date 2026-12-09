// Arming and failsafe: the motors spin only on purpose, and stop when the radio link is lost
// (docs/flight-controller/4-arming-and-failsafe.md).
#pragma once

#include "fc/types.hpp"

#include <cstdint>

namespace fc {

enum class ArmState : std::uint8_t {
    Disarmed, // motors off, controllers reset
    Armed,    // flying on the pilot's sticks
    Failsafe, // the link is lost: level on the last good throttle, then motors off
};

// What keeps a disarmed quad from arming right now.
enum class ArmBlock : std::uint8_t {
    None,            // armed, or in failsafe
    NoLink,          // the radio link is down
    NotCalibrated,   // the gyro is still calibrating
    SwitchOff,       // nothing wrong: flip ARM on (with the throttle down) to arm
    ThrottleHigh,    // ARM is on, but the throttle must be down to arm
    SwitchNotCycled, // ARM on, but not turned on while all else was ready: turn it off first
};

[[nodiscard]] const char* to_string(ArmState state) noexcept;
[[nodiscard]] const char* to_string(ArmBlock block) noexcept;

struct ArmingConfig {
    float throttle_low{0.05F};   // arming needs the throttle below this
    float failsafe_hold_s{1.0F}; // how long failsafe flies on, levelling, before cutting the motors
};

// The transitions, checked on every update:
//   Disarmed -> Armed     the link is up, ARM is on, the throttle is below throttle_low, `ready`
//                         (the gyro is calibrated), and ARM has been seen *off* since the last
//                         disarm, so a switch already on at power-up, or left on through a
//                         failsafe, never arms until it is cycled. A flip that can't arm (the
//                         throttle up, the gyro calibrating, no link) doesn't count either, and
//                         nor does an "off" seen before the link dropped: ARM must be flipped
//                         again once nothing else blocks it, so the quad never arms by itself
//                         later (Betaflight's ARMSWITCH and NOT_DISARMED flags do the same).
//   Armed    -> Disarmed  ARM off. At once, at any throttle.
//   Armed    -> Failsafe  the link is lost.
//   Failsafe -> Armed     the link is back within failsafe_hold_s, ARM still on.
//   Failsafe -> Disarmed  the link is back with ARM off; or failsafe_hold_s has passed.
// While the link is down the switch and sticks are not trusted (the receiver's values are stale),
// so a lost link never arms or disarms anything by itself, except through failsafe.
class Arming {
public:
    Arming() noexcept;
    explicit Arming(const ArmingConfig& cfg) noexcept;

    // `ready` is true once the gyro is calibrated. Returns the new state.
    ArmState update(const RcInput& rc, bool ready, float dt) noexcept;

    [[nodiscard]] ArmState state() const noexcept;
    // While disarmed, what is stopping it arming (None otherwise).
    [[nodiscard]] ArmBlock blocked_by() const noexcept;
    // Seconds spent in failsafe so far (0 outside it).
    [[nodiscard]] float failsafe_time_s() const noexcept;

private:
    void disarm(bool switch_seen_off) noexcept;
    [[nodiscard]] ArmBlock block_for(const RcInput& rc, bool ready) const noexcept;

    ArmingConfig cfg_;
    ArmState state_{ArmState::Disarmed};
    ArmBlock block_{ArmBlock::NoLink};
    float failsafe_time_s_{};
    bool switch_seen_off_{};
};

} // namespace fc
