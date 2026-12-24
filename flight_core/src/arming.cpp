#include "fc/arming.hpp"

namespace fc {

const char* to_string(ArmState state) noexcept {
    switch (state) {
    case ArmState::Disarmed:
        return "disarmed";
    case ArmState::Armed:
        return "armed";
    case ArmState::Failsafe:
        return "FAILSAFE";
    }
    return "?";
}

const char* to_string(ArmBlock block) noexcept {
    switch (block) {
    case ArmBlock::None:
        return "";
    case ArmBlock::NoLink:
        return "no radio link";
    case ArmBlock::NotCalibrated:
        return "calibrating the gyro: keep still";
    case ArmBlock::SwitchOff:
        return "ARM on, throttle down, to arm";
    case ArmBlock::SwitchNotCycled:
        return "ARM was already on: switch it off, then on";
    case ArmBlock::ThrottleHigh:
        return "throttle down, then switch ARM off and on";
    case ArmBlock::Tilted:
        return "tilted: set it down level";
    case ArmBlock::SensorFault:
        return "the IMU's readings are failing";
    case ArmBlock::RunawayTakeoff:
        return "runaway takeoff: switch ARM off";
    }
    return "?";
}

Arming::Arming() noexcept : Arming(ArmingConfig{}) {}

Arming::Arming(const ArmingConfig& cfg) noexcept : cfg_(cfg) {}

ArmBlock Arming::block_for(const RcInput& rc, bool ready, bool sensor_ok,
                           bool level) const noexcept {
    if (!rc.link_ok) {
        return ArmBlock::NoLink;
    }
    if (runaway_) {
        return ArmBlock::RunawayTakeoff;
    }
    // The sensor before the calibration: a calibration can't finish without good readings, so a
    // sensor that never gives one would read "calibrating" for ever, and keeping the quad still,
    // which is what that asks for, would never put it right.
    if (!sensor_ok) {
        return ArmBlock::SensorFault;
    }
    if (!ready) {
        return ArmBlock::NotCalibrated;
    }
    if (!level) {
        return ArmBlock::Tilted;
    }
    if (!rc.arm_switch) {
        return ArmBlock::SwitchOff;
    }
    // The throttle before the switch: ARM is cycled once the throttle is down, so ask for it first.
    // (`!(a < b)` is also true for a throttle that isn't a number: that isn't down.)
    if (!(rc.throttle < cfg_.throttle_low)) {
        return ArmBlock::ThrottleHigh;
    }
    if (!switch_seen_off_) {
        return ArmBlock::SwitchNotCycled;
    }
    return ArmBlock::None;
}

void Arming::disarm(bool switch_seen_off) noexcept {
    state_ = ArmState::Disarmed;
    failsafe_time_s_ = 0.0F;
    switch_seen_off_ = switch_seen_off;
}

ArmState Arming::update(const RcInput& rc, bool ready, float dt, float tilt_deg,
                        bool sensor_ok) noexcept {
    const bool level = tilt_deg <= cfg_.max_tilt_deg; // false for NaN too
    switch (state_) {
    case ArmState::Disarmed:
        if (!rc.link_ok) {
            switch_seen_off_ = false; // the switch can't be watched without the link
        } else if (!rc.arm_switch) {
            switch_seen_off_ = true;
            runaway_ = false;
        }
        if (block_for(rc, ready, sensor_ok, level) == ArmBlock::None) {
            state_ = ArmState::Armed;
            switch_seen_off_ = false; // the next arming needs the switch cycled again
        } else if (rc.arm_switch) {
            switch_seen_off_ = false; // a flip that can't arm doesn't count: it must be made again
        }
        break;

    case ArmState::Armed:
        if (!rc.link_ok) {
            state_ = ArmState::Failsafe;
            failsafe_time_s_ = 0.0F;
        } else if (!rc.arm_switch) {
            disarm(true);
        }
        break;

    case ArmState::Failsafe:
        failsafe_time_s_ += dt;
        if (rc.link_ok) {
            if (rc.arm_switch && failsafe_time_s_ < cfg_.failsafe_hold_s) {
                state_ = ArmState::Armed;
                failsafe_time_s_ = 0.0F;
            } else {
                disarm(!rc.arm_switch); // a switch still on must be cycled
            }
        } else if (failsafe_time_s_ >= cfg_.failsafe_hold_s) {
            disarm(false); // the switch must be seen off before arming again
        }
        break;
    }
    block_ = state_ == ArmState::Disarmed ? block_for(rc, ready, sensor_ok, level) : ArmBlock::None;
    return state_;
}

ArmState Arming::state() const noexcept {
    return state_;
}

ArmBlock Arming::blocked_by() const noexcept {
    return block_;
}

float Arming::failsafe_time_s() const noexcept {
    return failsafe_time_s_;
}

void Arming::disarm_runaway() noexcept {
    disarm(false);
    runaway_ = true;
    block_ = ArmBlock::RunawayTakeoff;
}

} // namespace fc
