// The mixer: throttle, roll, pitch and yaw demands become four motor commands.
#pragma once

#include "fc/quad_layout.hpp"
#include "fc/types.hpp"

namespace fc {

// How much one motor's command moves for a unit demand about each axis.
struct MixerRow {
    float roll{};
    float pitch{};
    float yaw{};
};

// A motor's row, worked out from where it sits (Forward-Right-Down body frame, thrust along -z):
//   roll  + (right side down) needs more thrust on the left       roll  = -right
//   pitch + (nose up) needs more thrust at the front              pitch = +forward
//   yaw   + (clockwise) needs more from the anticlockwise props,
//         whose drag turns the body clockwise                     yaw   = -spin
// The rows match the wiki's motor table (docs/flight-controller/1-conventions.md). Betaflight's own
// table has the pitch column the other way round, because there pitch + is nose down; here
// pitch + is nose up, as in AttitudeCommand.
constexpr MixerRow mixer_row(const MotorPlacement& m) noexcept {
    return {.roll = -m.right, .pitch = m.forward, .yaw = -m.spin};
}

// Throttle 0 .. 1; roll, pitch and yaw demands with no unit; and the idle, the lowest command any
// motor may get. A demand goes up on two motors and down on the other two, so one axis alone
// spreads them over the whole range, idle .. 1, at +-(1 - idle) / 2: about +-0.47 at the default
// idle. Past that, mix() scales it down.
struct MixerInput {
    float throttle{};
    float roll{};
    float pitch{};
    float yaw{};
    // 0 .. 1. While armed the flight controller passes Config::motor_idle, so that no motor is
    // ever told to stop in flight. 0 lets a motor go down to 0.
    float idle{};
};

// Returns the four motor commands, each idle .. 1, in Betaflight order.
//
// With room to spare, each motor gets throttle + its row times the demands. When a motor would
// leave idle .. 1, attitude beats throttle, and roll and pitch beat yaw:
//  1. If roll and pitch alone would spread the motors further apart than the range, 1 - idle,
//     both shrink by the same factor until the spread fits, so the quad still turns the way it
//     was asked to, less hard.
//  2. Yaw gets whatever room is left: the largest yaw, up to the demand, that keeps every motor
//     within the range of every other.
//  3. Throttle then moves, up or down, by the least amount that fits every motor into idle .. 1.
// So with no roll, pitch or yaw demand every motor equals the throttle, or the idle if that is
// higher. At zero throttle a roll demand still lifts one side ("air mode"), and every motor gets at
// least the idle, which is why disarming must bypass the mixer. An idle that isn't a number, or is
// below 0, counts as 0.
MotorOutputs mix(const MixerInput& in) noexcept;

} // namespace fc
