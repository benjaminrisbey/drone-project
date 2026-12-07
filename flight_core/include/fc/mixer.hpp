// The mixer (roadmap A1.5): throttle, roll, pitch and yaw demands become four motor commands.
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
// The rows match the wiki's mixer table (docs/design/mixer.md). Betaflight's own table has the
// pitch column the other way round, because there pitch + is nose down; here pitch + is nose up,
// as in AttitudeCommand.
constexpr MixerRow mixer_row(const MotorPlacement& m) noexcept {
    return {.roll = -m.right, .pitch = m.forward, .yaw = -m.spin};
}

// Throttle 0 .. 1; roll, pitch and yaw demands with no unit, where about +-1 is all the authority
// the motors have.
struct MixerInput {
    float throttle{};
    float roll{};
    float pitch{};
    float yaw{};
};

// Returns the four motor commands, each 0 .. 1, in Betaflight order.
//
// With room to spare, each motor gets throttle + its row times the demands. When a motor would
// leave 0 .. 1, attitude beats throttle, and roll and pitch beat yaw:
//  1. If roll and pitch alone would spread the motors more than 1 apart, both shrink by the same
//     factor until the spread is 1, so the quad still turns the way it was asked to, less hard.
//  2. Yaw gets whatever room is left: the largest yaw, up to the demand, that keeps every motor
//     within 1 of every other.
//  3. Throttle then moves, up or down, by the least amount that fits every motor into 0 .. 1.
// So with no roll, pitch or yaw demand every motor equals the throttle. At zero throttle a roll
// demand still lifts one side ("air mode"), which is why disarming must bypass the mixer.
MotorOutputs mix(const MixerInput& in) noexcept;

} // namespace fc
