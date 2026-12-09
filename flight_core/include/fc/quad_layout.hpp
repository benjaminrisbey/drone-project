// Where the four motors sit and which way their props turn: the one table both the simulator
// (motor positions, yaw torques) and the mixer (A1.5) are built from, so they can never disagree.
#pragma once

#include <array>

namespace fc {

// One motor. Quad X, so every motor sits at 45 degrees: `forward` and `right` are +1 or -1, and
// the simulator scales them by arm length / sqrt 2.
struct MotorPlacement {
    float forward{}; // +1 front, -1 rear
    float right{};   // +1 right, -1 left
    float spin{};    // +1 clockwise seen from above, -1 anticlockwise
};

// Betaflight's motor order, with its default "props in" directions: the front props sweep
// inwards over the frame.
inline constexpr std::array<MotorPlacement, 4> kQuadX{{
    {.forward = -1.0F, .right = +1.0F, .spin = +1.0F}, // motor 1: rear right, clockwise
    {.forward = +1.0F, .right = +1.0F, .spin = -1.0F}, // motor 2: front right, anticlockwise
    {.forward = -1.0F, .right = -1.0F, .spin = -1.0F}, // motor 3: rear left, anticlockwise
    {.forward = +1.0F, .right = -1.0F, .spin = +1.0F}, // motor 4: front left, clockwise
}};

} // namespace fc
