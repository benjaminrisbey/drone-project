// Basic data types shared by the simulator, the firmware and the tests.
#pragma once

#include <array>
#include <cstdint>

namespace fc {

struct Vec3 {
    float x{};
    float y{};
    float z{};
};

// One reading from the gyro and accelerometer.
struct ImuSample {
    Vec3 gyro_dps;        // body rotation rates, degrees per second
    Vec3 accel_g;         // specific force, in g
    std::uint32_t t_us{}; // time the sample was taken, microseconds
};

enum class Mode : std::uint8_t {
    Acro,  // sticks set rotation rate
    Angle, // sticks set tilt angle; self-levelling
};

// Pilot input, already decoded from the radio link.
struct RcInput {
    float roll{};     // -1 .. +1
    float pitch{};    // -1 .. +1
    float yaw{};      // -1 .. +1
    float throttle{}; //  0 .. 1
    bool arm_switch{};
    bool rth_switch{};
    Mode mode{Mode::Angle};
    bool link_ok{};
};

// Normalised motor commands, 0 .. 1 each (0 stops the motor), in Betaflight motor order
// (1 rear right, 2 front right, 3 rear left, 4 front left).
struct MotorOutputs {
    std::array<float, 4> m{};
};

} // namespace fc
