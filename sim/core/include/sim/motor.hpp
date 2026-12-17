#pragma once

// The motors, and the whole quad they drive.
//
// An ESC's command, 0 .. 1, sets the rotor speed it aims for. The rotor gets there with a lag, and
// in still air thrust goes as speed squared:
//   speed += (command - speed) * (1 - e^(-dt / tau))     speed as a fraction of full, 0 .. 1
//   thrust = max_thrust * speed^2
// Spinning up from a stop, the speed reaches 63 % of its target after one time constant but the
// thrust only about 40 %: real motors are slow to spool up too. The square also puts hover near
// 31 % throttle rather than 10 %, leaving the stick room either side of it.
//
// A prop pushes less when air already flows into it, as when the quad climbs. Its thrust falls in
// a straight line with that inflow u, to nothing at V0 (prop_zero_thrust_speed_mps):
//   thrust = max_thrust * speed * (speed - u / V0)
// That stops a punch-out climbing ever faster: at full throttle the quad tops out near 40 m/s.
//
// A rotor has inertia, so changing its speed takes a torque about its shaft, and the body gets the
// same torque the other way:
//   yaw torque = -spin * rotor_inertia * d(rotor speed)/dt     spin +1 clockwise, -1 anticlockwise
// A yaw demand speeds two rotors up and slows the other two, so all four turn the body the same
// way, the way the props' drag then holds it.

#include "sim/quad.hpp"

#include <fc/types.hpp>

#include <array>
#include <optional>

namespace sim {

class Motor {
public:
    // Moves the rotor speed towards `command` (clamped to 0 .. 1) over dt seconds. A time constant
    // of 0 or less means no lag.
    void update(float command, float tau_s, float dt) noexcept;

    [[nodiscard]] float speed() const noexcept;                      // 0 .. 1 of full speed
    [[nodiscard]] float thrust_n(float max_thrust_n) const noexcept; // in still air
    void stop() noexcept;

private:
    float speed_{};
};

// The thrust a motor settles at for a steady command, in still air.
[[nodiscard]] float steady_thrust_n(float command, float max_thrust_n) noexcept;

// The command on all four motors that holds the quad still in a hover.
[[nodiscard]] float hover_command(const QuadParams& p) noexcept;

// Sinking adds a little thrust, but only down to this speed: any faster and a prop flies into its
// own downwash, which the model leaves out.
inline constexpr float kVortexRingSinkMps = 3.0F;

// One prop's thrust at rotor speed `speed` (0 .. 1), with air flowing into it at inflow_mps along
// its thrust axis (negative when the quad sinks). Never negative. A prop_zero_thrust_speed_mps of
// 0 or less leaves the inflow out.
[[nodiscard]] float prop_thrust_n(float speed, float inflow_mps, const QuadParams& p) noexcept;

// The whole simulated quad: its body and its four motors, driven by motor commands.
class Quad {
public:
    Quad() = default;
    explicit Quad(const QuadParams& params) noexcept;

    // Steps the motors, then the body with their thrusts and the reaction to their changes of
    // speed, by dt seconds on `ground`. Returns the touchdown if it would have crashed a real quad.
    std::optional<HardHit> step(const fc::MotorOutputs& commands, float dt,
                                const Ground& ground = {}) noexcept;

    // Puts the quad in state `start` with its motors stopped.
    void reset(const QuadState& start = QuadState{}) noexcept;

    [[nodiscard]] const QuadState& state() const noexcept;
    // For tests and set-ups: lets the caller move the quad (put it 20 m up, say).
    [[nodiscard]] QuadState& state() noexcept;
    [[nodiscard]] const QuadParams& params() const noexcept;
    [[nodiscard]] const std::array<Motor, 4>& motors() const noexcept;
    // Each motor's thrust now, in motor order, allowing for the air flowing through its prop.
    [[nodiscard]] std::array<float, 4> thrusts_n() const noexcept;

private:
    QuadParams params_{};
    QuadState state_{};
    std::array<Motor, 4> motors_{};
};

} // namespace sim
