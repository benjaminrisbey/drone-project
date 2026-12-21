#pragma once

// Runs the simulation for a window: the raylib window or Unreal. Each frame the window hands over
// how long the frame took, the sticks and the keys pressed. The runner runs the steps that time
// paid for (kStepDt each) and hands back a SimSnapshot to draw. Windows only read snapshots, never
// the SimState, so the steps could later run on a thread of their own without the windows changing.

#include "sim/fc_link.hpp"
#include "sim/quad.hpp"
#include "sim/simulation.hpp"
#include "sim/step_clock.hpp"
#include "sim/surfaces.hpp"
#include "sim/world.hpp"

#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include <array>
#include <cstdint>
#include <optional>

namespace sim {

// The keys a window passes on, each true in the frame it was pressed.
struct SimCommands {
    bool reset{};        // start again: the quad back on the pad, disarmed
    bool toggle_pause{}; // pause, or carry on
};

// What happened during a frame's steps.
struct SimEvents {
    std::optional<HardHit> hard_hit; // the hardest hit that would have crashed a real quad
    bool left_map{};                 // it flew past the map's edge and was put back on the pad
};

// The simulation as a window sees it: everything there is to draw and show.
struct SimSnapshot {
    QuadState quad{};                    // where the quad is and how it's moving
    std::array<float, 4> rotor_speeds{}; // each rotor's speed, 0 .. 1 of full, in motor order
    std::array<float, 4> thrusts_n{};    // each motor's thrust
    fc::ImuSample imu{};                 // the IMU sample the controller was given
    fc::RcInput sticks{};                // the sticks it was given
    fc::State controller{};              // what it saw and decided
    std::uint64_t time_us{};             // simulated time since the last reset
    int total_steps{};                   // steps run since the last reset
    int steps{};                         // steps run this frame
    bool paused{};
    bool noise_on{}; // the IMU's noise
    SimEvents events{};
};

class SimRunner {
public:
    SimRunner() = default;
    ~SimRunner() = default;
    // The link holds on to the SimState's controller, so a runner stays where it was made.
    SimRunner(const SimRunner&) = delete;
    SimRunner& operator=(const SimRunner&) = delete;
    SimRunner(SimRunner&&) = delete;
    SimRunner& operator=(SimRunner&&) = delete;

    // Runs one frame, frame_time_s seconds long: carries out `commands` (pause, then reset), runs
    // the steps the frame paid for with the sticks `rc` (at most a quarter of a second's worth),
    // and puts a quad that has left the map back on the pad.
    SimSnapshot advance(float frame_time_s, const fc::RcInput& rc, const SimCommands& commands);

    // The simulation as it is now.
    [[nodiscard]] SimSnapshot snapshot() const;

    // The map's surfaces, owned by the caller. None: only the flat ground.
    void set_surfaces(const Surfaces* surfaces) noexcept;
    // The map's edges, in metres from the pad. None: no edges.
    void set_bounds(std::optional<Bounds> bounds) noexcept;
    // The flat ground's height, world z (metres down from the pad): 0 unless set.
    void set_ground_z(float z_m) noexcept;

    // Settings. A reset keeps them, and the map.
    void set_noise_enabled(bool on) noexcept;
    [[nodiscard]] const fc::Config& config() const;
    void set_config(const fc::Config& cfg);
    [[nodiscard]] const QuadParams& quad_params() const noexcept;

private:
    // Starts again: the quad on the pad, the controller powered up afresh, the clock emptied.
    void reset();

    SimState state_;
    StepClock clock_;
    InProcessLink link_{state_.controller};
    std::optional<Bounds> bounds_;
    fc::RcInput sticks_{};   // this frame's
    std::uint32_t frames_{}; // how many times the sticks have been handed over
};

} // namespace sim
