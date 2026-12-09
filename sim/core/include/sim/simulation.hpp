#pragma once

// One 1 ms step of the whole simulation: the IMU reads the quad, the flight controller turns that
// reading and the sticks into motor commands, and the quad moves. The windows and the tests all
// run this, so what the tests prove is what you fly.

#include "sim/fc_link.hpp"
#include "sim/foliage.hpp"
#include "sim/imu_model.hpp"
#include "sim/motor.hpp"
#include "sim/quad.hpp"
#include "sim/step_clock.hpp"
#include "sim/surfaces.hpp"

#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include <cstdint>
#include <optional>

namespace sim {

// Everything the simulation steps forward. `state = SimState{}` starts again: the quad on the
// ground, its motors stopped, the controller just powered up.
struct SimState {
    Quad quad;
    ImuModel imu;
    fc::FlightController controller{fc::Config{.loop_dt = kStepDt}};
    fc::ImuSample imu_sample{}; // the last sample the controller was given
    std::uint64_t time_us{};    // simulated time
    // The map's surfaces, owned by whoever loaded the map. None: only the flat ground.
    const Surfaces* surfaces{nullptr};
    // The flat ground's height, world z (down is +): 0 at the take-off point unless a map sets it.
    // Where a floor of the map's is higher, that floor is the ground.
    float ground_z_m{0.0F};
    Foliage foliage; // what leaves and bushes do to the quad
};

// Moves the simulation on by dt seconds with the sticks `rc`, flying the controller at the other
// end of `link`. Returns the hardest hit that would have crashed a real quad, if there was one.
std::optional<HardHit> step(SimState& state, FcLink& link, const fc::RcInput& rc, float dt);

// The same, flying the SimState's own controller.
std::optional<HardHit> step(SimState& state, const fc::RcInput& rc, float dt);

} // namespace sim
