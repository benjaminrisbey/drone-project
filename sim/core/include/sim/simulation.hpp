#pragma once

// One step (kStepDt, 125 us) of the whole simulation: the IMU reads the quad, the flight controller
// turns that reading and the sticks into motor commands, and the quad moves. The windows and the
// tests all run this, so what the tests prove is what you fly.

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

// The flight controller's settings for the simulation's step: the defaults, at kStepDt.
[[nodiscard]] inline fc::Config controller_config() noexcept {
    fc::Config cfg;
    cfg.loop_dt = kStepDt;
    cfg.calibration.samples = static_cast<std::uint32_t>(kStepHz);
    return cfg;
}

// How many frames a second the simulation's radio sends unless told otherwise: a common rate
// for the radio links quads are flown with (ExpressLRS and Crossfire both have a 150 Hz mode).
inline constexpr float kRadioHz = 150.0F;

// Everything the simulation steps forward. `state = SimState{}` starts again: the quad on the
// ground, its motors stopped, the controller just powered up.
struct SimState {
    Quad quad;
    ImuModel imu;
    // Set up as the firmware sets its own up: told the step, and how many gyro readings make
    // the second its calibration averages.
    fc::FlightController controller{controller_config()};
    fc::ImuSample imu_sample{}; // the last sample the controller was given
    std::uint64_t time_us{};    // simulated time
    // The radio: step() counts a new frame (fc::RcInput::frame) radio_hz times a second of
    // simulated time, and the controller takes the sticks in at each, as it does a real radio's.
    // Between frames the sticks it flies on are the last frame's; the switches and the link
    // reach it at once. 0: step() passes the caller's own count on, for a caller that knows
    // when its sticks were read (a window counts the frames it draws).
    float radio_hz{kRadioHz};
    fc::RcInput rc_sent{}; // what the controller was last given: the sticks, with their count
    // The map's surfaces, owned by whoever loaded the map. None: only the flat ground.
    const Surfaces* surfaces{nullptr};
    // The flat ground's height, world z (down is +): 0 at the take-off point unless a map sets it.
    // Where a floor of the map's is higher, that floor is the ground.
    float ground_z_m{0.0F};
    Foliage foliage; // what leaves and bushes do to the quad
};

// Moves the simulation on by dt seconds with the sticks `rc`, sent by the simulation's radio
// (SimState::radio_hz), flying the controller at the other end of `link`. Returns the hardest
// hit that would have crashed a real quad, if there was one.
std::optional<HardHit> step(SimState& state, FcLink& link, const fc::RcInput& rc, float dt);

// The same, flying the SimState's own controller.
std::optional<HardHit> step(SimState& state, const fc::RcInput& rc, float dt);

} // namespace sim
