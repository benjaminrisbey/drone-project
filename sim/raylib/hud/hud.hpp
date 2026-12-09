#pragma once

// Everything drawn over the 3D view. Only drone_sim links this.
//   down the left  the numbers, in boxes by type (numbers.hpp)
//   bottom middle  the sticks (sticks.hpp)
//   bottom left    the keys

#include "input/joystick.hpp"

#include <sim/quad.hpp>
#include <sim/sim_runner.hpp>

#include <optional>
#include <string>

namespace sim::hud {

// What the HUD shows this frame: the snapshot, and what the window adds to it.
struct Input {
    const SimSnapshot* sim{};
    StickPositions sticks;
    std::string radio;          // "usb" or "ble"; empty with no radio
    std::optional<HardHit> hit; // a hit that would have crashed a real quad, while it's shown
    float loop_hz{};            // steps run per second of real time
    int fps{};
};

void draw(const Input& in);

} // namespace sim::hud
