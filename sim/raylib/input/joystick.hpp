#pragma once

// Reading the radio as a joystick, with raylib: where its sticks are, and what the flight
// controller gets from them (sim_core's rc_input_from_axes, radio.hpp). Only drone_sim links this.

#include <fc/types.hpp>

#include <string>

namespace sim {

// Where the sticks are, as the radio reports them, before the deadband and expo the flight
// controller's input gets: -1 .. +1 each, the throttle too (-1 is all the way down).
struct StickPositions {
    float roll{};     // + right
    float pitch{};    // + forward
    float yaw{};      // + right
    float throttle{}; // + up
};

// One frame's reading of the radio.
struct RadioReading {
    StickPositions sticks;
    fc::RcInput rc{}; // what the flight controller gets; link_ok is false with no radio
    std::string link; // "usb", "ble" (its ExpressLRS module's Bluetooth joystick), or empty
};

// Tells raylib how to read the radio. Call it once, after the window opens.
void set_up_joystick();

// Reads the radio, or failing that the first joystick that isn't part of the laptop. With none,
// the radio link is lost.
[[nodiscard]] RadioReading read_radio();

} // namespace sim
