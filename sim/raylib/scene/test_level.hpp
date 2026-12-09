#pragma once

// The test level: a loop of six hoops (gates) near the take-off point, on the flat ground, made in
// code so it stays small. Only drone_sim builds it, but there's no raylib in here: the gates'
// triangles go into a World for the physics, and the window draws the same triangles.

#include <sim/world.hpp>

#include <fc/types.hpp>

#include <array>
#include <vector>

namespace sim {

// One gate: where its foot stands, and the way through it.
struct Gate {
    fc::Vec3 centre_m;   // on the floor, under the middle of its opening (North-East-Down)
    float heading_rad{}; // the way through, from north towards east
};

// A box in a gate's own frame: metres along the way through, to the right, and up.
struct GateBox {
    fc::Vec3 centre; // x along, y right, z up
    fc::Vec3 half;   // half its size on each of those axes
};

// A gate's frame: two posts, a top bar and a bottom bar round a 2 m x 2 m opening whose bottom
// is 0.4 m off the floor.
inline constexpr std::array<GateBox, 4> kGateBoxes{{
    {.centre = {.x = 0.0F, .y = -1.075F, .z = 1.275F},
     .half = {.x = 0.075F, .y = 0.075F, .z = 1.275F}},
    {.centre = {.x = 0.0F, .y = 1.075F, .z = 1.275F},
     .half = {.x = 0.075F, .y = 0.075F, .z = 1.275F}},
    {.centre = {.x = 0.0F, .y = 0.0F, .z = 2.475F}, .half = {.x = 0.075F, .y = 1.0F, .z = 0.075F}},
    {.centre = {.x = 0.0F, .y = 0.0F, .z = 0.325F}, .half = {.x = 0.075F, .y = 1.0F, .z = 0.075F}},
}};

// The gates: a loop of six, the first 8 m north of the pad, turning right.
[[nodiscard]] std::vector<Gate> test_level_gates();

// Every gate's boxes as triangles, for a World.
[[nodiscard]] std::vector<Triangle> gate_triangles(const std::vector<Gate>& gates);

} // namespace sim
