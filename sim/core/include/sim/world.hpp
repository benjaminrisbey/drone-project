#pragma once

// A map made of triangles, handed over by whoever loads it, and the quad's collisions with any
// Surfaces. As in other FPV sims, the quad bounces off what it hits and flies on, and can rest
// against a wall or sit on a roof.
//
// Triangles lying flat at ground level are left out: the ground is the quad's body's own business
// (quad.hpp).

#include "sim/quad.hpp"
#include "sim/surfaces.hpp"

#include <fc/types.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <vector>

namespace sim {

// The quad as the map sees it: a ball round its centre, props included.
inline constexpr float kQuadRadiusM = 0.15F;

// A surface, in the world frame, in metres.
struct Triangle {
    fc::Vec3 a;
    fc::Vec3 b;
    fc::Vec3 c;
};

// Whether triangle t has a face: not two corners the same, nor all three in a line.
[[nodiscard]] bool has_area(const Triangle& t) noexcept;

// The point of triangle t nearest to p. A triangle with no area is the line or the point it is.
[[nodiscard]] fc::Vec3 closest_point(const Triangle& t, fc::Vec3 p) noexcept;

class World : public Surfaces {
public:
    World() = default; // nothing to hit

    // The map's triangles, less those lying flat within 1 cm of the ground and those with no
    // area. cell_m is the size of the grid that lets each step test only the triangles near the
    // quad.
    explicit World(const std::vector<Triangle>& triangles, float cell_m = 2.0F);

    [[nodiscard]] bool empty() const noexcept;
    [[nodiscard]] std::size_t size() const noexcept; // the triangles kept

    [[nodiscard]] std::optional<Contact> deepest_contact(fc::Vec3 centre,
                                                         float radius_m) const override;

private:
    [[nodiscard]] int cell_of(float metres) const noexcept;

    std::vector<Triangle> triangles_;
    float cell_m_{2.0F};
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells_;
};

// How far into a surface collide() leaves the quad. Pushed all the way out it would be exactly
// touching, which the next step can't tell from not touching: a quad sitting on a roof then fell
// until its position could show the fall, 25 steps of it 100 m up, and landed again with 25
// steps' worth of speed, a jolt of 25 g on the accelerometer, over and over. Left a little way
// in, it is still touching at the next step, and the roof holds it up every step: a steady 1 g.
// Half a millimetre is more than the smallest change a position can show out to 8 km from the
// take-off point.
inline constexpr float kContactSlopM = 0.0005F;

// After a physics step: pushes the quad, a ball of radius_m, back out of any surface it has moved
// into, to kContactSlopM short of just touching, and bounces it off (bounce()). The push is a
// force, so the accelerometer feels it: sitting on a roof it reads 1 g, as on the ground. Returns
// the hardest hit that would have crashed a real quad, if any.
std::optional<HardHit> collide(QuadState& s, const QuadParams& p, const Surfaces& surfaces,
                               float dt, float radius_m = kQuadRadiusM);

// A map's edges, in metres from the take-off point. Flying past them leaves the map.
struct Bounds {
    float north_min_m{};
    float north_max_m{};
    float east_min_m{};
    float east_max_m{};
};

// Whether `position` is inside the edges (on one counts), at any height.
[[nodiscard]] bool within(const Bounds& b, fc::Vec3 position) noexcept;

// The north and east extent of all the triangles' corners: a map's edges. All zero for none.
[[nodiscard]] Bounds bounds_of(std::span<const Triangle> triangles) noexcept;

} // namespace sim
