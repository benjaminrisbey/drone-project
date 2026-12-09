#pragma once

// Leaves, twigs and bushes: what the quad pushes through instead of hitting, as games fake their
// foliage. They slow and shake the quad but never stop it. How thick they are round the quad comes
// from the surfaces (Surfaces::foliage), so a map without plants, like the raylib window's, never
// feels them.
//
// In foliage d thick (0 .. 1), after each physics step:
//   - A drag slows the quad: dv/dt = -drag_per_s d v. Flown straight through, the quad loses
//     drag_per_s d m/s for each metre, whatever its speed. The accelerometer feels it.
//   - A random twist shakes the quad, mostly in roll and pitch, harder the thicker the foliage and
//     the faster the quad. It wanders smoothly from one twist to the next, so the controller sees
//     a wobble it can fight rather than a buzz its D term amplifies. The same flight shakes the
//     same way every time.
// A quad resting on the ground is left alone.

#include "sim/quad.hpp"
#include "sim/random.hpp"
#include "sim/surfaces.hpp"

#include <fc/types.hpp>

#include <cstdint>

namespace sim {

struct FoliageParams {
    // The share of its speed the thickest foliage (1) takes off the quad each second, which is
    // also the m/s it loses for each metre. 2 takes 4 m/s off a quad crossing 2 m of the thickest
    // leaves: felt, but pushed through.
    float drag_per_s{2.0F};
    // How hard the thickest foliage shakes the quad about roll and pitch: the twist's standard
    // deviation, in rad/s^2 for each m/s of speed. 10 tips a quad crossing a crown at 6 to 9 m/s by
    // about a degree each way: the view shakes, but the quad holds its line. Much more and the
    // props, fighting it, lift the quad.
    float shake_rps2_per_mps{10.0F};
    // The yaw twist, as a share of that. Small, because the props have little authority in yaw:
    // holding the heading against more would lift the quad too.
    float shake_yaw_share{0.1F};
    float shake_time_s{0.05F}; // how long a twist lasts before the next takes over
};

class Foliage {
public:
    Foliage() noexcept; // the default params, seed 1
    // The same seed shakes the same way.
    explicit Foliage(const FoliageParams& params, std::uint64_t seed = 1) noexcept;

    // After a physics step of dt seconds: slows and shakes the quad if it's in foliage. Nothing
    // with no surfaces.
    void push_through(QuadState& s, const Surfaces* surfaces, float dt);

    [[nodiscard]] const FoliageParams& params() const noexcept;
    // The twist the foliage gives the quad now (body frame, rad/s^2).
    [[nodiscard]] fc::Vec3 twist_rps2() const noexcept;

private:
    FoliageParams params_;
    Random random_;
    fc::Vec3 twist_rps2_{};
};

} // namespace sim
