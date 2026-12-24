#pragma once

// The simulated quad's body: how thrust, drag and gravity move it, and what happens when it
// touches the ground or hits something.
//
// World frame North-East-Down (z points down, so height is -position_m.z); body frame
// Forward-Right-Down. Each step works out
//   m dv/dt = R ((0, 0, -sum T) + D) + m g      R turns body into world
//   J dw/dt = tau - w x J w                     tau from the motors' thrust, the props' drag
//                                               and the rotors' changes of speed
// with D the air drag, for the velocity in body axes v_b:
//   D = -1/2 rho |v_b| (CdA_x v_bx, CdA_y v_by, CdA_z v_bz) - k_r sqrt(sum T / W) (v_bx, v_by, 0)
// The first part is the frame's own drag, which grows with speed squared and limits a fast quad.
// The second is the props' drag against sideways motion, which grows with rotor speed and slows a
// slow quad. Velocity and rate are stepped first, then position and attitude from the new values
// (semi-implicit Euler), which stays steadier than plain Euler.

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/types.hpp>

#include <array>
#include <cstddef>
#include <optional>

namespace sim {

inline constexpr float kStandardGravity = 9.80665F; // m/s^2: one g
inline constexpr float kAirDensityKgpm3 = 1.225F;   // at sea level, 15 C

// Our drone: a 5-inch quad on 6S. The numbers are estimates from its parts list (Source One V6
// frame, Emax RSIII 2207 1800KV motors, 5-inch three-blade props, a 1350 mAh 6S battery). Weigh
// the built quad and read its hover throttle from a Betaflight log to correct them.
struct QuadParams {
    float mass_kg{0.59F};
    fc::Vec3 inertia_kgm2{.x = 0.003F, .y = 0.003F, .z = 0.005F}; // about body x, y and z
    float arm_length_m{0.11F};                                    // centre to each motor
    float max_thrust_n{14.7F};             // one motor at full command, in still air: about 1.5 kg
    float yaw_torque_per_thrust_m{0.016F}; // a prop's drag torque per newton of its thrust
    // Drag coefficient times area along each body axis (front, side, top): the frame, battery and
    // motors seen from that side. The props' part is in their thrust.
    fc::Vec3 drag_area_m2{.x = 0.0065F, .y = 0.008F, .z = 0.015F};
    float rotor_drag_ns_per_m{0.2F}; // the props' drag against sideways motion, at hover thrust
    float motor_tau_s{0.030F};       // time constant of the rotors' speed
    // One rotor's moment of inertia about its shaft, bell and prop together: about 2e-6 for a
    // 2207's bell and 4e-6 for a 5-inch three-blade prop. Speeding a rotor up turns the body the
    // other way about yaw, and at once, where the prop's drag waits for the rotor to get there:
    // above about 1 Hz this is most of the quad's yaw.
    float rotor_inertia_kgm2{6.0e-6F};
    // The speed of the air into a prop at full speed that leaves it no thrust: about 1.2 times the
    // prop's pitch speed.
    float prop_zero_thrust_speed_mps{60.0F};
    // The rotors' full speed: a 5 x 4.3-inch prop's pitch speed (50 m/s) over its pitch (109 mm).
    // For drawing the props, and for the rotors' reaction (rotor_inertia_kgm2); the thrust only
    // uses fractions of it.
    float full_rotor_speed_rpm{27500.0F};
};

// The simulated quad never crashes: it bounces off whatever it hits. A hit would have crashed a
// real quad (HardHit) when it's faster than this, or when the quad touches down tilted more than
// this.
inline constexpr float kHardHitSpeedMps = 3.0F;
inline constexpr float kHardLandingTiltRad = fc::deg_to_rad(45.0F);

// The bounce is lenient, as in other FPV sims, so the pilot flies on.
inline constexpr float kRestitution = 0.3F; // the share of the speed into a surface that comes back
// Faster than this into a surface is a hit: it bounces the quad and turns it. Slower is a touch:
// the quad stops against the surface, so it can rest against a wall or sit on a roof without
// jittering.
inline constexpr float kReboundMinMps = 0.5F;
// Scraping along a surface, friction pushes back at most this times as hard as the surface does.
inline constexpr float kFriction = 0.5F;
// The fastest a hit can set the quad turning, about 57 degrees a second. A 5-inch quad is light for
// its size, so without a limit one scrape would set it spinning.
inline constexpr float kMaxHitSpinRps = 1.0F;
// While the quad touches something, its turning dies away with this time constant: it can't roll
// or spin where it rests.
inline constexpr float kTouchSpinDecayS = 0.1F;

// What the quad stands on: the flat ground, or a floor of the map's higher up.
struct Ground {
    float z_m{0.0F}; // the height the quad's centre stands at, world z (down is +)
    fc::Vec3 normal{.x = 0.0F, .y = 0.0F, .z = -1.0F}; // its way out: straight up, unless it slopes
    bool floor{false};                                 // a floor of the map's, not the flat ground
};

struct QuadState {
    fc::Vec3 position_m{}; // world, from the take-off point
    // What position_m was too coarse to take of the movement so far: move() keeps it here and
    // adds it to the next movement. Far from the take-off point one step's movement is less than
    // the smallest change a float can show there, and without this a slow quad didn't move.
    // Always under half of that smallest change, so it never matters to where the quad is: the
    // ground and the map place the quad by position_m alone.
    fc::Vec3 position_carry_m{};
    fc::Vec3 velocity_mps{}; // world
    fc::Quat attitude{};     // body to world
    fc::Vec3 rate_rps{};     // body angular velocity
    // What a perfect accelerometer reads, in the body frame: every force but gravity, over the
    // mass. At rest on the ground that's 1 g up, along body -z.
    fc::Vec3 specific_force_mps2{.x = 0.0F, .y = 0.0F, .z = -kStandardGravity};
    bool on_ground{true}; // resting on the ground, where a new quad starts
};

// A hit that would have crashed a real quad. The simulated one bounced off and flew on.
struct HardHit {
    enum class What : unsigned char {
        Ground,  // the flat ground
        Floor,   // a floor of the map's
        Surface, // anything else of the map's: a wall or a gate, say
    };
    What what{What::Ground};
    float speed_mps{}; // into what it hit
    float tilt_rad{};  // from level, touching down on the ground or a floor; 0 for a surface
};

// The hit, if it's hard: faster than kHardHitSpeedMps, or tilted more than kHardLandingTiltRad.
[[nodiscard]] std::optional<HardHit> hard_hit(HardHit::What what, float speed_mps,
                                              float tilt_rad = 0.0F) noexcept;

// How far over its limits a hit is: above 1 for a hard hit.
[[nodiscard]] float severity(const HardHit& hit) noexcept;

// The harder of two hits, either of which may be none.
[[nodiscard]] std::optional<HardHit> harder(const std::optional<HardHit>& a,
                                            const std::optional<HardHit>& b) noexcept;

[[nodiscard]] float weight_n(const QuadParams& p) noexcept;

// Each motor's share of the weight.
[[nodiscard]] float hover_thrust_n(const QuadParams& p) noexcept;

// Where motor `motor` (0 .. 3, in motor order) sits in the body frame.
[[nodiscard]] fc::Vec3 motor_position_m(const QuadParams& p, std::size_t motor) noexcept;

// Moves the quad by `by_m`, keeping for the next move the part of it that position_m is too
// coarse to take (QuadState::position_carry_m). Everything that moves the quad a little at a
// time goes through this.
void move(QuadState& s, fc::Vec3 by_m) noexcept;

// One push from a surface the quad touches, within a step of dt seconds. `normal` is the surface's
// way out (world frame, towards the quad) and lever_m how far from the quad's centre it touches.
// The push stops the motion into the surface, slows the slide along it with friction and damps the
// quad's turning. A hit, faster than kReboundMinMps, also bounces the quad back and turns it, up to
// kMaxHitSpinRps. The accelerometer feels it all. A quad moving away is left alone.
void bounce(QuadState& s, const QuadParams& p, fc::Vec3 normal, float lever_m, float dt) noexcept;

// Moves the body on by dt seconds, each motor pushing thrust_n[i] newtons along body -z (a negative
// thrust counts as 0), with yaw_torque_nm more about body z: the rotors' reaction, which Quad
// works out. While the motors can't lift it, the quad rests level on `ground`; coming down faster
// than kReboundMinMps, it bounces. Returns the touchdown if it would have crashed a real quad.
std::optional<HardHit> step_body(QuadState& s, const QuadParams& p,
                                 const std::array<float, 4>& thrust_n, float dt,
                                 const Ground& ground = {}, float yaw_torque_nm = 0.0F) noexcept;

} // namespace sim
