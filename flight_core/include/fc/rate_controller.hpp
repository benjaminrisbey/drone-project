// The rate loop: acro mode's controller. The sticks set how fast the quad should rotate about
// each axis; three PIDs drive the measured rates there; their outputs are the mixer's roll, pitch
// and yaw demands.
#pragma once

#include "fc/pid.hpp"
#include "fc/types.hpp"

#include <array>

namespace fc {

struct RateConfig {
    // Full stick asks for this many degrees per second (roll, pitch, yaw): Betaflight's and the FPV
    // simulators' usual 670. With the radio's expo (0.7) the centre of the stick asks for about
    // 200 per second per unit of stick, so small corrections stay gentle.
    Vec3 max_rate_dps{.x = 670.0F, .y = 670.0F, .z = 670.0F};

    // Degrees per second of error in, mixer demand out. Tuned on the simulated 5-inch quad, P
    // first, then D, then I, against the step-response test (sim/tests/test_acro_loop.cpp). P
    // alone rings at any gain quick enough to be useful: the motors' 30 ms lag delays its
    // correction.
    // D has a 50 Hz low-pass on it (and the gyro a 60 Hz one): the same gains still pass, and the
    // motor commands at hover are ten times calmer than with no filtering.
    // Yaw has no D and less P. Most of a quad's quick yaw is the rotors' own inertia: speeding a
    // rotor up turns the body the other way at once, without waiting for the rotor to get there.
    // So a yaw correction is answered straight away, and D, or much more P, makes yaw oscillate
    // as soon as the commands reach the rotors a few milliseconds late, which on a real quad they
    // do (Betaflight's default has no D on yaw either). These gains hold with the rotors' inertia
    // doubled, the motors twice as quick and 4 ms of delay. I finishes the turn, since the props'
    // drag, the only yaw torque that lasts, is weak.
    PidGains roll{.kp = 0.0050F,
                  .ki = 0.0030F,
                  .kd = 0.000060F,
                  .i_limit = 0.15F,
                  .output_limit = 1.0F,
                  .d_cutoff_hz = 50.0F};
    PidGains pitch{.kp = 0.0050F,
                   .ki = 0.0030F,
                   .kd = 0.000060F,
                   .i_limit = 0.15F,
                   .output_limit = 1.0F,
                   .d_cutoff_hz = 50.0F};
    PidGains yaw{.kp = 0.0030F,
                 .ki = 0.0070F,
                 .kd = 0.0F,
                 .i_limit = 0.15F,
                 .output_limit = 1.0F,
                 .d_cutoff_hz = 50.0F};

    // Below this throttle the I terms hold still. Sitting on the ground the quad can't turn, so a
    // stick held over would wind them up and the quad would flip on take-off.
    float i_throttle_min{0.05F};
};

// Acro mode's setpoint: each stick's demand (fc::stick_demand, so pitch forward is nose down)
// times the axis's maximum rate. Degrees per second, body axes.
[[nodiscard]] Vec3 rate_setpoint_dps(const RcInput& rc, Vec3 max_rate_dps) noexcept;

class RateController {
public:
    RateController() noexcept; // with the default RateConfig
    explicit RateController(const RateConfig& cfg) noexcept;

    // Returns the mixer's roll, pitch and yaw demands (x, y, z) that drive the measured body rates
    // towards the setpoint, both in degrees per second. `throttle` decides whether the I terms
    // may integrate (see i_throttle_min).
    Vec3 update(Vec3 setpoint_dps, Vec3 measured_dps, float throttle, float dt) noexcept;

    // Forgets the I terms and the last measurements. Called while the motors are off.
    void reset() noexcept;

    // Changes the gains and limits in flight, keeping the I terms (held within the new limits).
    void set_config(const RateConfig& cfg) noexcept;

    [[nodiscard]] const RateConfig& config() const noexcept;
    // The last update's terms: roll, pitch, yaw.
    [[nodiscard]] std::array<PidTerms, 3> terms() const noexcept;

private:
    RateConfig cfg_;
    std::array<Pid, 3> pid_{};
};

} // namespace fc
