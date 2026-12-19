// The rate loop: acro mode's controller. The sticks set how fast the quad should rotate about
// each axis; three PIDs drive the measured rates there; their outputs are the mixer's roll, pitch
// and yaw demands.
#pragma once

#include "fc/pid.hpp"
#include "fc/types.hpp"

#include <array>

namespace fc {

struct RateConfig {
    // The sticks' rates, as Betaflight's "Actual" rates (fc::actual_rate_dps), each roll, pitch,
    // yaw: full stick asks for max_rate_dps, the centre of the stick for center_dps per unit of
    // stick, and expo pushes the rise between them out towards the ends. Betaflight's defaults:
    // 670, 70 and 0, so a quarter stick asks for 55 deg/s and half for 185. Angle mode reads the
    // sticks through the same curve, as Betaflight's does.
    Vec3 max_rate_dps{.x = 670.0F, .y = 670.0F, .z = 670.0F};
    Vec3 center_dps{.x = 70.0F, .y = 70.0F, .z = 70.0F};
    Vec3 expo{};

    // Degrees per second of error in, mixer demand out. Tuned on the simulated 5-inch quad
    // against the step-response test (sim/tests/test_acro_loop.cpp), and then against two things
    // that simulator is kind about:
    //   - delay: it has none but the rotors' lag, and a real quad's commands reach its rotors a
    //     few milliseconds late (the gyro chip's own filter, the ESC);
    //   - its numbers, which are estimates from a parts list, and its hover: thrust goes as rotor
    //     speed squared, so the same demand turns the quad harder the more throttle there is,
    //     3.2 times harder at full throttle than in the hover.
    // Roll and pitch hold in a hover with the commands 4 ms late, on our quad and on one whose
    // motors are twice as quick and whose frame is twice as easy to turn; on ours at full
    // throttle with 3 ms; and on the quick one at 60 % throttle with 2 ms. At full throttle the
    // quick one oscillates: holding that needs the gains to come down as the throttle goes up
    // (Betaflight's TPA), which isn't built.
    // The first roll and pitch gains (P 0.0050, D 0.000060) passed the step test with no delay,
    // and oscillated on the quick quad with 1 ms of it. These are Betaflight's default D for a
    // 5-inch quad and a little under its P, which in these units is 0.0014: our gyro filter is
    // heavier than Betaflight's and uses up more of the room.
    // P alone rings at any gain quick enough to be useful: the motors' 30 ms lag delays its
    // correction. More D than this steadies the hover and costs room at high throttle, where the
    // loop is quick enough for D to be most of it.
    // D has a 50 Hz low-pass on it (and the gyro a 60 Hz one): the motor commands at hover are
    // ten times calmer than with no filtering.
    // Yaw has no D and less P. Most of a quad's quick yaw is the rotors' own inertia: speeding a
    // rotor up turns the body the other way at once, without waiting for the rotor to get there.
    // So a yaw correction is answered straight away, and D, or much more P, makes yaw oscillate
    // as soon as the commands reach the rotors a few milliseconds late, which on a real quad they
    // do (Betaflight's default has no D on yaw either). These gains hold with the rotors' inertia
    // doubled, the motors twice as quick and 4 ms of delay. I finishes the turn, since the props'
    // drag, the only yaw torque that lasts, is weak.
    PidGains roll{.kp = 0.0012F,
                  .ki = 0.0030F,
                  .kd = 0.000016F,
                  .i_limit = 0.15F,
                  .output_limit = 1.0F,
                  .d_cutoff_hz = 50.0F};
    PidGains pitch{.kp = 0.0012F,
                   .ki = 0.0030F,
                   .kd = 0.000016F,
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
    // stick held over would wind them up and the quad would flip on take-off. Before take-off
    // they are cleared instead (FlightController: until the throttle first reaches
    // angle.takeoff_throttle), as Betaflight's airmode does.
    float i_throttle_min{0.05F};
};

// Acro mode's setpoint: each stick's demand (fc::stick_demand, so pitch forward is nose down)
// through the axis's rates curve. Degrees per second, body axes.
[[nodiscard]] Vec3 rate_setpoint_dps(const RcInput& rc, const RateConfig& cfg) noexcept;

// The rate full stick asks for on each axis: max_rate_dps, or center_dps if that is higher.
[[nodiscard]] Vec3 full_stick_rate_dps(const RateConfig& cfg) noexcept;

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

    // Forgets the I terms alone, keeping what D needs.
    void clear_i() noexcept;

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
