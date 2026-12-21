// The rate loop: acro mode's controller. The sticks set how fast the quad should rotate about
// each axis; three PIDs drive the measured rates there; their outputs are the mixer's roll, pitch
// and yaw demands. Around the PIDs, three things Betaflight's rate loop has (flight/pid.c):
//   - feedforward: a push in step with how fast the sticks are moving the setpoint, so the quad
//     starts turning without waiting for an error to build;
//   - I-term relax: while the setpoint is moving quickly, roll's and pitch's I terms stop
//     taking in the error, which is then only the quad not having got there yet;
//   - throttle PID attenuation (TPA): D comes down as the throttle goes up.
#pragma once

#include "fc/filter.hpp"
#include "fc/pid.hpp"
#include "fc/types.hpp"

#include <array>
#include <cstddef>

namespace fc {

// Betaflight's ITERM_RELAX_SETPOINT_THRESHOLD: with the setpoint this many degrees a second from
// its own low-passed self, the I terms take in nothing; with it nearer, the share left. In angle
// mode the setpoint comes from the angle loop and moves less, so a fifth of it counts.
inline constexpr float kItermRelaxThresholdDps = 40.0F;
inline constexpr float kItermRelaxAngleShare = 0.2F;

struct RateConfig {
    // The sticks' rates, as Betaflight's "Actual" rates (fc::actual_rate_dps), each roll, pitch,
    // yaw: full stick asks for max_rate_dps, the centre of the stick for center_dps per unit of
    // stick, and expo pushes the rise between them out towards the ends. Betaflight's defaults:
    // 670, 70 and 0, so a quarter stick asks for 55 deg/s and half for 185. Angle mode reads the
    // sticks through the same curve, as Betaflight's does.
    Vec3 max_rate_dps{.x = 670.0F, .y = 670.0F, .z = 670.0F};
    Vec3 center_dps{.x = 70.0F, .y = 70.0F, .z = 70.0F};
    Vec3 expo{};

    // Degrees per second of error in, mixer demand out. These are Betaflight's default gains
    // for a 5-inch quad (2026.6.2: P 45, 47, 45; I 80, 84, 80; D 30, 34, 0), in our units by its
    // own scales (flight/pid.h): what the quad flew on Betaflight, and what
    // firmware/bsp/lucid_h7/betaflight-tune.txt works out. The PID sum is held within 0.5 on
    // roll and pitch and 0.4 on yaw (pidsum_limit 500 and 400 of the mixer's 1000) and the I
    // term within 80 % of that (iterm_windup).
    //
    // Feedforward (kf) is half of Betaflight's (F 120, 125, 120 would be 0.0000165, 0.0000172,
    // 0.0000165). In the simulator, with a stick flicked to 200 deg/s in 40 ms, Betaflight's
    // whole feedforward on its own takes roll all the way there, and with the PIDs beside it
    // overshoots 23 % (36 % with the commands 4 ms late). Half of it overshoots 16 %, no more
    // than none does, and still follows the stick 11 % closer. Betaflight damps the same flick
    // with a D that rises on quick moves (D max 40 and 46) and lighter filters, and we have
    // neither yet: when we do, this should come up.
    //
    // What they are checked against (sim/tests/test_acro_loop.cpp), because the simulator is
    // kind about two things:
    //   - delay: it has none but the rotors' lag, and a real quad's commands reach its rotors a
    //     few milliseconds late (the gyro chip's own filter, the ESC);
    //   - its numbers, which are estimates from a parts list, and its hover: thrust goes as rotor
    //     speed squared, so the same demand turns the quad harder the more throttle there is,
    //     3.2 times harder at full throttle than in the hover.
    // Roll and pitch hold in a hover with the commands 4 ms late, on our quad and on one whose
    // motors are twice as quick and whose frame is twice as easy to turn; on ours at full
    // throttle with 3 ms; and on the quick one at 80 % throttle with 2 ms, which takes D
    // coming down with the throttle (tpa_rate). At full throttle the quick one oscillates.
    // The first roll and pitch gains (P 0.0050, D 0.000060) passed a step test with no delay,
    // and oscillated on the quick quad with 1 ms of it.
    // P alone rings at any gain quick enough to be useful: the motors' 30 ms lag delays its
    // correction. More D than this steadies the hover and costs room at high throttle, where the
    // loop is quick enough for D to be most of it.
    // D has a 50 Hz low-pass on it (and the gyro a 60 Hz one): the motor commands at hover are
    // ten times calmer than with no filtering. Both are far heavier than Betaflight's, which
    // has an RPM filter to take the motors' noise out first.
    // Yaw has no D. Most of a quad's quick yaw is the rotors' own inertia: speeding a rotor up
    // turns the body the other way at once, without waiting for the rotor to get there. So a
    // yaw correction is answered straight away, and D, or much more P, makes yaw oscillate as
    // soon as the commands reach the rotors a few milliseconds late, which on a real quad they
    // do. I finishes the turn, since the props' drag, the only yaw torque that lasts, is weak.
    PidGains roll{.kp = 0.00144F,
                  .ki = 0.0196F,
                  .kd = 0.000016F,
                  .kf = 0.0000083F,
                  .i_limit = 0.4F,
                  .output_limit = 0.5F,
                  .d_cutoff_hz = 50.0F};
    PidGains pitch{.kp = 0.00151F,
                   .ki = 0.0205F,
                   .kd = 0.000018F,
                   .kf = 0.0000086F,
                   .i_limit = 0.4F,
                   .output_limit = 0.5F,
                   .d_cutoff_hz = 50.0F};
    PidGains yaw{.kp = 0.00144F,
                 .ki = 0.0196F,
                 .kd = 0.0F,
                 .kf = 0.0000083F,
                 .i_limit = 0.32F,
                 .output_limit = 0.4F,
                 .d_cutoff_hz = 50.0F};

    // Below this throttle the I terms hold still. Sitting on the ground the quad can't turn, so a
    // stick held over would wind them up and the quad would flip on take-off. Before take-off
    // they are cleared instead (FlightController: until the throttle first reaches
    // angle.takeoff_throttle), as Betaflight's airmode does.
    float i_throttle_min{0.05F};

    // I-term relax, Betaflight's iterm_relax = RP with iterm_relax_type = SETPOINT: roll's and
    // pitch's setpoints are each low-passed at this cut-off, and the further the setpoint is from
    // that (kItermRelaxThresholdDps), the less of the error the I term takes in. Without it, an I
    // term as strong as Betaflight's winds up through every quick move and the quad bounces back
    // at the end of it. 15 Hz is Betaflight's default for a 5-inch quad; 0 turns it off. Yaw has
    // none: it answers slowly enough that its I term is doing real work during a turn.
    float iterm_relax_cutoff_hz{15.0F};

    // Throttle PID attenuation, Betaflight's tpa_mode = D: above the throttle tpa_breakpoint, D
    // comes down in a straight line, to 1 - tpa_rate of itself at full throttle. Thrust goes as
    // rotor speed squared, so the same motor command turns the quad harder the more throttle
    // there is, and a D that is right in the hover is too much flat out. Betaflight's defaults:
    // 65 % from a throttle of 0.35 (tpa_rate 65, tpa_breakpoint 1350). A rate of 0 turns it off.
    // In the simulator it is what holds a quad twice as quick as ours at 80 % throttle with the
    // commands 2 ms late (6 deg/s of wobble against 30 to 50), and on ours it costs a little
    // damping flat out (4 deg/s with the commands 3 ms late, against 2).
    float tpa_rate{0.65F};
    float tpa_breakpoint{0.35F};
};

// What D is multiplied by at `throttle`, 0 .. 1 (see RateConfig::tpa_rate): 1 up to the
// breakpoint, then down in a straight line to 1 - tpa_rate at full throttle.
[[nodiscard]] float tpa_factor(float throttle, const RateConfig& cfg) noexcept;

// What the rate loop is given each step.
struct RateStep {
    Vec3 setpoint_dps{};
    Vec3 measured_dps{};
    // How fast the sticks are moving the setpoint, degrees a second each second: for feedforward.
    Vec3 setpoint_rate_dps_per_s{};
    // Decides whether the I terms may take anything in (i_throttle_min), and D's size (TPA).
    float throttle{};
    // Roll's and pitch's setpoints come from angle mode's loop, not straight from the sticks:
    // those two get no feedforward (the sticks set an angle there, and Betaflight gives its angle
    // mode none either), and I-term relax counts a fifth of the threshold.
    bool levelling{};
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
    // towards the setpoint, both in degrees per second.
    Vec3 update(const RateStep& step, float dt) noexcept;

    // Forgets the I terms, the last measurements and where I-term relax had the setpoints. Called
    // while the motors are off.
    void reset() noexcept;

    // Forgets the I terms alone, keeping what D needs.
    void clear_i() noexcept;

    // Changes the gains and limits in flight, keeping the I terms (held within the new limits).
    void set_config(const RateConfig& cfg) noexcept;

    [[nodiscard]] const RateConfig& config() const noexcept;
    // The last update's terms: roll, pitch, yaw.
    [[nodiscard]] std::array<PidTerms, 3> terms() const noexcept;

    // The share of the error roll's and pitch's I terms took in on the last update, 0 .. 1 each
    // (I-term relax), and what D was multiplied by (TPA).
    [[nodiscard]] std::array<float, 2> i_share() const noexcept;
    [[nodiscard]] float d_scale() const noexcept;

private:
    // The share of the error axis's I term may take in this step.
    float relax_share(std::size_t axis, float setpoint_dps, bool levelling, float dt) noexcept;

    RateConfig cfg_;
    std::array<Pid, 3> pid_{};
    std::array<Pt1Filter, 2> relax_lpf_{}; // roll's and pitch's setpoints, low-passed
    float relax_cutoff_hz_{};              // what relax_lpf_ was set up for, so a change is noticed
    float relax_dt_{};
    std::array<float, 2> i_share_{1.0F, 1.0F};
    float d_scale_{1.0F};
};

} // namespace fc
