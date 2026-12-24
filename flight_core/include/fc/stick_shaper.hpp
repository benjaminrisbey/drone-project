// What the sticks become before the loops act on them. The radio sends a reading a few hundred
// times a second at most, and the loops run thousands of times a second: fed the readings as
// they come, the rate loop would see a staircase and kick the motors at every stair. So, as
// Betaflight does (fc/rc.c, read at 2026.6.2 with its defaults for a CRSF receiver):
//   - the rate the sticks ask for, and the throttle, each go through a three-stage low-pass
//     (filter.hpp's PT3) whose cut-off follows how often the radio's readings come;
//   - from one reading to the next, how fast the sticks are moving the rate they ask for is
//     worked out, for the rate loop's feedforward term, and smoothed the same way.
#pragma once

#include "fc/filter.hpp"
#include "fc/rate_controller.hpp"
#include "fc/types.hpp"

#include <array>
#include <cstdint>

namespace fc {

struct StickConfig {
    // Betaflight's rc_smoothing_auto_factor_rpy and rc_smoothing_auto_factor_throttle, one
    // number for both: the smoothing's cut-off is the radio's readings a second times
    // 1.5 / (1 + factor / 10), and never under 15 Hz. At the default, 30, that is 0.375 of
    // them: 56 Hz for a radio sending 150 a second, 94 Hz for 250. More is smoother and later.
    float smoothing_factor{30.0F};
};

// How many readings a second the radio is taken to send until it has been measured, and by a
// caller that doesn't count them (RcInput::frame): where Betaflight's own measure starts.
inline constexpr float kStickFramesAssumedHz = 100.0F;
// A gap between two readings counts towards the measure only inside these, Betaflight's
// RX_INTERVAL_MIN_US and RX_INTERVAL_MAX_US: 1053 to 15.3 readings a second.
inline constexpr float kStickFrameGapMinS = 0.00095F;
inline constexpr float kStickFrameGapMaxS = 0.0655F;
inline constexpr float kStickCutoffMinHz = 15.0F;

// The smoothing's cut-off for a radio sending `frames_hz` readings a second.
[[nodiscard]] float stick_cutoff_hz(float frames_hz, float smoothing_factor) noexcept;

struct ShapedSticks {
    Vec3 rate_dps{};  // what the sticks ask for through the rates (fc::rate_setpoint_dps), smoothed
    float throttle{}; // smoothed
    // How fast the sticks are moving rate_dps, degrees a second each second, smoothed: what the
    // rate loop's feedforward is given.
    Vec3 rate_change_dps_per_s{};
};

class StickShaper {
public:
    StickShaper() noexcept; // the default StickConfig, for a loop of 1 ms
    // `loop_dt` is the step update() will be called at: the filters are set up for it.
    StickShaper(const StickConfig& cfg, float loop_dt) noexcept;

    // One step, dt seconds after the last. The sticks are read when RcInput::frame has changed:
    // that is a new reading from the radio, and the gaps between those are how often it sends
    // (measured only while the link is up). They are also read on the first step, which starts
    // the smoothing at the sticks as they are, and whenever no reading has been counted for a
    // while: every 1 / kStickFramesAssumedHz for a caller whose count has never changed, so one
    // that doesn't count is flown as a radio sending 100 a second; and after kStickFrameGapMaxS
    // for one that does, as when the link drops. A reading with a stick that isn't a number is
    // left out.
    ShapedSticks update(const RcInput& rc, const RateConfig& rates, float dt) noexcept;

    // Takes a new smoothing factor, keeping the filters' outputs.
    void set_config(const StickConfig& cfg) noexcept;

    // Forgets what the sticks have done. The next update() starts the smoothing at the sticks as
    // it finds them, with nothing moving, as the first did; until a reading is taken, its answer
    // is centred sticks and no throttle. How often the radio's readings come stays as measured.
    // For the flight controller as it arms, so that nothing the sticks did while it was disarmed
    // is carried into the flight.
    void restart() noexcept;

    // The radio's readings a second, as measured and steadied; kStickFramesAssumedHz until then.
    [[nodiscard]] float frames_hz() const noexcept;
    // The smoothing's cut-off in use.
    [[nodiscard]] float cutoff_hz() const noexcept;

private:
    void take(const RcInput& rc, const RateConfig& rates, float gap_s) noexcept;
    bool note_gap(float frames_hz_now, bool usable) noexcept;
    void retune() noexcept;

    StickConfig cfg_;
    float loop_dt_{0.001F};

    // The readings
    bool has_reading_{};
    std::uint32_t last_frame_{};
    bool counts_frames_{};    // RcInput::frame has changed at least once
    bool last_was_counted_{}; // the last reading came with a change of RcInput::frame
    float since_reading_s_{};

    // How often they come
    float frames_hz_{kStickFramesAssumedHz};
    int steady_count_{};
    int outlier_count_{};
    int outlier_sign_{};

    // The smoothing
    float cutoff_hz_{};
    Vec3 target_rate_dps_{};
    float target_throttle_{};
    std::array<Pt3Filter, 3> rate_lpf_{};
    Pt3Filter throttle_lpf_;

    // Feedforward, each roll, pitch, yaw
    float speed_gain_{1.0F};                 // of the two per-reading low-passes below
    std::array<float, 3> last_stick_{};      // the stick's demand at the last reading
    std::array<float, 3> last_stick_move_{}; // how far it had moved then, Betaflight's units
    std::array<float, 3> last_setpoint_dps_{};
    std::array<float, 3> speed_{};        // the setpoint's speed, low-passed
    std::array<float, 3> speed_change_{}; // the change in that from reading to reading, low-passed
    float yaw_hold_lpf_dps_{};
    std::array<float, 3> last_feedforward_{}; // for the two-reading average
    bool has_last_feedforward_{};
    std::array<float, 3> feedforward_{}; // as of the last reading
    std::array<Pt3Filter, 3> feedforward_lpf_{};
};

} // namespace fc
