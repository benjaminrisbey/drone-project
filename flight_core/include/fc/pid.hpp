// One axis of PID control, with a low-pass filter on the D term (filter.hpp) and a feedforward
// term beside the three. float only, no heap.
#pragma once

#include "fc/filter.hpp"

namespace fc {

struct PidGains {
    float kp{};           // output per unit of error
    float ki{};           // output per unit of error, per second
    float kd{};           // output per unit per second of change in the measurement
    float kf{};           // output per unit per second of change in the setpoint (feedforward)
    float i_limit{};      // the I term is held within +-i_limit (output units)
    float output_limit{}; // the sum is held within +-output_limit; 0 means no limit
    float d_cutoff_hz{};  // PT1 low-pass on the D term; 0 means unfiltered
};

// The terms of the last update, for graphs and telemetry.
struct PidTerms {
    float p{};
    float i{};
    float d{};
    float f{};
    float output{};
};

// What a step may change about the terms. The defaults change nothing and add nothing.
struct PidStep {
    // The share of this step's error the I term takes, 0 .. 1: 0 holds it still.
    float i_share{1.0F};
    // D is multiplied by this.
    float d_scale{1.0F};
    // How fast the setpoint is being moved, in its units per second: F is kf times it.
    float setpoint_rate{};
};

class Pid {
public:
    Pid() = default;
    explicit Pid(const PidGains& gains) noexcept;

    // Changes the gains, keeping the I term (held within the new limit), so gains can be tuned in
    // flight.
    void set_gains(const PidGains& gains) noexcept;

    // Returns the output for one step of dt seconds:
    //   P  = kp * (setpoint - measurement)
    //   I += ki * (setpoint - measurement) * dt * step.i_share, held within +-i_limit
    //   D  = -kd * (change in measurement) / dt, low-pass filtered at d_cutoff_hz, then times
    //        step.d_scale
    //   F  = kf * step.setpoint_rate
    // D acts on the measurement, not the error, so a jump in the setpoint (a flick of the stick)
    // gives no "derivative kick": what a moving setpoint should add is F's to say. The first
    // update after construction or reset() has D = 0: there is no earlier measurement to compare
    // with.
    float update(float setpoint, float measurement, float dt, const PidStep& step = {}) noexcept;

    // Forgets the I term, the last measurement and the D filter's state. Called while the motors
    // are off.
    void reset() noexcept;

    // Forgets the I term alone. The last measurement and the D filter stay, so D carries on.
    void clear_i() noexcept;

    [[nodiscard]] const PidTerms& terms() const noexcept;
    [[nodiscard]] const PidGains& gains() const noexcept;

private:
    PidGains gains_{};
    PidTerms terms_{};
    Pt1Filter d_filter_;
    float d_filter_cutoff_hz_{}; // what d_filter_ was set up for, so a change is noticed
    float d_filter_dt_{};
    float integral_{};
    float last_measurement_{};
    bool has_last_{};
};

} // namespace fc
