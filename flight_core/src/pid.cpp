#include "fc/pid.hpp"

#include <algorithm>

namespace fc {

Pid::Pid(const PidGains& gains) noexcept {
    set_gains(gains);
}

void Pid::set_gains(const PidGains& gains) noexcept {
    gains_ = gains;
    integral_ = std::clamp(integral_, -gains_.i_limit, gains_.i_limit);
}

float Pid::update(float setpoint, float measurement, float dt, const PidStep& step) noexcept {
    const float error = setpoint - measurement;

    terms_.p = gains_.kp * error;

    // `!(a > b)` is also true for a share that isn't a number, which then adds nothing.
    const float share = !(step.i_share > 0.0F) ? 0.0F : std::min(step.i_share, 1.0F);
    integral_ =
        std::clamp(integral_ + (gains_.ki * error * dt * share), -gains_.i_limit, gains_.i_limit);
    terms_.i = integral_;

    terms_.d = 0.0F;
    if (has_last_ && dt > 0.0F) {
        if (gains_.d_cutoff_hz != d_filter_cutoff_hz_ || dt != d_filter_dt_) {
            d_filter_.configure(gains_.d_cutoff_hz, dt); // keeps the filter's output
            d_filter_cutoff_hz_ = gains_.d_cutoff_hz;
            d_filter_dt_ = dt;
        }
        // The filter runs on the whole D, so a change of scale doesn't jolt what it holds.
        terms_.d =
            d_filter_.apply(-gains_.kd * (measurement - last_measurement_) / dt) * step.d_scale;
    }
    last_measurement_ = measurement;
    has_last_ = true;

    terms_.f = gains_.kf * step.setpoint_rate;

    float out = terms_.p + terms_.i + terms_.d + terms_.f;
    if (gains_.output_limit > 0.0F) {
        out = std::clamp(out, -gains_.output_limit, gains_.output_limit);
    }
    terms_.output = out;
    return out;
}

void Pid::reset() noexcept {
    integral_ = 0.0F;
    last_measurement_ = 0.0F;
    has_last_ = false;
    d_filter_.reset();
    terms_ = PidTerms{};
}

void Pid::clear_i() noexcept {
    integral_ = 0.0F;
    terms_.i = 0.0F;
}

const PidTerms& Pid::terms() const noexcept {
    return terms_;
}

const PidGains& Pid::gains() const noexcept {
    return gains_;
}

} // namespace fc
