#include "fc/stick_shaper.hpp"

#include "fc/sticks.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

namespace {

// Betaflight's defaults, by its names for them (flight/pid.c, resetPidProfile).

// A stick's full throw each way in Betaflight's rcCommand units, which its jitter factor is in.
constexpr float kBetaflightStickUnits = 500.0F;
// feedforward_jitter_factor, 7: a stick moving less than this from one reading to the next (the
// mean of the last two moves) has its feedforward scaled down, to nothing much for a stick that
// is only trembling.
constexpr float kJitterFactor = 7.0F;
// feedforward_smooth_factor, 65, as the time constant it works out to: Betaflight scales it to
// a radio sending 250 readings a second, (1 / 250) x 0.65 / (1 - 0.65).
constexpr float kSpeedSmoothingS = (1.0F / 250.0F) * 0.65F / (1.0F - 0.65F);
// feedforward_boost, 15: how much of the setpoint's acceleration is added to its speed, so the
// push leads a stick that is still speeding up.
constexpr float kBoost = 0.001F * 15.0F;
// feedforward_max_rate_limit, 90: on roll and pitch, feedforward towards the stick's end is held
// to this many times a second of the room left before the full-stick rate, and is nothing at
// it, so that it doesn't push the quad past the rate it is about to be asked to hold.
constexpr float kMaxRateLimitPerS = 90.0F;
// feedforward_yaw_hold_gain, 15, and feedforward_yaw_hold_time, 100 ms: yaw gets, beside its
// speed, a push in step with how far the setpoint is from its own slow average, which fades
// over the hold time. A yaw turn is answered by the rotors' inertia at once and by the props'
// drag only slowly; this carries the turn across the gap.
constexpr float kYawHoldGainPerS = 15.0F;
constexpr float kYawHoldTimeS = 0.1F;

// The measure of how often readings come (Betaflight's shouldUpdateSmoothing): a gap whose rate
// is further than this share from the steadied rate is an outlier.
constexpr float kOutlierShare = 0.2F;
constexpr float kSteadying = 0.1F; // how far the steadied rate moves towards each usable gap's
constexpr int kGapsBeforeRetune = 3;
constexpr int kOutliersBeforeSnap = 3;

constexpr float kLongestGapCountedS = 1.0F;

} // namespace

float stick_cutoff_hz(float frames_hz, float smoothing_factor) noexcept {
    // `!(a > b)` is also true for a factor that isn't a number.
    const float factor = !(smoothing_factor > 0.0F) ? 0.0F : smoothing_factor;
    const float cutoff = frames_hz * 1.5F / (1.0F + (factor / 10.0F));
    return !(cutoff > kStickCutoffMinHz) ? kStickCutoffMinHz : cutoff;
}

StickShaper::StickShaper() noexcept : StickShaper(StickConfig{}, 0.001F) {}

StickShaper::StickShaper(const StickConfig& cfg, float loop_dt) noexcept
    : cfg_(cfg), loop_dt_(loop_dt) {
    retune();
}

void StickShaper::set_config(const StickConfig& cfg) noexcept {
    cfg_ = cfg;
    retune();
}

void StickShaper::restart() noexcept {
    has_reading_ = false; // take() starts the smoothing at the next reading, as at the first
    target_rate_dps_ = {};
    target_throttle_ = 0.0F;
    for (Pt3Filter& f : rate_lpf_) {
        f.reset();
    }
    throttle_lpf_.reset();
    last_stick_move_ = {};
    speed_ = {};
    speed_change_ = {};
    last_feedforward_ = {};
    has_last_feedforward_ = false;
    feedforward_ = {};
    for (Pt3Filter& f : feedforward_lpf_) {
        f.reset();
    }
}

float StickShaper::frames_hz() const noexcept {
    return frames_hz_;
}

float StickShaper::cutoff_hz() const noexcept {
    return cutoff_hz_;
}

// Sets every filter up for the steadied rate, keeping their outputs.
void StickShaper::retune() noexcept {
    cutoff_hz_ = stick_cutoff_hz(frames_hz_, cfg_.smoothing_factor);
    for (Pt3Filter& f : rate_lpf_) {
        f.configure(cutoff_hz_, loop_dt_);
    }
    throttle_lpf_.configure(cutoff_hz_, loop_dt_);
    for (Pt3Filter& f : feedforward_lpf_) {
        f.configure(cutoff_hz_, loop_dt_);
    }
    const float gap_s = 1.0F / frames_hz_;
    speed_gain_ = gap_s / (gap_s + kSpeedSmoothingS);
}

// One gap between counted readings, as a rate. Returns whether the filters should be set up
// again. Three usable gaps in a row near the steadied rate move it and ask for that; three
// outliers in a row the same side of it mean the radio's rate has really changed, and the
// steadied rate jumps there (the filters follow after three more steady gaps).
bool StickShaper::note_gap(float frames_hz_now, bool usable) noexcept {
    if (!usable) {
        steady_count_ = 0;
        outlier_count_ = 0;
        return false;
    }
    const float off_hz = frames_hz_now - frames_hz_;
    if (std::fabs(off_hz) > frames_hz_ * kOutlierShare) {
        const int sign = off_hz < 0.0F ? -1 : 1;
        if (outlier_count_ == 0 || sign == outlier_sign_) {
            ++outlier_count_;
        } else {
            outlier_count_ = 0; // either side in turn: jitter, not a change
        }
        outlier_sign_ = sign;
        steady_count_ = 0;
    } else {
        frames_hz_ += kSteadying * off_hz;
        ++steady_count_;
        outlier_count_ = 0;
    }
    if (steady_count_ >= kGapsBeforeRetune) {
        steady_count_ = 0;
        return true;
    }
    if (outlier_count_ >= kOutliersBeforeSnap) {
        frames_hz_ = frames_hz_now;
        outlier_count_ = 0;
    }
    return false;
}

// A new reading, `gap_s` after the last: the smoothing's targets, and the feedforward
// (Betaflight's calculateFeedforward, on its path for a receiver that sends no duplicates).
void StickShaper::take(const RcInput& rc, const RateConfig& rates, float gap_s) noexcept {
    const Vec3 demand = stick_demand(rc);
    const Vec3 asked = rate_setpoint_dps(rc, rates);
    const Vec3 full = full_stick_rate_dps(rates);
    const std::array<float, 3> stick{demand.x, demand.y, demand.z};
    const std::array<float, 3> setpoint{asked.x, asked.y, asked.z};
    const std::array<float, 3> full_rate{full.x, full.y, full.z};
    target_rate_dps_ = asked;
    target_throttle_ = rc.throttle;

    if (!has_reading_) {
        // The first: the smoothing starts at the sticks as they are, with nothing moving.
        for (std::size_t axis = 0; axis < 3; ++axis) {
            rate_lpf_[axis].reset(setpoint[axis]);
            last_stick_[axis] = stick[axis];
            last_setpoint_dps_[axis] = setpoint[axis];
        }
        throttle_lpf_.reset(rc.throttle);
        yaw_hold_lpf_dps_ = setpoint[2];
        return;
    }

    const float frames_hz_now = 1.0F / gap_s;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const float stick_move = std::fabs(stick[axis] - last_stick_[axis]) * kBetaflightStickUnits;
        const float setpoint_move_dps = setpoint[axis] - last_setpoint_dps_[axis];
        last_stick_[axis] = stick[axis];
        last_setpoint_dps_[axis] = setpoint[axis];

        const float jitter = std::min(
            (((stick_move + last_stick_move_[axis]) * 0.5F) + 1.0F) / (1.0F + kJitterFactor), 1.0F);
        last_stick_move_[axis] = stick_move;

        // The setpoint's speed, low-passed from reading to reading, and the change in that,
        // low-passed again: its acceleration, for the boost.
        const float speed_before = speed_[axis];
        speed_[axis] += speed_gain_ * ((setpoint_move_dps * frames_hz_now) - speed_[axis]);
        speed_change_[axis] += speed_gain_ * ((speed_[axis] - speed_before) - speed_change_[axis]);

        float feedforward = speed_[axis];
        if (axis < 2) {
            feedforward += speed_change_[axis] * frames_hz_now * kBoost;
            feedforward *= jitter;
            if (feedforward * setpoint[axis] > 0.0F) { // towards the stick's end
                const float limit =
                    (full_rate[axis] - std::fabs(setpoint[axis])) * kMaxRateLimitPerS;
                feedforward = limit > 0.0F ? std::clamp(feedforward, -limit, limit) : 0.0F;
            }
        } else {
            feedforward *= jitter;
            yaw_hold_lpf_dps_ +=
                (gap_s / (gap_s + kYawHoldTimeS)) * (setpoint[axis] - yaw_hold_lpf_dps_);
            feedforward += kYawHoldGainPerS * (setpoint[axis] - yaw_hold_lpf_dps_);
        }

        // feedforward_averaging, 2_POINT: the mean of this reading's and the last's.
        const float averaged =
            has_last_feedforward_ ? 0.5F * (feedforward + last_feedforward_[axis]) : feedforward;
        last_feedforward_[axis] = feedforward;
        feedforward_[axis] = averaged;
    }
    has_last_feedforward_ = true;
}

ShapedSticks StickShaper::update(const RcInput& rc, const RateConfig& rates, float dt) noexcept {
    since_reading_s_ = std::min(since_reading_s_ + dt, kLongestGapCountedS);
    const bool finite = std::isfinite(rc.roll) && std::isfinite(rc.pitch) &&
                        std::isfinite(rc.yaw) && std::isfinite(rc.throttle);
    const bool counted = has_reading_ && rc.frame != last_frame_;
    // With no new reading counted, the sticks are read anyway once this long has gone by: the
    // gap a caller who never counts is taken to leave, or, for one who does, the longest gap
    // that counts as the radio still sending (so feedforward dies away when the frames stop,
    // instead of holding its last push). Half a step early, so that rounding in the sum of the
    // steps can't make it a step late.
    const float quiet_s = counts_frames_ ? kStickFrameGapMaxS : 1.0F / kStickFramesAssumedHz;
    const bool due = has_reading_ && since_reading_s_ >= quiet_s - (0.5F * dt);
    if (finite && (!has_reading_ || counted || due)) {
        const float gap_s = std::clamp(has_reading_ ? since_reading_s_ : 1.0F / frames_hz_,
                                       kStickFrameGapMinS, kStickFrameGapMaxS);
        if (counted) {
            // A gap is measured only between two counted readings, and only inside the limits.
            const bool inside = gap_s == since_reading_s_;
            if (last_was_counted_ && note_gap(1.0F / gap_s, rc.link_ok && inside)) {
                retune();
            }
            counts_frames_ = true;
        }
        last_was_counted_ = counted;
        take(rc, rates, gap_s);
        has_reading_ = true;
        last_frame_ = rc.frame;
        since_reading_s_ = 0.0F;
    }

    return {.rate_dps = {.x = rate_lpf_[0].apply(target_rate_dps_.x),
                         .y = rate_lpf_[1].apply(target_rate_dps_.y),
                         .z = rate_lpf_[2].apply(target_rate_dps_.z)},
            .throttle = throttle_lpf_.apply(target_throttle_),
            .rate_change_dps_per_s = {.x = feedforward_lpf_[0].apply(feedforward_[0]),
                                      .y = feedforward_lpf_[1].apply(feedforward_[1]),
                                      .z = feedforward_lpf_[2].apply(feedforward_[2])}};
}

} // namespace fc
