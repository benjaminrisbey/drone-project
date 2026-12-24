#include "fc/flight_controller.hpp"

#include "fc/math.hpp"
#include "fc/mixer.hpp"
#include "fc/vec3.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

namespace {

// The accelerometer's level offsets as they are used: each within kAccelOffsetMaxG, and one
// that isn't a number taken as none, so that nothing a caller hands over can put a NaN into the
// estimate.
Vec3 kept_accel_offset(Vec3 offset_g) noexcept {
    const auto kept = [](float g) noexcept {
        return std::isfinite(g) ? std::clamp(g, -kAccelOffsetMaxG, kAccelOffsetMaxG) : 0.0F;
    };
    return {.x = kept(offset_g.x), .y = kept(offset_g.y), .z = kept(offset_g.z)};
}

// The least an armed motor is given whatever the idle: above 0, so DShot's lowest throttle, 48,
// rather than 0, "stop".
constexpr float kLowestRunning = 1e-4F;

} // namespace

FlightController::FlightController() noexcept : FlightController(Config{}) {}

FlightController::FlightController(const Config& cfg) noexcept
    : cfg_(cfg), calibrator_(cfg.calibration), estimator_(cfg.attitude),
      gyro_filter_(cfg.gyro_cutoff_hz, cfg.loop_dt), sticks_(cfg.sticks, cfg.loop_dt),
      rates_(cfg.rates), arming_(cfg.arming), runaway_(cfg.runaway) {
    cfg_.accel_offset_g = kept_accel_offset(cfg.accel_offset_g);
}

MotorOutputs FlightController::update(const ImuSample& imu, const RcInput& rc, float dt) noexcept {
    // A step takes some time. One that isn't a positive number is taken as the step the controller
    // was set up for: added to them as it came, it would stop failsafe's timer and the sensor
    // fault's from ever running out, and a NaN would stay in the estimate for good.
    if (!(dt > 0.0F) || std::isinf(dt)) { // `!(a > b)` is also true for a NaN
        dt = cfg_.loop_dt;
    }
    state_.imu_fault = !finite(imu.gyro_dps) || !finite(imu.accel_g);
    if (!state_.imu_fault) {
        last_good_ = imu;
        has_good_ = true;
        fault_s_ = 0.0F;
    } else {
        fault_s_ = std::min(fault_s_ + dt, 1e6F); // held well short of where adding stops
        if (!has_good_ || fault_s_ > cfg_.sensor_hold_s) {
            update_arming(rc, dt);
            stop_motors();
            return state_.motors;
        }
    }
    // A bad sample, inside the hold: the last good one stands in for it. Either way, the
    // accelerometer's level offsets come off first, before anything is worked out from it, as
    // Betaflight's trims do.
    ImuSample sample = state_.imu_fault ? last_good_ : imu;
    sample.accel_g -= cfg_.accel_offset_g;
    const Vec3 gyro_dps = update_gyro(sample, !state_.imu_fault);
    update_arming(rc, dt);
    update_estimate(gyro_dps, sample.accel_g, dt);
    update_loops(rc, dt);
    return state_.motors;
}

// The gyro: calibrated while the motors are off (arming waits for it), then filtered for the rate
// loop. Returns the calibrated rates before the filter, for the estimator.
//
// The calibration goes on, a still second at a time, whenever the quad is disarmed: the first
// second to pass may have the end of a push in it, and the bias moves as the board warms. Armed
// or in failsafe the bias is kept, so nothing the quad does in the air can be taken for one. Only
// a `fresh` sample counts towards it, not one standing in for a bad one.
Vec3 FlightController::update_gyro(const ImuSample& imu, bool fresh) noexcept {
    if (state_.arm_state != ArmState::Disarmed) {
        calibrator_.drop_readings(); // none from before a flight is paired with one after it
    } else if (fresh) {
        const bool was_done = calibrator_.done();
        calibrator_.add(imu.gyro_dps);
        if (!was_done && calibrator_.done()) {
            // The estimate starts from the accelerometer's tilt, so it is right from the start
            // even on a slope.
            estimator_.reset(from_euler(tilt_from_accel(imu.accel_g)));
        }
    }
    state_.calibrated = calibrator_.done();
    state_.gyro_bias_dps = calibrator_.bias_dps();
    const Vec3 gyro_dps = imu.gyro_dps - state_.gyro_bias_dps;
    state_.gyro_raw_dps = gyro_dps;
    state_.gyro_dps = gyro_filter_.apply(gyro_dps);
    state_.accel_g = imu.accel_g;
    return gyro_dps;
}

void FlightController::update_arming(const RcInput& rc, float dt) noexcept {
    // The tilt from the last step's estimate: arming refuses a quad far from level.
    const float tilt_deg = rad_to_deg(tilt_rad(state_.attitude));
    const ArmState before = state_.arm_state;
    state_.arm_state =
        arming_.update(rc, state_.calibrated, dt, tilt_deg, /*sensor_ok=*/!state_.imu_fault);
    if (before == ArmState::Disarmed && state_.arm_state == ArmState::Armed) {
        runaway_.on_arm();
        // The sticks' smoothing starts again from where they are now. The throttle could have
        // been anywhere a moment ago, and the smoothed one would still be on its way down.
        sticks_.restart();
    }
    state_.arm_block = arming_.blocked_by();
    state_.failsafe_s = arming_.failsafe_time_s();
    // Raised from the first time the throttle leaves the bottom, armed, until the next disarm.
    // In failsafe the sticks aren't trusted, so it stays as it was.
    if (state_.arm_state == ArmState::Disarmed) {
        state_.throttle_raised = false;
    } else if (state_.arm_state == ArmState::Armed && rc.throttle >= cfg_.arming.throttle_low) {
        state_.throttle_raised = true;
    }
}

// The estimate runs from calibration on, so it has settled before take-off. Sitting still with
// the motors off, it may trust the accelerometer a lot.
void FlightController::update_estimate(Vec3 gyro_dps, Vec3 accel_g, float dt) noexcept {
    if (state_.calibrated) {
        estimator_.update(gyro_dps, accel_g, dt, state_.arm_state == ArmState::Disarmed);
    }
    state_.attitude = estimator_.attitude();
    state_.accel_trust = estimator_.accel_trust();
}

void FlightController::update_loops(const RcInput& rc, float dt) noexcept {
    // What to fly: the sticks, or in failsafe (when they can't be trusted) level in angle mode
    // with the throttle down, as Betaflight's first stage of failsafe does. Flying on, it could
    // climb at full throttle for as long as failsafe lasts.
    // The sticks are smoothed every step, armed or not, so that how often the radio's readings
    // come has been measured by the time the quad flies. In failsafe nothing of theirs is used:
    // the command is level with the throttle down, at once.
    const ShapedSticks shaped = sticks_.update(rc, cfg_.rates, dt);
    state_.rc_frames_hz = sticks_.frames_hz();
    const bool failsafe = state_.arm_state == ArmState::Failsafe;
    if (failsafe) {
        state_.mode = Mode::Angle;
        state_.command = AttitudeCommand{};
    } else {
        state_.mode = rc.mode;
        state_.command =
            attitude_command_from_rates(shaped.rate_dps, shaped.throttle, cfg_.angle, cfg_.rates);
    }
    if (state_.arm_state == ArmState::Disarmed) {
        highest_throttle_ = 0.0F;
        stop_motors();
        return;
    }
    // Until the throttle is first raised it is below arming.throttle_low at the radio, or the
    // quad wouldn't have armed, and the smoothing started again from there (update_arming), so
    // the smoothed throttle is below it too. It is held to it all the same, as the last word:
    // nothing the stick did before arming may reach the motors, or count as a take-off.
    const float throttle = state_.throttle_raised
                               ? state_.command.throttle
                               : std::min(state_.command.throttle, cfg_.arming.throttle_low);
    highest_throttle_ = std::max(highest_throttle_, throttle); // until it disarms
    const bool past_takeoff_throttle = highest_throttle_ >= cfg_.angle.takeoff_throttle;

    // Angle mode's loop sets the rates from the estimate; in acro the sticks set them.
    if (state_.mode == Mode::Angle) {
        Vec3 setpoint =
            angle_rate_setpoint_dps(state_.command, to_euler(state_.attitude), cfg_.angle);
        // Until the throttle has first reached the take-off throttle, only a share of the
        // levelling: see AngleConfig::takeoff_throttle. Failsafe's own throttle is down whatever
        // the quad was doing, so its share goes by the highest there has been.
        const float earned = failsafe ? highest_throttle_ : throttle;
        const float share = past_takeoff_throttle
                                ? 1.0F
                                : std::clamp(earned / cfg_.angle.takeoff_throttle, 0.0F, 1.0F);
        setpoint.x *= share;
        setpoint.y *= share;
        state_.rate_setpoint_dps = setpoint;
    } else {
        state_.rate_setpoint_dps = shaped.rate_dps;
    }
    // `!(a > b)` is also true for a NaN idle, which the mixer would take as 0.
    const float idle = !(cfg_.motor_idle > kLowestRunning) ? kLowestRunning : cfg_.motor_idle;
    if (!state_.throttle_raised) {
        // Still on the ground: every motor at the idle (or the throttle, if arming.throttle_low
        // lets that be higher), whatever the gyro reads, and the rate loop kept fresh for the
        // take-off.
        rates_.reset();
        state_.pid = {};
        state_.motors =
            mix({.throttle = throttle, .roll = 0.0F, .pitch = 0.0F, .yaw = 0.0F, .idle = idle});
        return;
    }
    // Before take-off, the I terms are cleared with the throttle down, not just held, as
    // Betaflight's are until its air mode starts (fc/core.c). Armed on the ground with the
    // throttle part way up, they grow with nothing to put right: the quad can't move. Brought
    // back down, the throttle then lets go of what they gathered, and the take-off starts clean.
    if (!past_takeoff_throttle && throttle < cfg_.rates.i_throttle_min) {
        rates_.clear_i();
    }
    const Vec3 demand =
        rates_.update({.setpoint_dps = state_.rate_setpoint_dps,
                       .measured_dps = state_.gyro_dps,
                       .setpoint_rate_dps_per_s = failsafe ? Vec3{} : shaped.rate_change_dps_per_s,
                       .throttle = throttle,
                       .levelling = state_.mode == Mode::Angle},
                      dt);
    state_.pid = rates_.terms();
    // Runaway takeoff prevention, on this step's push. The sticks only count while they can be
    // trusted: not in failsafe.
    const Vec3 sticks = state_.arm_state == ArmState::Armed
                            ? Vec3{.x = rc.roll, .y = rc.pitch, .z = rc.yaw}
                            : Vec3{};
    if (runaway_.update(state_.pid, state_.gyro_dps, throttle, sticks, dt)) {
        arming_.disarm_runaway();
        state_.arm_state = ArmState::Disarmed;
        state_.arm_block = arming_.blocked_by();
        state_.failsafe_s = 0.0F;
        state_.throttle_raised = false;
        highest_throttle_ = 0.0F;
        stop_motors();
        return;
    }
    state_.motors = mix(
        {.throttle = throttle, .roll = demand.x, .pitch = demand.y, .yaw = demand.z, .idle = idle});
}

// Motors off, and the rate loop reset, so nothing from before carries into the next flight.
void FlightController::stop_motors() noexcept {
    rates_.reset();
    state_.rate_setpoint_dps = {};
    state_.pid = {};
    state_.motors = {};
}

const State& FlightController::state() const noexcept {
    return state_;
}

const Config& FlightController::config() const noexcept {
    return cfg_;
}

std::uint32_t FlightController::config_version() const noexcept {
    return config_version_;
}

void FlightController::set_config(const Config& cfg) noexcept {
    ++config_version_;
    cfg_.gyro_cutoff_hz = cfg.gyro_cutoff_hz;
    cfg_.rates = cfg.rates;
    cfg_.sticks = cfg.sticks;
    cfg_.angle = cfg.angle;
    cfg_.motor_idle = cfg.motor_idle;
    cfg_.accel_offset_g = kept_accel_offset(cfg.accel_offset_g);
    gyro_filter_.configure(cfg_.gyro_cutoff_hz, cfg_.loop_dt);
    sticks_.set_config(cfg_.sticks);
    rates_.set_config(cfg_.rates);
}

} // namespace fc
