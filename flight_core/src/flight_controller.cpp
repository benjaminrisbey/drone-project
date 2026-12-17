#include "fc/flight_controller.hpp"

#include "fc/mixer.hpp"

#include <cmath>

namespace fc {

namespace {

bool finite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

} // namespace

FlightController::FlightController() noexcept : FlightController(Config{}) {}

FlightController::FlightController(const Config& cfg) noexcept
    : cfg_(cfg), calibrator_(cfg.calibration), estimator_(cfg.attitude),
      gyro_filter_(cfg.gyro_cutoff_hz, cfg.loop_dt), rates_(cfg.rates), arming_(cfg.arming) {}

MotorOutputs FlightController::update(const ImuSample& imu, const RcInput& rc, float dt) noexcept {
    state_.imu_fault = !finite(imu.gyro_dps) || !finite(imu.accel_g);
    if (state_.imu_fault) {
        update_arming(rc, dt);
        stop_motors();
        return state_.motors;
    }
    const Vec3 gyro_dps = update_gyro(imu);
    update_arming(rc, dt);
    update_estimate(gyro_dps, imu.accel_g, dt);
    update_loops(rc, dt);
    return state_.motors;
}

// The gyro: calibrated while the motors are off (arming waits for it), then filtered for the rate
// loop. Returns the calibrated rates before the filter, for the estimator.
//
// The calibration goes on, a still second at a time, whenever the quad is disarmed: the first
// second to pass may have the end of a push in it, and the bias moves as the board warms. Armed
// or in failsafe the bias is kept, so nothing the quad does in the air can be taken for one.
Vec3 FlightController::update_gyro(const ImuSample& imu) noexcept {
    if (state_.arm_state == ArmState::Disarmed) {
        const bool was_done = calibrator_.done();
        calibrator_.add(imu.gyro_dps);
        if (!was_done && calibrator_.done()) {
            // The estimate starts from the accelerometer's tilt, so it is right from the start
            // even on a slope.
            estimator_.reset(from_euler(tilt_from_accel(imu.accel_g)));
        }
    } else {
        calibrator_.drop_readings(); // none from before a flight is paired with one after it
    }
    state_.calibrated = calibrator_.done();
    state_.gyro_bias_dps = calibrator_.bias_dps();
    const Vec3 gyro_dps = imu.gyro_dps - state_.gyro_bias_dps;
    state_.gyro_dps = gyro_filter_.apply(gyro_dps);
    return gyro_dps;
}

void FlightController::update_arming(const RcInput& rc, float dt) noexcept {
    state_.arm_state = arming_.update(rc, state_.calibrated, dt);
    state_.arm_block = arming_.blocked_by();
    state_.failsafe_s = arming_.failsafe_time_s();
    if (rc.link_ok) {
        last_good_throttle_ = rc.throttle;
    }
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
}

void FlightController::update_loops(const RcInput& rc, float dt) noexcept {
    // What to fly: the sticks, or in failsafe (when they can't be trusted) level in angle mode on
    // the last good throttle.
    if (state_.arm_state == ArmState::Failsafe) {
        state_.mode = Mode::Angle;
        state_.command = AttitudeCommand{};
        state_.command.throttle = last_good_throttle_;
    } else {
        state_.mode = rc.mode;
        state_.command = attitude_command_from_rc(rc, cfg_.angle, cfg_.rates.max_rate_dps.z);
    }
    if (state_.arm_state == ArmState::Disarmed) {
        stop_motors();
        return;
    }

    // Angle mode's loop sets the rates from the estimate; in acro the sticks set them.
    state_.rate_setpoint_dps =
        state_.mode == Mode::Angle
            ? angle_rate_setpoint_dps(state_.command, to_euler(state_.attitude), cfg_.angle)
            : rate_setpoint_dps(rc, cfg_.rates.max_rate_dps);
    const float throttle = state_.command.throttle;
    if (!state_.throttle_raised) {
        // Still on the ground: every motor at the idle (or the throttle, if that is higher),
        // whatever the gyro reads, and the rate loop kept fresh for the take-off.
        rates_.reset();
        state_.pid = {};
        state_.motors = mix({.throttle = throttle,
                             .roll = 0.0F,
                             .pitch = 0.0F,
                             .yaw = 0.0F,
                             .idle = cfg_.motor_idle});
        return;
    }
    const Vec3 demand = rates_.update(state_.rate_setpoint_dps, state_.gyro_dps, throttle, dt);
    state_.pid = rates_.terms();
    state_.motors = mix({.throttle = throttle,
                         .roll = demand.x,
                         .pitch = demand.y,
                         .yaw = demand.z,
                         .idle = cfg_.motor_idle});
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

void FlightController::set_config(const Config& cfg) noexcept {
    cfg_.gyro_cutoff_hz = cfg.gyro_cutoff_hz;
    cfg_.rates = cfg.rates;
    cfg_.angle = cfg.angle;
    cfg_.motor_idle = cfg.motor_idle;
    gyro_filter_.configure(cfg_.gyro_cutoff_hz, cfg_.loop_dt);
    rates_.set_config(cfg_.rates);
}

} // namespace fc
