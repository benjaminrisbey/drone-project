// The flight controller: all the flight control in one object, which the simulator and the
// firmware both run. Each step takes an IMU sample and the sticks and returns the four motor
// commands. Inside, in this order:
//   - the gyro is calibrated at start-up, and again whenever the quad sits still and disarmed
//     (attitude.hpp), then low-pass filtered (filter.hpp);
//   - arming decides whether the motors may run, failsafe what to fly without the radio
//     (arming.hpp), and runaway takeoff prevention disarms a quad that races off as it takes
//     off (runaway.hpp);
//   - armed, the motors only turn at the idle until the throttle is first raised past
//     ArmingConfig::throttle_low. A quad standing on the ground can't answer a correction, so
//     correcting there only winds the motors up; and on the bench with no propellers the yaw
//     loop, answered by nothing but the rotors' own inertia, ran them away;
//   - the attitude estimate fuses the gyro and the accelerometer (attitude.hpp);
//   - the sticks are smoothed, and how fast they are moving worked out (stick_shaper.hpp);
//   - from then on, in angle mode the angle loop turns the sticks' tilt into rate setpoints
//     (angle.hpp), in acro the sticks set them directly, and the rate loop (rate_controller.hpp)
//     and the mixer (mixer.hpp) make the commands.
// What a step saw and decided is kept in State, for the display, telemetry and logs.
#pragma once

#include "fc/angle.hpp"
#include "fc/arming.hpp"
#include "fc/attitude.hpp"
#include "fc/filter.hpp"
#include "fc/interface.hpp"
#include "fc/pid.hpp"
#include "fc/quaternion.hpp"
#include "fc/rate_controller.hpp"
#include "fc/runaway.hpp"
#include "fc/stick_shaper.hpp"
#include "fc/types.hpp"

#include <array>

namespace fc {

// Every gain and limit, in one place.
struct Config {
    // The step the gyro filter is set up for. 1 kHz here; the simulator sets its own step and
    // the firmware its IMU's rate, both 8 kHz, and calibration.samples to go with it.
    float loop_dt{0.001F};
    float gyro_cutoff_hz{60.0F}; // the gyro's low-pass filter; 0 means none
    RateConfig rates{};          // acro rates, the rate PIDs and their D-term filters
    StickConfig sticks{};        // how much the sticks are smoothed
    AngleConfig angle{};         // angle mode's tilt limit and gain
    AttitudeConfig attitude{};   // the estimator
    CalibrationConfig calibration{};
    ArmingConfig arming{};
    RunawayConfig runaway{};
    // While armed, no motor's command goes below this, so every motor keeps turning, even with
    // the throttle down, and none ever has to start again from standstill in flight. 0.055 is
    // Betaflight's default idle, 5.5 %, and comes out as the same DShot value, 158. At 0 an armed
    // motor still gets the least command above 0, DShot's lowest throttle, and never 0, which
    // an ESC takes as "stop".
    float motor_idle{0.055F};
    // The accelerometer's level offsets, in g: what it reads beyond 1 g straight up with the
    // quad standing level and still, as AccelCalibrator (attitude.hpp) measures it. Taken off
    // every reading before anything else is done with it. Betaflight's acc_calibration. Each
    // axis is held within kAccelOffsetMaxG.
    Vec3 accel_offset_g{};
    // A reading with a NaN or an infinity in it is a sensor fault. For this long the controller
    // flies on the last good reading instead, as Betaflight flies on its last; a fault that lasts
    // longer stops the motors.
    float sensor_hold_s{0.02F};
};

// What the last step saw and decided.
struct State {
    ArmState arm_state{ArmState::Disarmed};
    ArmBlock arm_block{ArmBlock::NoLink}; // why it won't arm, while disarmed
    bool throttle_raised{};               // since arming: until it is, the motors only idle
    float failsafe_s{};                   // seconds in failsafe so far
    Mode mode{Mode::Angle};               // the mode flown (failsafe flies angle)
    bool calibrated{};                    // the gyro's start-up calibration is done
    bool imu_fault{};                     // the last sample had a NaN or an infinity in it
    Vec3 gyro_bias_dps{};                 // measured by the calibration
    Vec3 gyro_raw_dps{};                  // calibrated, before the filter
    Vec3 gyro_dps{};                      // calibrated and filtered: what the rate loop measures
    Vec3 accel_g{};                       // the accelerometer less its level offsets, unfiltered
    Quat attitude{};                      // the estimate
    float accel_trust{};                  // how far it trusted the accelerometer, 0 .. 1
    // From the sticks, smoothed (in failsafe: level, throttle down, at once).
    AttitudeCommand command{};
    Vec3 rate_setpoint_dps{};
    std::array<PidTerms, 3> pid{}; // roll, pitch, yaw
    MotorOutputs motors{};
    // The radio's readings a second, as measured from RcInput::frame; 100 until it has been.
    float rc_frames_hz{kStickFramesAssumedHz};
};

class FlightController {
public:
    FlightController() noexcept; // with the default Config
    explicit FlightController(const Config& cfg) noexcept;

    // One step, dt seconds after the last (a dt that isn't a positive number is taken as
    // Config::loop_dt): returns the four motor commands, each 0 .. 1: all 0 while disarmed, and
    // none below Config::motor_idle, nor 0, while armed. Until the throttle is first raised
    // (State::throttle_raised) all four get the same: the idle, or the throttle if that is
    // higher, which it can only be up to ArmingConfig::throttle_low, whatever the stick was doing
    // before it armed.
    //
    // A sample with a NaN or an infinity in it is a sensor fault. It never reaches the
    // calibration, the filter or the estimate: for Config::sensor_hold_s the step flies on the
    // last good sample instead, and after that the motors get 0, and the rate loop is reset,
    // until a good sample comes (so a sensor that keeps failing keeps them stopped). The radio
    // side still runs, so the ARM switch and the failsafe timer work as usual, and it won't arm
    // during a fault.
    MotorOutputs update(const ImuSample& imu, const RcInput& rc, float dt) noexcept;

    [[nodiscard]] const State& state() const noexcept;

    // The settings in use.
    [[nodiscard]] const Config& config() const noexcept;
    // How many times set_config() has been called: for whoever keeps something made from the
    // settings (a log's header) to see that it is out of date.
    [[nodiscard]] std::uint32_t config_version() const noexcept;

    // Takes the rate loop's and the angle loop's settings, the sticks' smoothing, the gyro
    // cut-off, the motor idle and the accelerometer's level offsets from `cfg`, in flight, for
    // tuning: the controllers keep their state. The rest of `cfg` is ignored; the step, the
    // gyro's calibration, the estimator, arming and runaway takeoff prevention are set once, by
    // the constructor.
    void set_config(const Config& cfg) noexcept;

private:
    Vec3 update_gyro(const ImuSample& imu, bool fresh) noexcept;
    void update_arming(const RcInput& rc, float dt) noexcept;
    void update_estimate(Vec3 gyro_dps, Vec3 accel_g, float dt) noexcept;
    void update_loops(const RcInput& rc, float dt) noexcept;
    void stop_motors() noexcept;

    Config cfg_;
    std::uint32_t config_version_{};
    State state_{};
    GyroCalibrator calibrator_;
    AttitudeEstimator estimator_;
    Pt1Filter3 gyro_filter_;
    StickShaper sticks_;
    RateController rates_;
    Arming arming_;
    RunawayGuard runaway_;
    float highest_throttle_{}; // the highest flown since it last armed
    ImuSample last_good_{};    // the last sample with no NaN or infinity in it
    bool has_good_{};          // there has been one
    float fault_s_{};          // seconds of bad samples in a row
};

} // namespace fc
