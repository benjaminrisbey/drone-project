// Which way is up, from the gyro and accelerometer alone: start-up gyro calibration, tilt from the
// accelerometer, and a Mahony complementary filter that fuses the two.
//
// Integrating the gyro gives a smooth, quick attitude that drifts with any gyro bias left over.
// The accelerometer, at rest or in steady flight, feels the reaction to gravity, so it says which
// way is down; it is noisy, and wrong whenever the quad accelerates, but it never drifts. Mahony's
// filter compares "down" from the accelerometer with "down" from its own attitude and feeds the
// difference back into the gyro rate (proportional) and into a bias estimate (integral). Gravity
// says nothing about heading, so yaw is the gyro's alone and drifts slowly.
//
// The accelerometer is low-pass filtered first, as Betaflight's is. With the motors running most
// of what it reads is vibration: far bigger than the tilt's share of gravity, and as often one
// way as the other, so its average is still gravity. Sample by sample it would be mistrusted
// nearly all the time (see accel_band_g), and the estimate left to the gyro and its drift.
#pragma once

#include "fc/filter.hpp"
#include "fc/quaternion.hpp"
#include "fc/types.hpp"

#include <cstdint>

namespace fc {

struct CalibrationConfig {
    // 1 s at 1 kHz, as two halves (an odd count is rounded up). It counts readings: at another
    // rate, set it to that rate's second.
    std::uint32_t samples{1000};
    float motion_threshold_dps{8.0F}; // a reading this far from the average means it was knocked
    float steady_dps{0.1F};           // the two halves' averages must agree this closely
};

// Averages the gyro while the quad sits still to find its bias. The readings are taken as two
// halves, one after the other, and the quad counts as still when both of these hold:
//   - no reading is further than motion_threshold_dps, on any axis, from the average so far. One
//     that is was a knock, and everything starts again from that reading;
//   - the two halves' averages agree within steady_dps on every axis. A slow push passes the
//     first test and fails this one: a hand still on the battery plug turns the quad a degree in
//     that second, and averaging it in leaves the gyro a degree a second out until the next
//     power-up. The earlier half is then dropped, and the later one waits for the next.
// So a quad that is put down while it powers up is calibrated once it has been still for
// `samples` readings, and one that is being carried isn't calibrated at all.
//
// It goes on for as long as it is fed: every later pair of halves that passes replaces the bias.
// The first pair to pass may be the gentle end of a push, or have the ESC's start-up tones in it,
// and be a tenth of a degree a second out; the next still second puts that right. The gyro's
// bias also moves as the board warms, by a tenth of a degree a second in five minutes on ours.
class GyroCalibrator {
public:
    GyroCalibrator() noexcept;
    explicit GyroCalibrator(const CalibrationConfig& cfg) noexcept;

    // Feeds one raw gyro reading, taken with the motors off.
    void add(Vec3 gyro_dps) noexcept;

    // Throws away the readings that haven't made a bias yet, and keeps the bias: for when the
    // readings stop for a while, as they do while the quad is armed.
    void drop_readings() noexcept;

    // Throws the readings and the bias away and starts again.
    void restart() noexcept;

    // A bias has been measured.
    [[nodiscard]] bool done() const noexcept;
    // The bias last measured, degrees per second (zero until done).
    [[nodiscard]] Vec3 bias_dps() const noexcept;

private:
    CalibrationConfig cfg_;
    std::uint32_t half_;     // readings in each half
    Vec3 earlier_sum_dps_{}; // the half before this one, once there is one
    bool have_earlier_{};
    Vec3 sum_dps_{}; // the half being filled
    std::uint32_t count_{};
    Vec3 bias_dps_{};
    bool done_{};
};

// The most an accelerometer's level offset may be, on any axis: Config::accel_offset_g is held
// within it, and a calibration that comes out beyond it is refused. An accelerometer chip's own
// error is a few hundredths of a g, and a flight controller mounted a few degrees off level adds
// the sine of that: 0.2 g is 11.5 degrees, past which the quad wasn't standing level at all.
inline constexpr float kAccelOffsetMaxG = 0.2F;

struct AccelCalibrationConfig {
    float duration_s{1.0F}; // how long the readings are averaged for
    // A gyro reading this far from zero on any axis, its bias already removed, means the quad
    // was turning: carried, or knocked.
    float still_dps{5.0F};
    // An accelerometer reading this far, on any axis, from the average so far means it was
    // knocked or pushed along.
    float knock_g{0.1F};
};

// Measures the accelerometer's level offsets: what it reads, beyond 1 g straight up, while the
// quad stands level and still. Betaflight's accelerometer calibration: it averages the readings
// and takes 1 g off the vertical axis, and what is left is subtracted from every reading from
// then on (Config::accel_offset_g). That takes out the chip's own error and the tilt the flight
// controller is mounted at, as one: neither can be told from the other with the quad one way up.
//
// Betaflight averages whatever comes. This refuses a measurement it can tell is wrong: the quad
// moved while it was being made, or the result says it wasn't level (kAccelOffsetMaxG).
class AccelCalibrator {
public:
    enum class State : std::uint8_t {
        Idle,      // no measurement has been asked for, or one was abandoned
        Measuring, // averaging
        Done,      // offset_g() is the measurement
        Moved,     // ended: the quad turned, or was knocked
        NotLevel,  // ended: the average was too far from 1 g straight up
    };

    AccelCalibrator() noexcept;
    explicit AccelCalibrator(const AccelCalibrationConfig& cfg) noexcept;

    // Begins a measurement, dropping any before it.
    void start() noexcept;
    // Abandons the measurement under way, if there is one: back to Idle.
    void abandon() noexcept;

    // Feeds one sample while Measuring (at any other time it is ignored): the accelerometer as
    // the IMU read it, with no offset taken off, in g; the gyro with its bias removed, in
    // degrees per second; and the seconds since the last. A sample with a NaN or an infinity in
    // it abandons the measurement: there is no telling what the sensor is doing.
    void add(Vec3 accel_g, Vec3 gyro_dps, float dt) noexcept;

    [[nodiscard]] State state() const noexcept;
    // The offsets measured, in g. Zero unless Done.
    [[nodiscard]] Vec3 offset_g() const noexcept;

private:
    AccelCalibrationConfig cfg_;
    State state_{State::Idle};
    Vec3 first_g_{}; // the first reading: the rest are summed as their distance from it, which
    Vec3 sum_g_{};   // keeps the sum small enough for a float to hold every reading's last bits
    std::uint32_t count_{};
    float elapsed_s_{};
    Vec3 offset_g_{};
};

// Roll and pitch from the accelerometer alone, assuming it feels only gravity's reaction (1 g up):
// right only while the quad isn't accelerating. Yaw can't be told from gravity, so it is 0.
[[nodiscard]] Euler tilt_from_accel(Vec3 accel_g) noexcept;

struct AttitudeConfig {
    float kp{0.2F};      // rad/s of correction per unit of "down" error: a 5 s time constant
    float kp_fast{5.0F}; // used instead while `fast` (sitting still, disarmed): 0.2 s
    float ki{0.01F};     // how fast the integral learns a leftover gyro bias
    // The integral only learns while the error is smaller than this (about 6 degrees), and never
    // while `fast`. A leftover bias only ever causes a small, steady error; a big error is a bad
    // start or a fooled accelerometer, and learning it as a "bias" would leave a slow tail.
    float ki_max_error{0.1F};
    // The accelerometer's low-pass filter, a PT2 (filter.hpp); 0 means none. Betaflight's
    // acc_lpf_hz, and its default. It costs the estimate nothing in speed: 25 Hz is hundreds of
    // times quicker than kp lets the accelerometer move the estimate.
    float accel_cutoff_hz{25.0F};
    // The filtered accelerometer is trusted fully when it reads exactly 1 g, less the further it
    // is from that, and not at all accel_band_g away: then the quad is speeding up, slowing down
    // or turning hard, and the accelerometer is lying. Betaflight trusts it fully out to 10 % and
    // not at all past it (imuIsAccelerometerHealthy). Ours is the narrower on purpose: a quad
    // that tilts and speeds away reads close to 1 g along its own mast, which says "level", and
    // the more that is trusted the further the estimate is pulled off (in the simulator, 3.4
    // degrees in a 4 s dash with this band and 4.7 with Betaflight's).
    float accel_band_g{0.05F};
    // Trusted less the faster the quad rotates, and not at all from this rate up: in a flip the
    // accelerometer reads the thrust swinging round with the quad, not which way is down. Not
    // applied while `fast`.
    float accel_max_rate_dps{50.0F};
    float max_bias_dps{5.0F}; // the integral's bias estimate is held within this
};

class AttitudeEstimator {
public:
    AttitudeEstimator() noexcept;
    explicit AttitudeEstimator(const AttitudeConfig& cfg) noexcept;

    // Starts again from `attitude`, forgetting the learned bias and what the accelerometer's
    // filter holds: the next reading is taken whole.
    void reset(Quat attitude = Quat{}) noexcept;

    // Advances the estimate by one sample of dt seconds: gyro in degrees per second (with the
    // start-up bias already removed), accelerometer in g as it was read (the filtering is done
    // here), both in the body frame. Neither may hold a NaN or an infinity: the filter would
    // keep it. `fast` trusts the
    // accelerometer far more (kp_fast) and skips the rate gate: right while sitting still before
    // take-off, so the estimate settles in a fraction of a second; wrong in flight.
    void update(Vec3 gyro_dps, Vec3 accel_raw_g, float dt, bool fast = false) noexcept;

    [[nodiscard]] Quat attitude() const noexcept;
    [[nodiscard]] Euler euler() const noexcept;
    // The bias the integral has learned, degrees per second.
    [[nodiscard]] Vec3 bias_dps() const noexcept;
    // How much the last update trusted the accelerometer, 0 .. 1.
    [[nodiscard]] float accel_trust() const noexcept;

private:
    AttitudeConfig cfg_;
    Quat q_{};
    Vec3 integral_rps_{}; // added to the gyro rate: minus the learned bias, rad/s
    Pt2Filter3 accel_filter_;
    float accel_filter_dt_{}; // the step accel_filter_ was set up for, so a change is noticed
    bool accel_filter_fed_{}; // it has had a reading since the last reset()
    float trust_{};
};

} // namespace fc
