#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/flight_controller.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

using Catch::Matchers::WithinAbs;

// The FlightController on its own, fed IMU samples and sticks by hand. Its parts have their own
// tests, and the closed-loop tests fly it; these check that it joins the parts up as
// flight_controller.hpp says: in that order, with the settings from its Config, and with its
// answer to a bad IMU sample.

namespace {

constexpr float kDt = 0.001F;
constexpr std::uint32_t kCalibrationSamples = fc::CalibrationConfig{}.samples;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// What the IMU reads sitting still, tilted by roll_deg and pitch_deg: no rotation, and 1 g up,
// which seen from the tilted body is (sin p, -sin r cos p, -cos r cos p).
fc::ImuSample still(float roll_deg = 0.0F, float pitch_deg = 0.0F) {
    const float r = fc::deg_to_rad(roll_deg);
    const float p = fc::deg_to_rad(pitch_deg);
    fc::ImuSample s;
    s.accel_g = {
        .x = std::sin(p), .y = -std::sin(r) * std::cos(p), .z = -std::cos(r) * std::cos(p)};
    return s;
}

// The radio with its link up, sticks centred and the throttle down.
fc::RcInput sticks(bool arm, fc::Mode mode = fc::Mode::Acro) {
    fc::RcInput rc;
    rc.arm_switch = arm;
    rc.mode = mode;
    rc.link_ok = true;
    return rc;
}

void run(fc::FlightController& ctrl, const fc::ImuSample& imu, const fc::RcInput& rc,
         std::uint32_t steps) {
    for (std::uint32_t i = 0; i < steps; ++i) {
        ctrl.update(imu, rc, kDt);
    }
}

// Powered up still and level with ARM off, so the gyro calibrates; then ARM on, throttle down.
fc::FlightController armed(fc::Mode mode = fc::Mode::Acro, const fc::Config& cfg = {}) {
    fc::FlightController ctrl(cfg);
    run(ctrl, still(), sticks(false, mode), cfg.calibration.samples);
    ctrl.update(still(), sticks(true, mode), kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    return ctrl;
}

bool stopped(const fc::MotorOutputs& out) {
    return out.m == std::array<float, 4>{};
}

bool all_at(const fc::MotorOutputs& out, float command) {
    return out.m == std::array<float, 4>{command, command, command, command};
}

// A reading the loops would answer hard: tilted, and turning about every axis.
fc::ImuSample disturbed() {
    fc::ImuSample s = still(20.0F, -10.0F);
    s.gyro_dps = {.x = 100.0F, .y = -80.0F, .z = 60.0F};
    return s;
}

// A level reading, rolling right at 100 degrees a second.
fc::ImuSample rolling_right() {
    fc::ImuSample s = still();
    s.gyro_dps.x = 100.0F;
    return s;
}

double roll_deg(const fc::FlightController& ctrl) {
    return static_cast<double>(fc::rad_to_deg(fc::to_euler(ctrl.state().attitude).roll_rad));
}

double pitch_deg(const fc::FlightController& ctrl) {
    return static_cast<double>(fc::rad_to_deg(fc::to_euler(ctrl.state().attitude).pitch_rad));
}

// A still, level sample with one of its six numbers replaced by `value`.
fc::ImuSample with_value(int field, float value) {
    fc::ImuSample s = still();
    std::array<float*, 6> fields{&s.gyro_dps.x, &s.gyro_dps.y, &s.gyro_dps.z,
                                 &s.accel_g.x,  &s.accel_g.y,  &s.accel_g.z};
    *fields.at(static_cast<std::size_t>(field)) = value;
    return s;
}

} // namespace

// ---------------------------------------------------------------------------
// Start-up: calibration and the estimate
// ---------------------------------------------------------------------------

TEST_CASE("flight controller: starts disarmed and uncalibrated, motors stopped",
          "[flight_controller]") {
    const fc::FlightController ctrl;
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK_FALSE(ctrl.state().calibrated);
    CHECK(stopped(ctrl.state().motors));
}

TEST_CASE("flight controller: before the first step it reports the radio's default mode, angle",
          "[flight_controller]") {
    const fc::FlightController ctrl;
    CHECK(ctrl.state().mode == fc::Mode::Angle);
    CHECK(ctrl.state().mode == fc::RcInput{}.mode);
}

TEST_CASE("flight controller: calibrates the gyro while still, then takes its bias off",
          "[flight_controller]") {
    fc::ImuSample imu = still();
    imu.gyro_dps = {.x = 0.6F, .y = -0.4F, .z = 0.25F};
    fc::FlightController ctrl;
    run(ctrl, imu, sticks(false), kCalibrationSamples - 1);
    CHECK_FALSE(ctrl.state().calibrated);
    ctrl.update(imu, sticks(false), kDt);
    REQUIRE(ctrl.state().calibrated);
    CHECK_THAT(ctrl.state().gyro_bias_dps.x, WithinAbs(0.6, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.y, WithinAbs(-0.4, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.z, WithinAbs(0.25, 1e-5));

    run(ctrl, imu, sticks(false), 200); // the filter settles on the corrected rates
    CHECK_THAT(ctrl.state().gyro_dps.x, WithinAbs(0.0, 1e-4));
    CHECK_THAT(ctrl.state().gyro_dps.y, WithinAbs(0.0, 1e-4));
    CHECK_THAT(ctrl.state().gyro_dps.z, WithinAbs(0.0, 1e-4));
}

TEST_CASE("flight controller: pushed slowly as it powers up, it calibrates once it is still, "
          "and yaw doesn't creep",
          "[flight_controller]") {
    // Found on the bench: the battery plug pushed in by hand turned the quad a degree in the
    // second the gyro was being calibrated. That went into the average, the gyro read a degree
    // a second out from then on, and yaw crept by as much.
    const fc::Vec3 bias{.x = 0.6F, .y = -0.4F, .z = 0.25F};
    fc::FlightController ctrl;
    const auto sit = [&](float yaw_rate_dps, std::uint32_t steps) {
        fc::ImuSample imu = still();
        imu.gyro_dps = bias + fc::Vec3{.x = 0.0F, .y = 0.0F, .z = yaw_rate_dps};
        run(ctrl, imu, sticks(false), steps);
    };
    sit(1.8F, kCalibrationSamples / 2);
    sit(0.6F, kCalibrationSamples / 2);
    CHECK_FALSE(ctrl.state().calibrated);
    CHECK(ctrl.state().arm_block == fc::ArmBlock::NotCalibrated);
    sit(0.0F, kCalibrationSamples); // let go
    REQUIRE(ctrl.state().calibrated);
    CHECK_THAT(ctrl.state().gyro_bias_dps.x, WithinAbs(0.6, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.y, WithinAbs(-0.4, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.z, WithinAbs(0.25, 1e-5));

    const float yaw_deg = fc::rad_to_deg(fc::to_euler(ctrl.state().attitude).yaw_rad);
    sit(0.0F, 10000); // ten seconds on the bench
    CHECK_THAT(ctrl.state().gyro_dps.z, WithinAbs(0.0, 1e-4));
    CHECK_THAT(fc::rad_to_deg(fc::to_euler(ctrl.state().attitude).yaw_rad),
               WithinAbs(yaw_deg, 0.001));
}

TEST_CASE("flight controller: disarmed, a quad sitting still goes on calibrating",
          "[flight_controller]") {
    // Found on the bench too: after the battery plug, the first second to pass as still left the
    // gyro 0.1 deg/s out. It had the gentle end of the push in it, or the ESC's start-up tones.
    // And the gyro's own bias moved by as much in the next five minutes, as the board warmed.
    const fc::Vec3 bias{.x = 0.6F, .y = -0.4F, .z = 0.25F};
    fc::FlightController ctrl;
    const auto sit = [&](float yaw_rate_dps, std::uint32_t steps) {
        fc::ImuSample imu = still();
        imu.gyro_dps = bias + fc::Vec3{.x = 0.0F, .y = 0.0F, .z = yaw_rate_dps};
        run(ctrl, imu, sticks(false), steps);
    };
    sit(0.08F, kCalibrationSamples / 2);
    sit(0.0F, kCalibrationSamples / 2);
    REQUIRE(ctrl.state().calibrated);
    CHECK_THAT(ctrl.state().gyro_bias_dps.z, WithinAbs(0.29, 1e-5)); // 0.04 deg/s out
    sit(0.0F, kCalibrationSamples / 2);
    CHECK(ctrl.state().calibrated);
    CHECK_THAT(ctrl.state().gyro_bias_dps.z, WithinAbs(0.25, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.x, WithinAbs(0.6, 1e-5));
    CHECK_THAT(ctrl.state().gyro_bias_dps.y, WithinAbs(-0.4, 1e-5));
}

TEST_CASE("flight controller: armed or in failsafe, the gyro's bias is kept as it is",
          "[flight_controller]") {
    // A slow, steady turn is exactly what a bias looks like. In the air it is a turn.
    fc::ImuSample turning = still();
    turning.gyro_dps = {.x = 0.0F, .y = 0.0F, .z = 3.0F};
    fc::Config cfg;
    cfg.arming.failsafe_hold_s = 5.0F; // longer than the calibration takes
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    const fc::Vec3 bias = ctrl.state().gyro_bias_dps;

    SECTION("armed") {
        run(ctrl, turning, sticks(true), 3 * kCalibrationSamples);
        REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    }
    SECTION("in failsafe") {
        fc::RcInput lost = sticks(true);
        lost.link_ok = false;
        run(ctrl, turning, lost, 3 * kCalibrationSamples);
        REQUIRE(ctrl.state().arm_state == fc::ArmState::Failsafe);
    }
    CHECK(ctrl.state().gyro_bias_dps.z == bias.z);
    CHECK_THAT(ctrl.state().gyro_dps.z, WithinAbs(3.0, 1e-3));
}

TEST_CASE("flight controller: disarmed again, it calibrates only from readings taken since",
          "[flight_controller]") {
    fc::FlightController ctrl;
    run(ctrl, still(), sticks(false), kCalibrationSamples);
    REQUIRE(ctrl.state().calibrated);
    // The board has warmed, and at rest the gyro reads 0.3 deg/s. The quad is armed one reading
    // short of a still second of that.
    fc::ImuSample warm = still();
    warm.gyro_dps = {.x = 0.0F, .y = 0.0F, .z = 0.3F};
    run(ctrl, warm, sticks(false), kCalibrationSamples - 2);
    ctrl.update(warm, sticks(true), kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    CHECK(ctrl.state().gyro_bias_dps.z == 0.0F);
    run(ctrl, warm, sticks(true), 10);

    // Disarmed: the first reading taken since is on the second step. It mustn't complete that
    // second, because the flight came between.
    run(ctrl, warm, sticks(false), 2);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK(ctrl.state().gyro_bias_dps.z == 0.0F);
    run(ctrl, warm, sticks(false), kCalibrationSamples - 2);
    CHECK(ctrl.state().gyro_bias_dps.z == 0.0F);
    ctrl.update(warm, sticks(false), kDt); // a whole still second since
    CHECK_THAT(ctrl.state().gyro_bias_dps.z, WithinAbs(0.3, 1e-5));
}

TEST_CASE("flight controller: the calibration's length comes from the config",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.calibration.samples = 200;
    fc::FlightController ctrl(cfg);
    run(ctrl, still(), sticks(false), 199);
    CHECK_FALSE(ctrl.state().calibrated);
    ctrl.update(still(), sticks(false), kDt);
    CHECK(ctrl.state().calibrated);
}

TEST_CASE("flight controller: won't arm until the gyro is calibrated", "[flight_controller]") {
    fc::FlightController ctrl;
    ctrl.update(still(), sticks(false), kDt);
    run(ctrl, still(), sticks(true), kCalibrationSamples / 2);
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK(ctrl.state().arm_block == fc::ArmBlock::NotCalibrated);
    CHECK(stopped(ctrl.state().motors));
    run(ctrl, still(), sticks(true), kCalibrationSamples / 2);
    CHECK(ctrl.state().calibrated);
    // That flip was blocked, so it doesn't count: the calibration ending mustn't arm by itself.
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK(ctrl.state().arm_block == fc::ArmBlock::SwitchNotCycled);
    ctrl.update(still(), sticks(false), kDt);
    ctrl.update(still(), sticks(true), kDt);
    CHECK(ctrl.state().arm_state == fc::ArmState::Armed);
}

TEST_CASE("flight controller: the estimate starts from the accelerometer's tilt",
          "[flight_controller]") {
    const auto [roll, pitch] =
        GENERATE(table<float, float>({{20.0F, 0.0F}, {0.0F, -15.0F}, {-30.0F, 10.0F}}));
    CAPTURE(roll, pitch);
    fc::FlightController ctrl;
    const fc::ImuSample imu = still(roll, pitch);
    run(ctrl, imu, sticks(false), kCalibrationSamples - 1);
    // Until the gyro's bias is known the estimate waits, where it started.
    CHECK_THAT(roll_deg(ctrl), WithinAbs(0.0, 1e-6));
    CHECK_THAT(pitch_deg(ctrl), WithinAbs(0.0, 1e-6));
    // The step that completes the calibration puts it straight onto the tilt.
    ctrl.update(imu, sticks(false), kDt);
    CHECK_THAT(roll_deg(ctrl), WithinAbs(static_cast<double>(roll), 0.05));
    CHECK_THAT(pitch_deg(ctrl), WithinAbs(static_cast<double>(pitch), 0.05));
}

TEST_CASE("flight controller: disarmed the estimate leans hard on the accelerometer, armed gently",
          "[flight_controller]") {
    // Calibrated level; then the accelerometer says 10 degrees of roll, for half a second. The
    // pull towards it has a time constant of 1 / kp_fast = 0.2 s disarmed, 1 / kp = 5 s armed.
    fc::FlightController disarmed;
    run(disarmed, still(), sticks(false), kCalibrationSamples);
    run(disarmed, still(10.0F), sticks(false), 500);
    CHECK(roll_deg(disarmed) > 8.0); // 10 (1 - e^-2.5) = 9.2

    fc::FlightController flying = armed();
    run(flying, still(10.0F), sticks(true), 500);
    CHECK(roll_deg(flying) > 0.5); // 10 (1 - e^-0.1) = 0.95
    CHECK(roll_deg(flying) < 2.0);
}

TEST_CASE("flight controller: the estimator's gains come from the config", "[flight_controller]") {
    // As above, disarmed, but with kp_fast 0.5: a time constant of 2 s.
    fc::Config cfg;
    cfg.attitude.kp_fast = 0.5F;
    fc::FlightController ctrl(cfg);
    run(ctrl, still(), sticks(false), kCalibrationSamples);
    run(ctrl, still(10.0F), sticks(false), 500);
    CHECK(roll_deg(ctrl) > 1.5); // 10 (1 - e^-0.25) = 2.2
    CHECK(roll_deg(ctrl) < 3.0);
}

// ---------------------------------------------------------------------------
// Flying: setpoints, the rate loop and the mixer
// ---------------------------------------------------------------------------

TEST_CASE("flight controller: in acro the sticks set the rates, scaled by the configured rates",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.rates.max_rate_dps = {.x = 200.0F, .y = 300.0F, .z = 100.0F};
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.roll = 0.5F;
    rc.pitch = 0.5F; // forward: nose down
    rc.yaw = -0.5F;
    ctrl.update(still(), rc, kDt);
    CHECK(ctrl.state().mode == fc::Mode::Acro);
    CHECK_THAT(ctrl.state().rate_setpoint_dps.x, WithinAbs(100.0, 1e-3));
    CHECK_THAT(ctrl.state().rate_setpoint_dps.y, WithinAbs(-150.0, 1e-3));
    CHECK_THAT(ctrl.state().rate_setpoint_dps.z, WithinAbs(-50.0, 1e-3));
}

TEST_CASE("flight controller: in angle mode the sticks set a tilt, and its error sets the rates",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.angle = {.max_tilt_deg = 20.0F, .kp = 4.0F, .max_rate_dps = 300.0F};
    fc::FlightController ctrl = armed(fc::Mode::Angle, cfg);
    fc::RcInput rc = sticks(true, fc::Mode::Angle);
    rc.roll = 1.0F;
    rc.pitch = -0.5F; // pulled back: nose up
    rc.yaw = 0.5F;
    ctrl.update(still(), rc, kDt);
    CHECK(ctrl.state().mode == fc::Mode::Angle);
    CHECK_THAT(ctrl.state().command.roll_deg, WithinAbs(20.0, 1e-4));
    CHECK_THAT(ctrl.state().command.pitch_deg, WithinAbs(10.0, 1e-4));
    // Level now, so the errors are the whole command: 4 dps per degree. Yaw stays a rate.
    CHECK_THAT(ctrl.state().rate_setpoint_dps.x, WithinAbs(80.0, 1e-3));
    CHECK_THAT(ctrl.state().rate_setpoint_dps.y, WithinAbs(40.0, 1e-3));
    CHECK_THAT(ctrl.state().rate_setpoint_dps.z,
               WithinAbs(0.5 * static_cast<double>(cfg.rates.max_rate_dps.z), 1e-3));
}

TEST_CASE("flight controller: angle mode levels from the estimate", "[flight_controller]") {
    // Powered up standing at 10 degrees of roll, so the estimate starts there.
    fc::FlightController ctrl;
    run(ctrl, still(10.0F), sticks(false, fc::Mode::Angle), kCalibrationSamples);
    ctrl.update(still(10.0F), sticks(true, fc::Mode::Angle), kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    // Sticks centred: back towards level at kp 6 dps per degree.
    CHECK_THAT(ctrl.state().rate_setpoint_dps.x, WithinAbs(-60.0, 0.1));
    CHECK_THAT(ctrl.state().rate_setpoint_dps.y, WithinAbs(0.0, 0.1));
}

TEST_CASE("flight controller: level and still, every motor gets the throttle",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    const fc::MotorOutputs out = ctrl.update(still(), rc, kDt);
    for (const float m : out.m) {
        CHECK_THAT(m, WithinAbs(0.4, 1e-6));
    }
    CHECK(out.m == ctrl.state().motors.m);
}

TEST_CASE("flight controller: armed with the throttle down, every motor turns at the idle",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    const fc::MotorOutputs out = ctrl.update(still(), sticks(true), kDt);
    for (const float m : out.m) {
        CHECK_THAT(m, WithinAbs(static_cast<double>(fc::Config{}.motor_idle), 1e-6));
    }
}

TEST_CASE("flight controller: a roll rate error speeds up the motors that turn the quad back",
          "[flight_controller]") {
    // Motors 1 and 2 are on the right, 3 and 4 on the left.
    SECTION("asked to roll right while still: the left motors speed up") {
        fc::FlightController ctrl = armed();
        fc::RcInput rc = sticks(true);
        rc.throttle = 0.5F;
        rc.roll = 0.5F;
        const fc::MotorOutputs out = ctrl.update(still(), rc, kDt);
        CHECK(out.m[2] > out.m[0]);
        CHECK(out.m[3] > out.m[1]);
    }
    SECTION("rolling right with the sticks centred: the right motors speed up") {
        fc::FlightController ctrl = armed();
        fc::RcInput rc = sticks(true);
        rc.throttle = 0.5F;
        fc::ImuSample rolling = still();
        rolling.gyro_dps.x = 100.0F;
        const fc::MotorOutputs out = ctrl.update(rolling, rc, kDt);
        CHECK(out.m[0] > out.m[2]);
        CHECK(out.m[1] > out.m[3]);
    }
}

TEST_CASE("flight controller: the gyro in state() has gone through the configured filter",
          "[flight_controller]") {
    const float cutoff_hz = GENERATE(0.0F, 30.0F, 60.0F);
    CAPTURE(cutoff_hz);
    fc::Config cfg;
    cfg.gyro_cutoff_hz = cutoff_hz;
    fc::FlightController ctrl(cfg);
    run(ctrl, still(), sticks(false), kCalibrationSamples);
    fc::ImuSample rolling = still();
    rolling.gyro_dps.x = 100.0F;
    ctrl.update(rolling, sticks(false), kDt);
    // One step of a PT1 moves k of the way, k = 1 - e^(-2 pi f dt); no filter moves all of it.
    const double f_dt = static_cast<double>(cutoff_hz) * static_cast<double>(kDt);
    const double k = cutoff_hz > 0.0F ? 1.0 - std::exp(-2.0 * std::numbers::pi * f_dt) : 1.0;
    CHECK_THAT(ctrl.state().gyro_dps.x, WithinAbs(100.0 * k, 1e-3));
}

TEST_CASE("flight controller: the rate PIDs' gains come from the config", "[flight_controller]") {
    fc::Config cfg;
    cfg.rates.roll = {.kp = 0.002F,
                      .ki = 0.0F,
                      .kd = 0.0F,
                      .i_limit = 0.15F,
                      .output_limit = 1.0F,
                      .d_cutoff_hz = 0.0F};
    cfg.rates.max_rate_dps.x = 360.0F;
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.5F;
    rc.roll = 0.25F; // 90 dps
    ctrl.update(still(), rc, kDt);
    CHECK_THAT(ctrl.state().pid[0].p, WithinAbs(0.002 * 90.0, 1e-5));
    CHECK_THAT(ctrl.state().pid[0].output, WithinAbs(0.002 * 90.0, 1e-5));
}

TEST_CASE("flight controller: the rate loop's P term is on the filtered gyro",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.gyro_cutoff_hz = 60.0F;
    cfg.rates.roll = {.kp = 0.002F,
                      .ki = 0.0F,
                      .kd = 0.0F,
                      .i_limit = 0.15F,
                      .output_limit = 1.0F,
                      .d_cutoff_hz = 0.0F};
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.5F;
    fc::ImuSample rolling = still();
    rolling.gyro_dps.x = 100.0F;
    ctrl.update(rolling, rc, kDt);
    // Sticks centred, so P = -kp x the measured rate. One step of the 60 Hz PT1 lets k of the
    // 100 dps through; the raw gyro would give the whole -0.2.
    const double k = 1.0 - std::exp(-2.0 * std::numbers::pi * 60.0 * static_cast<double>(kDt));
    CHECK_THAT(ctrl.state().pid[0].p, WithinAbs(-0.002 * 100.0 * k, 1e-5));
}

// ---------------------------------------------------------------------------
// Tuning in flight: set_config
// ---------------------------------------------------------------------------

TEST_CASE("flight controller: set_config changes the gains in flight, still armed",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::Config cfg = ctrl.config();
    cfg.rates.roll.kp = 0.002F;
    cfg.rates.max_rate_dps.x = 360.0F;
    ctrl.set_config(cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.5F;
    rc.roll = 0.25F; // 90 dps
    ctrl.update(still(), rc, kDt);
    CHECK(ctrl.state().arm_state == fc::ArmState::Armed);
    CHECK(ctrl.config().rates.roll.kp == 0.002F);
    CHECK_THAT(ctrl.state().pid[0].p, WithinAbs(0.002 * 90.0, 1e-5));
}

TEST_CASE("flight controller: set_config's gyro cut-off applies from the next step",
          "[flight_controller]") {
    fc::FlightController ctrl;
    run(ctrl, still(), sticks(false), kCalibrationSamples);
    fc::Config cfg = ctrl.config();
    cfg.gyro_cutoff_hz = 0.0F;
    ctrl.set_config(cfg);
    fc::ImuSample rolling = still();
    rolling.gyro_dps.x = 100.0F;
    ctrl.update(rolling, sticks(false), kDt);
    CHECK_THAT(ctrl.state().gyro_dps.x, WithinAbs(100.0, 1e-4));
}

TEST_CASE("flight controller: set_config's motor idle applies from the next step",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::Config cfg = ctrl.config();
    cfg.motor_idle = 0.1F;
    ctrl.set_config(cfg);
    CHECK(ctrl.config().motor_idle == 0.1F);
    const fc::MotorOutputs out = ctrl.update(still(), sticks(true), kDt);
    for (const float m : out.m) {
        CHECK_THAT(m, WithinAbs(0.1, 1e-6));
    }
}

TEST_CASE("flight controller: set_config in flight keeps the I terms and the gyro filter's output",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.gyro_cutoff_hz = 100.0F;
    cfg.rates.roll = {.kp = 0.002F,
                      .ki = 0.005F,
                      .kd = 0.0F,
                      .i_limit = 0.15F,
                      .output_limit = 1.0F,
                      .d_cutoff_hz = 0.0F};
    cfg.rates.max_rate_dps.x = 360.0F;
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.5F;
    rc.roll = 0.5F; // 180 dps
    fc::ImuSample rolling = still();
    rolling.gyro_dps.x = 100.0F;
    // Asked for 180 dps and turning at 100: an error of 80, so the I term grows by about
    // 0.005 x 80 = 0.4 a second, to about 0.12 in 0.3 s.
    run(ctrl, rolling, rc, 300);
    const float i_before = ctrl.state().pid[0].i;
    REQUIRE(i_before > 0.1F);
    REQUIRE_THAT(ctrl.state().gyro_dps.x, WithinAbs(100.0, 1e-3)); // the filter has settled

    fc::Config tuned = ctrl.config();
    tuned.rates.roll.kp = 0.001F;
    tuned.gyro_cutoff_hz = 30.0F;
    ctrl.set_config(tuned);
    ctrl.update(rolling, rc, kDt);
    // Tuning in flight must not drop the trim the I term is holding...
    CHECK(ctrl.state().pid[0].i >= i_before);
    // ...and the re-tuned filter carries on from 100: a new one would start again from 0.
    CHECK_THAT(ctrl.state().gyro_dps.x, WithinAbs(100.0, 1e-3));
}

TEST_CASE("flight controller: set_config takes only the tuning; config() says what's in use",
          "[flight_controller]") {
    fc::FlightController ctrl;
    fc::Config cfg;
    cfg.gyro_cutoff_hz = 30.0F;
    cfg.angle.max_tilt_deg = 30.0F;
    cfg.loop_dt = 0.002F;
    cfg.calibration.samples = 10;
    cfg.attitude.kp = 1.0F;
    cfg.arming.failsafe_hold_s = 0.2F;
    ctrl.set_config(cfg);
    CHECK(ctrl.config().gyro_cutoff_hz == 30.0F);
    CHECK(ctrl.config().angle.max_tilt_deg == 30.0F);
    CHECK(ctrl.config().loop_dt == fc::Config{}.loop_dt);
    CHECK(ctrl.config().calibration.samples == kCalibrationSamples);
    CHECK(ctrl.config().attitude.kp == fc::AttitudeConfig{}.kp);
    CHECK(ctrl.config().arming.failsafe_hold_s == fc::ArmingConfig{}.failsafe_hold_s);
    run(ctrl, still(), sticks(false), 10);
    CHECK_FALSE(ctrl.state().calibrated); // still the full calibration
}

// ---------------------------------------------------------------------------
// On the ground: nothing is corrected until the throttle is first raised
// ---------------------------------------------------------------------------

TEST_CASE("flight controller: armed with the throttle down, the motors stay at the idle whatever "
          "the gyro and the sticks say",
          "[flight_controller]") {
    // On the bench with no propellers, correcting here ran the motors away: the yaw loop was
    // answered only by the rotors' own inertia (docs/firmware/5-lucid-h7.md, step 8).
    const fc::Mode mode = GENERATE(fc::Mode::Acro, fc::Mode::Angle);
    fc::FlightController ctrl = armed(mode);
    fc::RcInput rc = sticks(true, mode);
    rc.roll = 1.0F;
    rc.yaw = -1.0F;
    rc.throttle = 0.04F; // still below arming.throttle_low
    for (int i = 0; i < 500; ++i) {
        REQUIRE(all_at(ctrl.update(disturbed(), rc, kDt), fc::Config{}.motor_idle));
    }
    CHECK_FALSE(ctrl.state().throttle_raised);
    for (const fc::PidTerms& t : ctrl.state().pid) {
        CHECK(t.i == 0.0F);
        CHECK(t.output == 0.0F);
    }
}

TEST_CASE("flight controller: raising the throttle starts the corrections, and they go on with it "
          "back down",
          "[flight_controller]") {
    const float idle = fc::Config{}.motor_idle;
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    REQUIRE(all_at(ctrl.update(rolling_right(), rc, kDt), idle));

    rc.throttle = fc::ArmingConfig{}.throttle_low; // exactly at it counts
    ctrl.update(rolling_right(), rc, kDt);
    CHECK(ctrl.state().throttle_raised);

    // Air mode, from here to the next disarm: rolling right with no throttle, the right motors
    // (1 and 2) go above the idle to stop it.
    rc.throttle = 0.0F;
    const fc::MotorOutputs out = ctrl.update(rolling_right(), rc, kDt);
    CHECK(ctrl.state().throttle_raised);
    CHECK(out.m[0] > idle + 0.1F);
    CHECK(out.m[1] > idle + 0.1F);
    CHECK_THAT(out.m[2], WithinAbs(static_cast<double>(idle), 1e-6));
    CHECK_THAT(out.m[3], WithinAbs(static_cast<double>(idle), 1e-6));
}

TEST_CASE("flight controller: how far the throttle must be raised comes from the config",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.arming.throttle_low = 0.2F;
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.15F; // above the idle, so the motors follow it, uncorrected
    CHECK(all_at(ctrl.update(rolling_right(), rc, kDt), 0.15F));
    CHECK_FALSE(ctrl.state().throttle_raised);
    rc.throttle = 0.2F;
    const fc::MotorOutputs out = ctrl.update(rolling_right(), rc, kDt);
    CHECK(ctrl.state().throttle_raised);
    CHECK(out.m[0] > out.m[2]);
}

TEST_CASE("flight controller: disarming forgets that the throttle was raised",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.3F;
    ctrl.update(still(), rc, kDt);
    REQUIRE(ctrl.state().throttle_raised);

    // ARM off, with the throttle still up: disarmed, a high throttle raises nothing.
    rc.arm_switch = false;
    ctrl.update(still(), rc, kDt);
    CHECK_FALSE(ctrl.state().throttle_raised);

    ctrl.update(still(), sticks(false), kDt);
    ctrl.update(still(), sticks(true), kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    CHECK_FALSE(ctrl.state().throttle_raised);
    CHECK(all_at(ctrl.update(rolling_right(), sticks(true), kDt), fc::Config{}.motor_idle));
}

TEST_CASE("flight controller: a lost link before the throttle was raised leaves the motors at the "
          "idle",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    ctrl.update(still(), rc, kDt);
    rc.link_ok = false;
    rc.throttle = 1.0F; // stale: a throttle the receiver last said doesn't raise anything
    for (int i = 0; i < 100; ++i) {
        REQUIRE(all_at(ctrl.update(disturbed(), rc, kDt), fc::Config{}.motor_idle));
    }
    CHECK(ctrl.state().arm_state == fc::ArmState::Failsafe);
    CHECK_FALSE(ctrl.state().throttle_raised);
}

TEST_CASE("flight controller: a lost link after the throttle was raised still corrects",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    ctrl.update(still(), rc, kDt);
    rc.link_ok = false;
    const fc::MotorOutputs out = ctrl.update(rolling_right(), rc, kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Failsafe);
    CHECK(ctrl.state().throttle_raised);
    CHECK(out.m[0] > out.m[2]);
    CHECK(out.m[1] > out.m[3]);
}

TEST_CASE("flight controller: a bad sample doesn't forget that the throttle was raised",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.3F;
    ctrl.update(still(), rc, kDt);
    rc.throttle = 0.0F;
    REQUIRE(stopped(ctrl.update(with_value(0, kNaN), rc, kDt)));
    CHECK(ctrl.state().throttle_raised);
    const fc::MotorOutputs out = ctrl.update(rolling_right(), rc, kDt);
    CHECK(out.m[0] > out.m[2]);
}

// ---------------------------------------------------------------------------
// Arming and failsafe
// ---------------------------------------------------------------------------

TEST_CASE("flight controller: disarmed, the motors stay stopped whatever the sticks say",
          "[flight_controller]") {
    fc::FlightController ctrl;
    fc::RcInput rc = sticks(true); // ARM on from power-up: never seen off, so it never arms
    rc.throttle = 1.0F;
    rc.roll = 1.0F;
    for (std::uint32_t i = 0; i < kCalibrationSamples + 500; ++i) {
        REQUIRE(stopped(ctrl.update(still(), rc, kDt)));
    }
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
}

TEST_CASE("flight controller: ARM off stops the motors at once and resets the rate loop",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.5F;
    rc.roll = 0.5F;
    run(ctrl, still(), rc, 300); // asked to roll, and (says the gyro) not rolling: the I term grows
    REQUIRE(ctrl.state().pid[0].i > 0.1F);

    rc.arm_switch = false;
    CHECK(stopped(ctrl.update(still(), rc, kDt)));
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);

    // Armed again with the throttle down, where the I term holds still: it starts from 0, with
    // nothing carried over from the last flight.
    ctrl.update(still(), sticks(false), kDt);
    ctrl.update(still(), sticks(true), kDt);
    REQUIRE(ctrl.state().arm_state == fc::ArmState::Armed);
    CHECK(ctrl.state().pid[0].i == 0.0F);
}

TEST_CASE("flight controller: losing the link flies level in angle mode on the last throttle",
          "[flight_controller]") {
    fc::FlightController ctrl = armed(fc::Mode::Acro);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    ctrl.update(still(), rc, kDt);
    rc.link_ok = false; // what the receiver last said is stale: ignored
    rc.throttle = 1.0F;
    rc.roll = -1.0F;
    run(ctrl, still(), rc, 100);
    CHECK(ctrl.state().arm_state == fc::ArmState::Failsafe);
    CHECK(ctrl.state().mode == fc::Mode::Angle);
    CHECK(ctrl.state().command.roll_deg == 0.0F);
    CHECK(ctrl.state().command.pitch_deg == 0.0F);
    CHECK(ctrl.state().command.yaw_rate_dps == 0.0F);
    CHECK(ctrl.state().command.throttle == 0.4F);
    for (const float m : ctrl.state().motors.m) {
        CHECK_THAT(m, WithinAbs(0.4, 1e-4)); // level and still: just the throttle
    }
}

TEST_CASE("flight controller: failsafe stops the motors after the configured hold time",
          "[flight_controller]") {
    fc::Config cfg;
    cfg.arming.failsafe_hold_s = 0.2F;
    fc::FlightController ctrl = armed(fc::Mode::Acro, cfg);
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    ctrl.update(still(), rc, kDt);
    rc.link_ok = false;
    run(ctrl, still(), rc, 190);
    CHECK(ctrl.state().arm_state == fc::ArmState::Failsafe);
    CHECK_FALSE(stopped(ctrl.state().motors));
    run(ctrl, still(), rc, 20);
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK(stopped(ctrl.state().motors));
}

// ---------------------------------------------------------------------------
// Bad IMU data (a sensor fault: motors off)
// ---------------------------------------------------------------------------

// Catch2's checks count as branches for clang-tidy's complexity measure: this test is a sweep.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("flight controller: a sample with a NaN or an infinity stops the motors for that step",
          "[flight_controller]") {
    const float bad = GENERATE(kNaN, kInf, -kInf);
    const int field = GENERATE(range(0, 6)); // gyro x, y, z, then accelerometer x, y, z
    CAPTURE(bad, field);
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    ctrl.update(still(), rc, kDt);

    CHECK(stopped(ctrl.update(with_value(field, bad), rc, kDt)));
    CHECK(ctrl.state().imu_fault);
    CHECK(ctrl.state().arm_state == fc::ArmState::Armed); // a glitch doesn't need ARM cycling

    // The bad sample was skipped, so nothing it would have touched is poisoned: the next good
    // one flies on as before.
    const fc::MotorOutputs out = ctrl.update(still(), rc, kDt);
    CHECK_FALSE(ctrl.state().imu_fault);
    for (const float m : out.m) {
        CHECK_THAT(m, WithinAbs(0.4, 1e-4));
    }
    const fc::Quat q = ctrl.state().attitude;
    CHECK(std::isfinite(q.w));
    CHECK(std::isfinite(q.x));
    CHECK(std::isfinite(ctrl.state().gyro_dps.x));
}

TEST_CASE("flight controller: a bad sample doesn't count towards the calibration",
          "[flight_controller]") {
    fc::FlightController ctrl;
    run(ctrl, still(), sticks(false), kCalibrationSamples - 1);
    ctrl.update(with_value(0, kNaN), sticks(false), kDt);
    CHECK_FALSE(ctrl.state().calibrated);
    ctrl.update(still(), sticks(false), kDt);
    CHECK(ctrl.state().calibrated);
    CHECK(std::isfinite(ctrl.state().gyro_bias_dps.x));
}

TEST_CASE("flight controller: while the IMU is failing, ARM off still disarms",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    run(ctrl, with_value(5, kNaN), rc, 10);
    rc.arm_switch = false;
    ctrl.update(with_value(5, kNaN), rc, kDt);
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
}

TEST_CASE("flight controller: while the IMU is failing, failsafe's timer still runs",
          "[flight_controller]") {
    fc::FlightController ctrl = armed();
    fc::RcInput rc = sticks(true);
    rc.throttle = 0.4F;
    rc.link_ok = false;
    run(ctrl, with_value(1, kInf), rc, 1100); // past the 1 s hold
    rc.link_ok = true;                        // the link back, ARM still on: too late
    ctrl.update(still(), rc, kDt);
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
}

TEST_CASE("flight controller: with zero inputs it stays stopped", "[flight_controller]") {
    fc::FlightController ctrl;
    run(ctrl, fc::ImuSample{}, fc::RcInput{}, 3000);
    CHECK(ctrl.state().arm_state == fc::ArmState::Disarmed);
    CHECK(ctrl.state().arm_block == fc::ArmBlock::NoLink);
    CHECK(stopped(ctrl.state().motors));
    CHECK_FALSE(ctrl.state().imu_fault);
    CHECK(std::isfinite(ctrl.state().attitude.w));
}
