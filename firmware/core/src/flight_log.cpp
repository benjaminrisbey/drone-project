#include "fw/flight_log.hpp"

#include "fw/battery.hpp"

#include <proto/dshot.hpp>

#include <algorithm>
#include <cmath>

namespace fw {

namespace {

// Betaflight's scales between its PID numbers and the mixer (flight/pid.h): for the header's
// rollPID and the like, as firmware/bsp/lucid_h7/betaflight-tune.txt works them the other way.
constexpr float kPtermScale = 0.032029F;
constexpr float kItermScale = 0.244381F;
constexpr float kDtermScale = 0.000529F;
constexpr float kFeedforwardScale = 0.013754F * 0.01F; // FEEDFORWARD_SCALE, and F a percentage
// What the version and the sign of the header's revision say: the firmware's, and that the
// fields are Betaflight 4.5's, which is what Blackbox Explorer reads them as.
constexpr std::string_view kAsBetaflight = " (as Betaflight 4.5.0) ";
// Betaflight's "rates_type" for its Actual rates.
constexpr std::int32_t kRatesActual = 3;

std::int32_t whole(float v) noexcept {
    return static_cast<std::int32_t>(std::lround(v));
}

// Ours to Betaflight's axes: x the same, y and z the other way.
std::array<std::int32_t, 3> betaflight_axes(fc::Vec3 v, float scale) noexcept {
    return {whole(v.x * scale), whole(-v.y * scale), whole(-v.z * scale)};
}

std::array<std::int32_t, 3> terms(const std::array<fc::PidTerms, 3>& pid,
                                  float fc::PidTerms::* term) noexcept {
    return betaflight_axes({.x = pid[0].*term, .y = pid[1].*term, .z = pid[2].*term}, 1000.0F);
}

bool same(const proto::BlackboxSlow& a, const proto::BlackboxSlow& b) noexcept {
    return a.flight_mode_flags == b.flight_mode_flags && a.state_flags == b.state_flags &&
           a.failsafe_phase == b.failsafe_phase && a.rx_signal_received == b.rx_signal_received &&
           a.rx_flight_channels_valid == b.rx_flight_channels_valid;
}

} // namespace

proto::BlackboxMain flight_log_frame(std::uint32_t iteration, const FlightLogStep& step) noexcept {
    const fc::State& s = *step.state;
    const fc::RcInput& rc = *step.rc;
    proto::BlackboxMain m;
    m.iteration = iteration;
    m.time_us = step.time_us;
    m.p = terms(s.pid, &fc::PidTerms::p);
    m.i = terms(s.pid, &fc::PidTerms::i);
    m.d = terms(s.pid, &fc::PidTerms::d);
    m.f = terms(s.pid, &fc::PidTerms::f);
    m.rc_command = {whole(rc.roll * 500.0F), whole(rc.pitch * 500.0F), whole(-rc.yaw * 500.0F),
                    whole(1000.0F + (rc.throttle * 1000.0F))};
    const auto rates = betaflight_axes(s.rate_setpoint_dps, 1.0F);
    m.setpoint = {rates[0], rates[1], rates[2], whole(s.command.throttle * 1000.0F)};
    m.vbat_cv = (static_cast<std::int32_t>(step.battery_mv) + 5) / 10;
    m.gyro = betaflight_axes(s.gyro_dps, 1.0F);
    m.gyro_raw = betaflight_axes(s.gyro_raw_dps, 1.0F);
    // As it was read, not as the estimator filters it: so that a log shows how hard the motors
    // shake it, and the estimator can be run again over the log, reading for reading.
    m.acc = betaflight_axes(s.accel_g, static_cast<float>(proto::kBlackboxAcc1G));
    for (std::size_t i = 0; i < m.motor.size(); ++i) {
        m.motor[i] = proto::dshot_throttle(step.motors[i]);
    }
    return m;
}

proto::BlackboxSlow flight_log_slow(const FlightLogStep& step) noexcept {
    const fc::State& s = *step.state;
    const bool failsafe = s.arm_state == fc::ArmState::Failsafe;
    // In failsafe it is armed still: the motors may be turning.
    const bool armed = s.arm_state != fc::ArmState::Disarmed;
    return {.flight_mode_flags = (armed ? proto::kBlackboxArmMode : 0U) |
                                 (s.mode == fc::Mode::Angle ? proto::kBlackboxAngleMode : 0U) |
                                 (failsafe ? proto::kBlackboxFailsafeMode : 0U),
            .failsafe_phase =
                failsafe ? proto::kBlackboxFailsafeRxLossDetected : proto::kBlackboxFailsafeIdle,
            .rx_signal_received = step.link_ok,
            .rx_flight_channels_valid = step.link_ok};
}

namespace {

// The battery as the log begins, in hundredths of a volt. The one line of the header that
// isn't known ahead.
void battery_line(proto::BlackboxHeader& h, std::uint16_t battery_mv) noexcept {
    h.line("vbatref", (static_cast<std::int32_t>(battery_mv) + 5) / 10);
}

// Every other line.
void header_but_battery(proto::BlackboxHeader& h, const fc::Config& cfg,
                        std::string_view firmware_version, std::string_view board,
                        std::uint32_t steps_a_frame) noexcept {
    h.start(steps_a_frame);
    h.line("Firmware type", "Cleanflight");
    // "drone-project <version> (as Betaflight 4.5.0) <board>"
    std::array<char, 96> revision{};
    std::size_t n = 0;
    for (const std::string_view part :
         {std::string_view{"drone-project "}, firmware_version, kAsBetaflight, board}) {
        for (const char c : part) {
            if (n < revision.size()) {
                revision[n++] = c;
            }
        }
    }
    h.line("Firmware revision", std::string_view{revision.data(), n});
    h.line("Board information", board);
    h.line("Log start datetime", "0000-01-01T00:00:00.000+00:00"); // no clock: no date
    h.line("Craft name", "");
    h.line("maxthrottle", 2000);
    h.line_hex("gyro_scale", 0x3F800000U); // 1.0: gyroADC is in deg/s
    h.line("motorOutput", {proto::kDshotThrottleMin, proto::kDshotThrottleMax});
    h.line("acc_1G", proto::kBlackboxAcc1G);
    h.line("vbatscale", 110);
    // The cell's lowest, warning and highest voltages, in hundredths of a volt: the gauge's own
    // lowest and highest, and Betaflight's warning between them.
    h.line("vbatcellvoltage", {static_cast<std::int32_t>(BatteryGauge::kCellEmptyMv / 10U), 350,
                               static_cast<std::int32_t>(BatteryGauge::kCellFullMv / 10U)});
    h.line("looptime", whole(cfg.loop_dt * 1e6F));
    h.line("gyro_sync_denom", 1);
    h.line("pid_process_denom", 1);
    const fc::RateConfig& r = cfg.rates;
    h.line("rates_type", kRatesActual);
    h.line("rc_rates", {whole(r.center_dps.x / 10.0F), whole(r.center_dps.y / 10.0F),
                        whole(r.center_dps.z / 10.0F)});
    h.line("rc_expo",
           {whole(r.expo.x * 100.0F), whole(r.expo.y * 100.0F), whole(r.expo.z * 100.0F)});
    h.line("rates", {whole(r.max_rate_dps.x / 10.0F), whole(r.max_rate_dps.y / 10.0F),
                     whole(r.max_rate_dps.z / 10.0F)});
    const auto pid = [&h](std::string_view name, const fc::PidGains& g) {
        h.line(name, {whole(g.kp * 1000.0F / kPtermScale), whole(g.ki * 1000.0F / kItermScale),
                      whole(g.kd * 1000.0F / kDtermScale)});
    };
    pid("rollPID", r.roll);
    pid("pitchPID", r.pitch);
    pid("yawPID", r.yaw);
    h.line("ff_weight", {whole(r.roll.kf * 1000.0F / kFeedforwardScale),
                         whole(r.pitch.kf * 1000.0F / kFeedforwardScale),
                         whole(r.yaw.kf * 1000.0F / kFeedforwardScale)});
    // The parts of Betaflight's feedforward that are built in as its defaults
    // (fc/stick_shaper.cpp): two readings averaged, and its smoothing, jitter, boost and
    // full-stick limit.
    h.line("feedforward_averaging", 1);
    h.line("feedforward_smooth_factor", 65);
    h.line("feedforward_jitter_factor", 7);
    h.line("feedforward_boost", 15);
    h.line("feedforward_max_rate_limit", 90);
    // I-term relax: on roll and pitch (1), by the setpoint (1). Off with no cut-off.
    h.line("iterm_relax", r.iterm_relax_cutoff_hz > 0.0F ? 1 : 0);
    h.line("iterm_relax_type", 1);
    h.line("iterm_relax_cutoff", whole(r.iterm_relax_cutoff_hz));
    // Throttle PID attenuation: of D alone (1), from a throttle in Betaflight's 1000 to 2000.
    h.line("tpa_mode", 1);
    h.line("tpa_rate", whole(r.tpa_rate * 100.0F));
    h.line("tpa_breakpoint", whole(1000.0F + (r.tpa_breakpoint * 1000.0F)));
    h.line("rc_smoothing", 1);
    h.line("rc_smoothing_auto_factor", whole(cfg.sticks.smoothing_factor));
    h.line("rc_smoothing_auto_factor_throttle", whole(cfg.sticks.smoothing_factor));
    h.line("gyro_lpf1_static_hz", whole(cfg.gyro_cutoff_hz));
    h.line("dterm_lpf1_static_hz", whole(r.roll.d_cutoff_hz));
    // In hundredths of a hertz, as Betaflight writes it. Its accSmooth is the accelerometer after
    // this filter; ours is the reading before it (flight_log_frame()), and the header still says
    // what the estimator's filter was.
    h.line("acc_lpf_hz", whole(cfg.attitude.accel_cutoff_hz * 100.0F));
    h.line("dshot_idle_value", whole(cfg.motor_idle * 10000.0F));
    h.line("debug_mode", 0);
}

} // namespace

void flight_log_header(proto::BlackboxHeader& h, const fc::Config& cfg,
                       std::string_view firmware_version, std::string_view board,
                       std::uint16_t battery_mv, std::uint32_t steps_a_frame) noexcept {
    header_but_battery(h, cfg, firmware_version, board, steps_a_frame);
    battery_line(h, battery_mv);
}

void FlightLog::prepare(const fc::Config& cfg, std::uint32_t config_version) noexcept {
    proto::BlackboxHeader h{header_};
    header_but_battery(h, cfg, firmware_version_, board_, steps_a_frame_);
    header_size_ = h.size();
    header_version_ = config_version;
}

bool FlightLog::put(std::span<const std::uint8_t> bytes) noexcept {
    if (bytes.empty() || writer_.room() < bytes.size()) {
        return false;
    }
    writer_.append(bytes);
    return true;
}

// The step's main frame, and only if it surely fits: one encoded and then left out would leave
// the reader's history behind the encoder's. If not, the next one that fits starts afresh, and
// says first that frames were left out: Betaflight's decoder reads nothing more of a log whose
// loop count jumps 5000 steps unannounced.
void FlightLog::main_frame(const FlightLogStep& step) noexcept {
    const std::size_t needed =
        proto::kBlackboxMaxFrame + (gap_ ? proto::kBlackboxResumeEventMax : 0U);
    if (writer_.room() < needed) {
        ++dropped_;
        encoder_.reset();
        gap_ = true;
        return;
    }
    if (gap_) {
        const std::size_t resumed =
            proto::BlackboxEncoder::resume_event(iteration_, step.time_us, frame_);
        (void)put(std::span{frame_}.first(resumed));
        gap_ = false;
    }
    const std::size_t n = encoder_.main(flight_log_frame(iteration_, step), frame_);
    (void)put(std::span{frame_}.first(n));
}

void FlightLog::step(const FlightLogStep& step, const fc::Config& cfg,
                     std::uint32_t now_ms) noexcept {
    const fc::ArmState state = step.state->arm_state;
    const bool flying = state != fc::ArmState::Disarmed;

    if (!logging_ && flying && last_state_ == fc::ArmState::Disarmed &&
        writer_.state() == LogFileWriter::State::Ready) {
        writer_.begin(now_ms);
        logging_ = true;
        iteration_ = 0;
        dropped_ = 0;
        gap_ = false;
        encoder_.reset();
        if (!prepared_for(step.config_version)) {
            prepare(cfg, step.config_version);
        }
        (void)put(std::span{header_}.first(header_size_));
        std::array<std::uint8_t, 32> battery{};
        proto::BlackboxHeader h{battery};
        battery_line(h, step.battery_mv);
        (void)put(std::span{battery}.first(h.size()));
        last_slow_ = flight_log_slow(step);
        (void)put(std::span{frame_}.first(proto::BlackboxEncoder::slow(last_slow_, frame_)));
    }

    if (logging_ && flying) {
        // A frame every steps_a_frame_ steps.
        if (iteration_ % steps_a_frame_ == 0) {
            main_frame(step);
        }
        ++iteration_;
        const proto::BlackboxSlow slow = flight_log_slow(step);
        if (!same(slow, last_slow_) &&
            put(std::span{frame_}.first(proto::BlackboxEncoder::slow(slow, frame_)))) {
            last_slow_ = slow;
        }
    } else if (logging_) {
        // Disarmed: why, then the end of the log, and the file closed.
        std::uint32_t reason = proto::kBlackboxDisarmSwitch;
        if (step.state->arm_block == fc::ArmBlock::RunawayTakeoff) {
            reason = proto::kBlackboxDisarmRunawayTakeoff;
        } else if (last_state_ == fc::ArmState::Failsafe) {
            reason = proto::kBlackboxDisarmFailsafe;
        }
        (void)put(std::span{frame_}.first(proto::BlackboxEncoder::disarm_event(reason, frame_)));
        (void)put(std::span{frame_}.first(proto::BlackboxEncoder::end_event(frame_)));
        writer_.end();
        logging_ = false;
    }
    last_state_ = state;
}

} // namespace fw
