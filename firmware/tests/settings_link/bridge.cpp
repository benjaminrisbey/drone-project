// A stand-in for the firmware's main loop, for scripts/check-settings-link.sh: bytes from
// standard input go to the firmware's settings link, and its answers go to standard output. The
// settings page's own code talks to it (configurator/tests/firmware.test.ts), which checks the two
// ends of the link against each other on the PC.
//
//   settings_link_bridge [--armed | --failsafe] [--no-save] [--changed] [--trimmed]
//                        [--calibration-moved | --calibration-not-level]
//                        [--live-example-1 | --live-example-2 | --live-example-3]
//                        [--fault-undefined-instruction | --fault-bus-error]
//                        [--startup-failures | --startup-partly]

#include <fw/fault_report.hpp>
#include <fw/live_data.hpp>
#include <fw/motor_test.hpp>
#include <fw/settings_link.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string_view>

namespace {

// The two faults in packets.txt's FAULT replies.
constexpr fw::FaultReport kUndefinedInstruction{.pc = 0x08001234U,
                                                .lr = 0x08000F57U,
                                                .xpsr = 0x01000000U,
                                                .cfsr = 0x00010000U,
                                                .hfsr = 0x40000000U};
constexpr fw::FaultReport kBusError{.pc = 0x08002468U,
                                    .lr = 0x080024ABU,
                                    .xpsr = 0x0100000FU,
                                    .cfsr = 0x00008200U,
                                    .hfsr = 0x40000000U,
                                    .mmfar = 0x60000000U,
                                    .bfar = 0x60000000U};

// The samples in the three live replies of packets.txt, before the link encodes them.
fw::LiveData example_sample(int which) {
    fw::LiveData d;
    if (which == 1) { // "live reply"
        d.time_ms = 12345;
        d.arm_block = fw::LiveArmBlock::NoLink;
        d.angle_mode = true;
        d.attitude_deg = {.x = 1.5F, .y = -2.0F, .z = 90.0F};
        d.gyro_dps = {.x = 12.3F, .y = -4.5F, .z = 0.7F};
        d.rate_target_dps = {.x = 10.0F, .y = -5.0F, .z = 0.0F};
        d.motors = {0.125F, 0.13F, 0.12F, 0.128F};
        d.battery_mv = 16800;
        d.slowest_step_us = 180;
        d.log = fw::LiveLog::Ready;
        d.channels_us = {1500, 1500, 1000, 1500};
        d.channel_count = 4;
    } else if (which == 2) { // "live reply armed"
        d.time_ms = 600000;
        d.state = fc::ArmState::Armed;
        d.arm_block = fw::LiveArmBlock::None;
        d.link_up = true;
        d.sensor_fault = true;
        d.attitude_deg = {.x = -45.0F, .y = 30.5F, .z = -179.9F};
        d.gyro_dps = {.x = 250.0F, .y = -120.5F, .z = 5.0F};
        d.rate_target_dps = {.x = 300.0F, .y = -100.0F, .z = 0.0F};
        d.motors = {0.555F, 0.6F, 0.482F, 1.0F};
        d.battery_mv = 14800;
        d.slowest_step_us = 412;
        d.missed_steps = 3;
        d.log = fw::LiveLog::Logging;
        d.log_frames_dropped = 7;
        d.log_write_retries = 4;
        d.card_starts = 3;
        d.motor_frames_skipped = 2;
        d.motor_restarts = 1;
    } else { // "live reply failsafe": every counter is past what its field can carry
        d.time_ms = 4294967295U;
        d.state = fc::ArmState::Failsafe;
        d.arm_block = fw::LiveArmBlock::None;
        d.angle_mode = true;
        d.motors = {0.3F, 0.3F, 0.3F, 0.3F};
        d.slowest_step_us = 70000;
        d.missed_steps = 70000;
        d.log = fw::LiveLog::Failed;
        d.log_frames_dropped = 70000;
        d.log_write_retries = 70000;
        d.card_starts = 70000;
        d.motor_frames_skipped = 70000;
        d.motor_restarts = 70000;
        d.channels_us = {988};
        d.channel_count = 1;
    }
    return d;
}

// The firmware around the link: settings held in memory, and live data the arguments choose.
class Host final : public fw::SettingsHost {
public:
    [[nodiscard]] bool changes_allowed() const override {
        return state == fc::ArmState::Disarmed;
    }
    [[nodiscard]] const fc::Config& config() const override {
        return cfg;
    }
    void apply(const fc::Config& c) override {
        cfg = c;
    }
    // No flash here: a save that starts has ended by the next time the link asks.
    bool save(const fc::Config& /*c*/) override {
        save_under_way = true;
        return true;
    }
    fw::SaveState save_state() override {
        if (!save_under_way) {
            return fw::SaveState::Idle;
        }
        save_under_way = false;
        return save_works ? fw::SaveState::Stored : fw::SaveState::Failed;
    }

    [[nodiscard]] fw::LiveData live() const override {
        if (live_example != 0) {
            return example_sample(live_example);
        }
        // A board on the bench: no radio, and each sample a tenth of a second after the last.
        time_ms_ += 100;
        fw::LiveData d;
        d.time_ms = time_ms_;
        d.state = state;
        d.arm_block =
            state == fc::ArmState::Disarmed ? fw::LiveArmBlock::NoLink : fw::LiveArmBlock::None;
        d.link_up = state == fc::ArmState::Armed;
        d.angle_mode = true;
        d.battery_mv = 16800;
        d.slowest_step_us = 180;
        d.log = fw::LiveLog::Ready;
        d.channels_us = {1500, 1500, 1000, 1500};
        d.channel_count = 4;
        return d;
    }

    [[nodiscard]] std::optional<fw::FaultReport> fault() const override {
        return fault_report;
    }
    [[nodiscard]] fw::StartUp start_up() const override {
        return started;
    }

    // The firmware's own motor test, so the page's code meets its real limit. No clock here:
    // nothing in the cross-check waits for a request to run out.
    std::array<float, 4> test_motors(const std::array<float, 4>& values) override {
        return motor_test.request(values, 0);
    }

    // No motors here, and no clock to send a change's frames by: each is taken as sent at once.
    bool set_motor_direction(std::size_t /*motor*/, bool /*reversed*/) override {
        return true;
    }

    // No IMU here: a measurement that starts has ended by the next time the link asks, as the
    // arguments choose.
    bool start_accel_calibration() override {
        measurement.state = calibration_ends;
        return true;
    }
    [[nodiscard]] fw::AccelCalibration accel_calibration() const override {
        return measurement;
    }

    // Nothing here to restart, and the settings page never asks.
    bool restart_into_loader() override {
        return false;
    }

    // No card here, and the settings page doesn't ask for logs yet.
    std::optional<std::size_t> logs(std::size_t /*first*/,
                                    std::span<fw::LogFile> /*out*/) override {
        return std::nullopt;
    }
    std::optional<std::size_t> read_log(std::uint32_t /*number*/, std::uint32_t /*offset*/,
                                        std::span<std::uint8_t> /*out*/) override {
        return std::nullopt;
    }

    fc::Config cfg{};
    fc::ArmState state{fc::ArmState::Disarmed};
    bool save_works{true};
    bool save_under_way{false};
    // What a calibration measures, and how it ends.
    fw::AccelCalibration measurement{.state = fc::AccelCalibrator::State::Idle,
                                     .offset_g = {.x = 0.028F, .y = -0.046F, .z = -0.012F}};
    fc::AccelCalibrator::State calibration_ends{fc::AccelCalibrator::State::Done};
    int live_example{0};
    std::optional<fw::FaultReport> fault_report;
    fw::StartUp started;
    fw::MotorTest motor_test;

private:
    mutable std::uint32_t time_ms_{60'000};
};

} // namespace

int main(int argc, char** argv) {
    Host host;
    host.started.saved_settings = fw::SettingsLoad::Loaded;
    host.started.restarted_by = fw::ResetCause::PowerOn;
    for (const std::string_view arg : std::span{argv, static_cast<std::size_t>(argc)}.subspan(1)) {
        if (arg == "--armed") {
            host.state = fc::ArmState::Armed;
        } else if (arg == "--failsafe") {
            host.state = fc::ArmState::Failsafe;
        } else if (arg == "--no-save") {
            host.save_works = false;
        } else if (arg == "--calibration-moved") {
            host.calibration_ends = fc::AccelCalibrator::State::Moved;
        } else if (arg == "--calibration-not-level") {
            host.calibration_ends = fc::AccelCalibrator::State::NotLevel;
        } else if (arg == "--trimmed") { // angle mode's trims set, for a calibration to clear
            host.cfg.angle.trim_roll_deg = 2.4F;
            host.cfg.angle.trim_pitch_deg = -1.4F;
        } else if (arg == "--changed") {
            host.cfg.angle.kp += 1.0F; // in use, and not what is saved
        } else if (arg == "--live-example-1") {
            host.live_example = 1;
        } else if (arg == "--live-example-2") {
            host.live_example = 2;
        } else if (arg == "--live-example-3") {
            host.live_example = 3;
        } else if (arg == "--fault-undefined-instruction") {
            host.fault_report = kUndefinedInstruction;
        } else if (arg == "--fault-bus-error") {
            host.fault_report = kBusError;
        } else if (arg == "--startup-failures") { // packets.txt's "startup reply failures"
            host.started.note(fw::StartUpPart::Motors, false);
            host.started.note(fw::StartUpPart::Battery, false);
            host.started.saved_settings = fw::SettingsLoad::OtherList;
            host.started.restarted_by = fw::ResetCause::Watchdog;
        } else if (arg == "--startup-partly") { // packets.txt's "startup reply partly"
            host.started.saved_settings = fw::SettingsLoad::Partly;
            host.started.restarted_by = fw::ResetCause::Software;
        } else if (arg == "--startup-clock") { // packets.txt's "startup reply clock"
            host.started.note(fw::StartUpPart::Clock, false);
            host.started.saved_settings = fw::SettingsLoad::Damaged;
        } else {
            std::fputs("settings_link_bridge: unknown argument\n", stderr);
            return 2;
        }
    }
    fw::SettingsLink link{host, "0.1.0", "TBS-LUCID-H7", fc::Config{}};

    std::array<std::uint8_t, proto::kMspMaxPacket> answer{};
    std::uint8_t byte = 0;
    while (std::fread(&byte, 1, 1, stdin) == 1) {
        std::size_t size = link.on_byte(byte, answer);
        if (size == 0) {
            size = link.poll(
                answer); // the rest of the loop's pass: a save's or a calibration's answer
        }
        if (size > 0) {
            std::fwrite(answer.data(), 1, size, stdout);
            std::fflush(stdout);
        }
    }
    return 0;
}
