// The flight-controller firmware. Every board runs this same program; what is wired where is in
// its bsp/<board>/board.hpp.
//
// Start-up: clocks, timers, motors (stopped), what the fault handler left if the last run
// crashed, settings from flash, serial ports, the battery's voltage, the microSD card, then the
// IMU. Then the
// loop, for ever:
//   - take what the receiver sent (CRSF) and what the settings page asked (MSP, answered at once),
//     keep the battery's voltage up to date, and now and then send it back through the receiver
//     for the radio to show (CRSF telemetry);
//   - when the IMU has a new sample (its data-ready pin interrupts once for each: 8000 times a
//     second on our board, the rate its driver sets and names as kSampleHz), run one step: read
//     the IMU, turn the channels into sticks, FlightController::update, send the motors.
// A step is then 125 us, of which the step itself takes 50, and the loop goes round at least
// once between two. So nothing in the loop may take long: what would (reading the card, a save)
// is done a little each time round, or only while disarmed, when a late step costs nothing.
// With no IMU found, the millisecond tick paces the steps instead and every sample is a sensor
// fault, so the motors stay stopped but the settings link and the receiver still work. The same
// happens if the IMU stops interrupting later: the steps go on, so the ARM switch and failsafe
// still work and the motors are told to stop, rather than all of it stopping with the IMU.
// Disarmed with the radio link lost, the motors beep now and then, to find the quad by
// (fw/beacon.hpp). From arming to disarming the steps are logged, a thousand of them a second,
// in Betaflight's format, to a file on the microSD card (fw/flight_log.hpp), written in the
// background by the loop; the next log is got ready while disarmed, a sector of the card each
// time round, and its header built then too. Each step feeds the
// chip's watchdog, which restarts the chip if the steps stop for longer than kWatchdogMs.
// While the settings page's motor test runs (disarmed only), its values go to the motors instead.
// And the loop ends one way: on a board that has a loader, the settings link can ask for a restart
// into it (LOADER, disarmed only), for the next program.

#include "board.hpp"
#include "devices/crsf_receiver.hpp"
#include "hal/battery.hpp"
#include "hal/fault.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/sd_card.hpp"
#include "hal/spi.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"
#include "hal/uart.hpp"

#include <fc/flight_controller.hpp>
#include <fc/version.hpp>
#include <fw/battery.hpp>
#include <fw/beacon.hpp>
#include <fw/card_watch.hpp>
#include <fw/fat32.hpp>
#include <fw/fault_report.hpp>
#include <fw/flight_log.hpp>
#include <fw/imu_convert.hpp>
#include <fw/live_data.hpp>
#include <fw/motor_direction.hpp>
#include <fw/motor_test.hpp>
#include <fw/rc_mapping.hpp>
#include <fw/settings_link.hpp>
#include <fw/settings_store.hpp>
#include <proto/crsf.hpp>
#include <proto/dshot.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

// For the debugger (docs/firmware/1-building-and-flashing.md, "Seeing what it's doing"), so
// outside the anonymous namespace where it finds them by name.
volatile std::uint32_t g_slowest_step_us = 0;  // the longest a step has taken
volatile std::uint32_t g_missed_steps = 0;     // samples that arrived while the last was waiting
volatile std::uint32_t g_steps = 0;            // steps run since start-up
volatile std::uint8_t g_imu_who_am_i = 0;      // what the IMU's identity register read
volatile bool g_imu_ok = false;                // the IMU answered and was set up
volatile std::uint32_t g_imu_silent_steps = 0; // steps the tick ran because the IMU had stopped

namespace {

// After a request from the settings page, no arming for this long
// (docs/firmware/3-settings-link.md).
constexpr std::uint32_t kToolHoldMs = 2000;
// How long LOADER's reply is given to reach the computer before the restart. It is nine bytes,
// and the computer collects it within a millisecond or two of asking.
constexpr std::uint32_t kLoaderReplyMs = 100;
// A step a sample of the IMU's: the control loop's rate is the rate the IMU's driver set the
// chip up for.
constexpr std::uint32_t kStepHz = board::ImuDriver::kSampleHz;
constexpr float kStepDt = 1.0F / static_cast<float>(kStepHz);
// The flight log's frames, a thousand a second whatever the rate, are one every this many
// steps.
constexpr std::uint32_t kStepsAMs = kStepHz / 1000U;
static_assert(kStepHz >= 1000U && kStepHz % 1000U == 0, "a whole number of steps a millisecond");
// A step's dt is measured, but held inside this range: no shorter than half a step, and, in
// case samples went missing or the loop was kept from a step (it is, by a card read, while
// disarmed), no longer than this.
constexpr float kMinDt = 0.5F * kStepDt;
constexpr float kMaxDt = 0.004F;
// Ticks (a millisecond each) with no sample from the IMU before the tick runs the steps itself.
// The IMU samples at least as often as the tick, on a different clock, so two ticks can come
// with at most one sample between them missing; a third means the IMU has stopped. The tick's
// steps are a millisecond apart whatever the IMU's rate was: they read nothing, and only keep
// the radio, the watchdog and "motors stop" going.
constexpr std::uint32_t kImuSilentTicks = 3;
// The watchdog restarts the chip, and with that the motors' outputs stop, if no step has run
// for this long. A step comes every 125 us, and each one feeds it. A save, a second or two,
// doesn't hold the steps up: the flash's driver does it a piece at a time
// (hal::settings_flash_step). The wait before a restart into the loader does hold them up, so
// it starts by feeding it (leave_for_the_loader).
constexpr std::uint32_t kWatchdogMs = 250;
static_assert(kLoaderReplyMs + 50U <= kWatchdogMs,
              "the wait for LOADER's reply to go must fit inside one feeding of the watchdog");
// The most time one pass of the loop spends reading the card, for the settings page's requests
// and for getting the next log ready: a read asked for later in the pass is refused. Reading
// waits for the card, and what is on the card decides how many reads a request takes, so this,
// not the card, is what keeps the steps coming. Nothing that waits for the card feeds the
// watchdog: the last read of a pass can start this long into it and last as long as the card
// driver allows, and the step that follows still feeds the watchdog in time.
constexpr std::uint32_t kCardReadsMs = 75;
static_assert(kCardReadsMs + hal::SdCard::kMostReadMs + 25U <= kWatchdogMs,
              "a pass's card reads, with the last at its slowest, must leave the watchdog fed");
// At start-up the first log is got ready before the IMU's samples start, since a sample that
// comes while the card is being read counts as missed: for this long at most. A card that needs
// longer (a long folder, a full FAT) is finished by the loop, like every later log.
constexpr std::uint32_t kStartUpCardMs = 500;
// The most bytes from the settings link taken in one pass of the loop, so that a computer
// sending without pause can't hold the steps up.
constexpr int kSettingsBytesPerPass = 64;
// The battery goes back to the receiver for the radio at most this often, as Betaflight's does
// (telemetry/crsf.c: every frame in 100 ms).
constexpr std::uint32_t kTelemetryEveryMs = 100;

board::SettingsPort g_settings_port; // a serial port, or the board's USB socket
hal::Uart g_receiver_uart;
hal::SpiBus g_imu_bus;
hal::SpiDevice g_imu_spi{g_imu_bus, board::kImuCs};
board::ImuDriver g_imu{g_imu_spi};
hal::Motors g_motors;
hal::Battery g_battery;
fw::BatteryGauge g_battery_gauge{board::kBatteryCells};
devices::CrsfReceiver g_receiver{g_receiver_uart};
// The controller, told the step it will be given and how many gyro readings make the second
// its calibration averages. The saved settings are put in at start-up (main()).
fc::FlightController g_controller{[] {
    fc::Config cfg;
    cfg.loop_dt = kStepDt;
    cfg.calibration.samples = kStepHz;
    return cfg;
}()};
fw::MotorTest g_motor_test;
fw::MotorDirection g_motor_direction;
fw::DshotBeacon g_beacon;
// What the motors were last sent: the flight controller's outputs, or the motor test's values.
std::array<float, 4> g_motor_commands{};
// What the fault handler wrote down before the restart that began this run, if any.
std::optional<fw::FaultReport> g_last_fault;
fw::StartUp g_start_up; // which parts didn't start, and how the saved settings loaded
// A save under way (Host::save): the record the flash's driver is storing, which must stay as it
// is until the save ends, and whether there is one.
std::array<std::uint8_t, fw::kSettingsRecordSize> g_settings_record{};
bool g_saving = false;
// Measures the accelerometer's level offsets when the settings link asks (CALIBRATE): step()
// feeds it the readings, and the link takes its answer.
fc::AccelCalibrator g_accel_calibrator;

// The flight log's buffers, where the card's DMA reaches (the linker script's .dma_buffers): the
// log's bytes on their way to the card, 128 KiB, three seconds of them, for the card's pauses;
// a sector for the file system's sectors as they are written; one of scratch for finding the
// volume and planning a log; and two for reading a log back, which hold what they last read.
constexpr std::size_t kLogRingSectors = 256;
alignas(32) [[gnu::section(
    ".dma_buffers")]] std::array<std::uint8_t, kLogRingSectors * fw::kSector> g_log_ring;
alignas(32) [[gnu::section(".dma_buffers")]] std::array<std::uint8_t, fw::kSector> g_log_meta;
alignas(32) [[gnu::section(".dma_buffers")]] std::array<std::uint8_t, fw::kSector> g_card_scratch;
alignas(32) [[gnu::section(".dma_buffers")]] std::array<std::uint8_t, fw::kSector> g_read_sector;
alignas(32) [[gnu::section(".dma_buffers")]] std::array<std::uint8_t, fw::kSector> g_read_fat;

hal::SdCard g_card;

// The card read, waiting for it: only while disarmed, and for no longer than was allowed.
class CardSectors final : public fw::SectorDevice {
public:
    // From now, reads are answered for `ms`; after that they fail until this is called again.
    void allow(std::uint32_t ms) noexcept {
        from_ms_ = hal::millis();
        allowed_ms_ = ms;
    }
    // Whether the time allow() gave is used up: a read asked for now would be refused.
    [[nodiscard]] bool spent() const noexcept {
        return hal::millis() - from_ms_ >= allowed_ms_;
    }
    bool read(std::uint32_t lba, fw::SectorBuffer out) override {
        if (spent()) {
            return false;
        }
        return g_card.read(lba, out);
    }

private:
    std::uint32_t from_ms_{};
    std::uint32_t allowed_ms_{}; // none, until allow()
};

// The card written in the background: while flying.
class CardWrites final : public fw::AsyncSectorDevice {
public:
    bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) override {
        return g_card.start_write(lba, data);
    }
    State poll() override {
        switch (g_card.poll()) {
        case hal::SdCard::Write::Idle:
            return State::Idle;
        case hal::SdCard::Write::Busy:
            return State::Busy;
        case hal::SdCard::Write::Failed:
        case hal::SdCard::Write::Gone:
            break;
        }
        // Either way this write went wrong. A card that is gone refuses the next one, and
        // the writer, sending it again, soon gives the log up.
        return State::Failed;
    }
};

// The card started again, a step at a time: for the watch kept on it.
class CardStarts final : public fw::WatchedCard {
public:
    bool answers() override {
        return g_card.answers();
    }
    void begin_start() override {
        g_card.begin(board::kSdCard);
    }
    Start step_start() override {
        switch (g_card.step()) {
        case hal::SdCard::Start::Working:
            return Start::Working;
        case hal::SdCard::Start::Ready:
            return Start::Ready;
        case hal::SdCard::Start::Failed:
            break;
        }
        return Start::Failed;
    }
};

CardSectors g_card_sectors;
CardWrites g_card_writes;
CardStarts g_card_starts;
fw::CardWatch g_card_watch;
std::optional<fw::Fat32> g_volume;
fw::VolumeFinder g_volume_finder;
fw::LogPlanner g_log_planner;
fw::LogFileWriter g_log_writer{g_log_ring, g_log_meta};
fw::FlightLog g_flight_log{g_log_writer, fc::version(), board::kName, kStepsAMs};
// Where the next log's run of free clusters is looked for from: after the last log.
std::uint32_t g_log_from_cluster = 2;
// The log being read back over the settings link, and which it is.
fw::FileReader g_log_reader;
std::optional<std::uint32_t> g_log_reader_number;

// Set by the IMU's interrupt (or the tick, with no IMU or one that has stopped), cleared by the
// step it starts. g_sample_from_imu says which: only the IMU's means there is a reading to take.
volatile bool g_sample_due = false;
volatile std::uint32_t g_sample_us = 0;
volatile bool g_sample_from_imu = false;
volatile std::uint32_t g_ticks_without_sample = 0; // up to kImuSilentTicks

std::uint32_t g_last_tool_ms = 0;
bool g_tool_seen = false;
// Holds the ARM switch off after a tool talked, until the pilot turns the real switch off: so the
// end of the hold can't look like the switch being flipped on.
bool g_arm_hold = false;
bool g_link_ok = false;
// The settings link has asked for a restart into the chip's loader, and been told yes.
bool g_loader_asked = false;
// The receiver's frames of channels counted when the battery was last looked at for telemetry,
// and when it was last sent.
std::uint32_t g_telemetry_frames = 0;
std::uint32_t g_telemetry_ms = 0;

void sample_due(bool from_imu) {
    if (g_sample_due) {
        g_missed_steps = g_missed_steps + 1;
    }
    g_sample_us = hal::micros();
    g_sample_from_imu = from_imu;
    g_sample_due = true;
}

// The IMU's data-ready interrupt.
void on_sample_ready() {
    g_ticks_without_sample = 0;
    sample_due(true);
}

// The millisecond tick. Its priority is below the IMU's interrupt, which mustn't land between
// counting and setting the sample due.
void on_tick() {
    if (!g_imu_ok) {
        sample_due(false);
        return;
    }
    const hal::CriticalSection lock;
    if (g_ticks_without_sample < kImuSilentTicks) {
        g_ticks_without_sample = g_ticks_without_sample + 1;
    }
    if (g_ticks_without_sample >= kImuSilentTicks) {
        g_imu_silent_steps = g_imu_silent_steps + 1;
        sample_due(false);
    }
}

bool tool_talking(std::uint32_t now_ms) {
    return g_tool_seen && (now_ms - g_last_tool_ms) < kToolHoldMs;
}

// Sends the settings link's answer, and starts the hold on arming from it: every answer goes
// through here, the ones that come at once and the ones that come when a save or a calibration
// has ended. `now_ms` is the loop's `now`, not a fresh hal::millis(): this pass's step compares
// with the same `now`, so the hold starts at once, even if the count just ticked on.
void answer_the_tool(std::span<const std::uint8_t> answer, std::uint32_t now_ms) {
    (void)g_settings_port.write(answer);
    g_last_tool_ms = now_ms;
    g_tool_seen = true;
}

// Sends all four motors "stop", for certain, before the loop stops sending them anything. The
// motor driver skips a frame that is asked for while the last is still going out (27 us at
// DShot600, twice that at DShot300), and the last may have carried the motor test's values. So
// this asks twice, far enough apart that the second can't be skipped.
void send_stop() {
    g_motor_commands = {};
    g_motors.write(g_motor_commands);
    hal::delay_us(200);
    g_motors.write(g_motor_commands);
}

// Begins getting the next log ready: at start-up, and once each log is done.
void plan_next_log() {
    g_log_reader_number.reset(); // the folder is about to change
    if (g_volume) {
        g_log_planner.start(*g_volume, g_log_from_cluster);
    }
}

// Whether the next log is still being got ready.
bool readying_next_log() {
    return g_volume_finder.state() == fw::VolumeFinder::State::Working ||
           g_log_planner.state() == fw::LogPlanner::State::Working ||
           g_log_writer.state() == fw::LogFileWriter::State::Preparing;
}

// Moves that on by one sector of the card: first the card's volume, if it was just started
// (three sectors at most), then where the log goes (the planner reads the folder and the FAT),
// then the sectors it will change (the writer keeps them as they were).
// Each read waits for the card, a millisecond or two, so only while disarmed: one that arms
// before the log is ready flies without one, and this goes on from where it was afterwards.
// And only while this pass has reading time left: with none, the read would be refused, which
// the three would take for a card that can't be read, and give up for good. It waits a pass.
// If the card can't be read or has no room, there is no log on it: until the next start-up, or
// until the card stops answering and one is started again (watch_card). Which of these it is,
// the settings page is told (LIVE's flight log: fw::live_log).
void ready_next_log(bool disarmed) {
    if (!disarmed || g_card_sectors.spent()) {
        return;
    }
    if (g_volume_finder.state() == fw::VolumeFinder::State::Working) {
        if (g_volume_finder.step(g_card_sectors, g_card_scratch) == fw::VolumeFinder::State::Done) {
            // The next log's place is looked for from where the card says its first free
            // cluster is.
            g_volume = g_volume_finder.volume();
            g_log_from_cluster = g_volume->next_free_hint;
            plan_next_log();
        }
    } else if (g_log_planner.state() == fw::LogPlanner::State::Working) {
        if (g_log_planner.step(g_card_sectors, g_card_scratch) == fw::LogPlanner::State::Done) {
            g_log_writer.start_prepare(*g_volume, g_log_planner.plan());
        }
    } else if (g_log_writer.state() == fw::LogFileWriter::State::Preparing) {
        g_log_writer.prepare_step(g_card_sectors);
    }
}

// A card has just been started: its volume is looked for, a sector each time round
// (ready_next_log). Not all three sectors at once, as it was: they shared one pass's reading
// time, and a card slow to answer its first reads was refused the later ones, and was then
// taken for a card with no volume until the next start-up.
void mount_card() {
    g_volume.reset();
    g_volume_finder.start();
}

// The card has stopped answering: nothing that was known of it holds. A log that was ready
// isn't any more (none of it is on the card yet); one being written has failed by itself.
void drop_card() {
    g_volume.reset();
    g_volume_finder.stop();
    g_log_planner.stop();
    g_log_writer.abandon();
    g_log_reader_number.reset();
}

// Keeps watch on the card (fw/card_watch.hpp), while nothing else is using it: disarmed, with
// no log being written and no write going. One that has stopped answering, or wasn't in at
// start-up, is started again from here, a command each time round.
void watch_card(std::uint32_t now_ms) {
    const fw::LogFileWriter::State w = g_log_writer.state();
    if (g_controller.state().arm_state != fc::ArmState::Disarmed ||
        w == fw::LogFileWriter::State::Logging || w == fw::LogFileWriter::State::Ending ||
        g_card.poll() == hal::SdCard::Write::Busy) {
        return;
    }
    switch (g_card_watch.poll(g_card_starts, now_ms)) {
    case fw::CardWatch::Event::Lost:
        drop_card();
        break;
    case fw::CardWatch::Event::Found:
        mount_card();
        break;
    case fw::CardWatch::Event::None:
        break;
    }
}

// The card may be read over the settings link: there is one, the quad is disarmed, and no log is
// being written.
bool card_readable() {
    const fw::LogFileWriter::State w = g_log_writer.state();
    return g_volume.has_value() && g_controller.state().arm_state == fc::ArmState::Disarmed &&
           w != fw::LogFileWriter::State::Logging && w != fw::LogFileWriter::State::Ending;
}

class Host final : public fw::SettingsHost {
public:
    [[nodiscard]] bool changes_allowed() const override {
        return g_controller.state().arm_state == fc::ArmState::Disarmed;
    }

    [[nodiscard]] const fc::Config& config() const override {
        return g_controller.config();
    }

    void apply(const fc::Config& cfg) override {
        g_controller.set_config(cfg);
    }

    // Starts the save: the flash's driver takes it from here a step at a time (save_state),
    // and the loop goes on round, sending the motors their frames, through the second or two
    // the erase takes.
    bool save(const fc::Config& cfg) override {
        // One thing at a time: not while a motor's ESC is being told which way to turn.
        if (g_motor_direction.busy()) {
            return false;
        }
        const std::size_t size = fw::encode_settings(cfg, g_settings_record);
        if (size == 0 || !hal::settings_flash_begin(std::span{g_settings_record}.first(size))) {
            return false;
        }
        // Only ever disarmed (changes_allowed). A save has always ended the motor test, and
        // the settings page counts on it.
        g_motor_test.stop();
        g_saving = true;
        return true;
    }

    fw::SaveState save_state() override {
        switch (hal::settings_flash_step()) {
        case hal::FlashSave::Busy:
            return fw::SaveState::Busy;
        case hal::FlashSave::Stored:
            g_saving = false;
            // If the saved settings were found damaged at start-up, this is what lets it arm
            // again: the pilot has now chosen what is kept.
            g_start_up.note_saved();
            return fw::SaveState::Stored;
        case hal::FlashSave::Failed:
            g_saving = false;
            return fw::SaveState::Failed;
        case hal::FlashSave::Idle:
            break;
        }
        g_saving = false;
        return fw::SaveState::Idle;
    }

    [[nodiscard]] fw::LiveData live() const override {
        const std::uint32_t now = hal::millis();
        fw::LiveData live;
        live.time_ms = now;
        fw::fill_from_state(g_controller.state(), live);
        live.motors = g_motor_commands; // what was sent, the motor test's values included
        // A connected tool is always talking, so these, which need putting right whatever the
        // tool does, are shown rather than the tool's hold.
        if (live.state == fc::ArmState::Disarmed && live.arm_block != fw::LiveArmBlock::NoLink &&
            live.arm_block != fw::LiveArmBlock::Calibrating &&
            live.arm_block != fw::LiveArmBlock::Tilted &&
            live.arm_block != fw::LiveArmBlock::SensorFault &&
            live.arm_block != fw::LiveArmBlock::RunawayTakeoff) {
            if (tool_talking(now)) {
                live.arm_block = fw::LiveArmBlock::ToolTalking;
            } else if (g_arm_hold) {
                live.arm_block = fw::LiveArmBlock::SwitchNotCycled;
            }
        }
        // Before any of those: nothing the pilot does at the sticks will put this right.
        if (g_start_up.blocks_arming() && live.state == fc::ArmState::Disarmed) {
            live.arm_block = fw::LiveArmBlock::StartUpFault;
        }
        live.battery_mv = g_battery.millivolts(); // 0 on a board that can't measure it
        live.log = fw::live_log(g_volume.has_value(), g_log_planner.state(), g_log_writer.state(),
                                g_flight_log.full());
        live.log_frames_dropped = g_flight_log.dropped();
        live.log_write_retries = g_log_writer.retries();
        live.card_starts = g_card_watch.starts();
        live.motor_frames_skipped = g_motors.skipped();
        live.motor_restarts = g_motors.restarts();
        live.link_up = g_link_ok;
        live.slowest_step_us = g_slowest_step_us;
        live.missed_steps = g_missed_steps;
        if (g_receiver.rc_frames() > 0) {
            const auto channels = g_receiver.channels_us();
            live.channel_count = std::min(channels.size(), live.channels_us.size());
            std::copy_n(channels.begin(), live.channel_count, live.channels_us.begin());
        }
        return live;
    }

    [[nodiscard]] std::optional<fw::FaultReport> fault() const override {
        return g_last_fault;
    }

    [[nodiscard]] fw::StartUp start_up() const override {
        return g_start_up;
    }

    std::optional<std::size_t> logs(std::size_t first, std::span<fw::LogFile> out) override {
        if (!card_readable()) {
            return std::nullopt;
        }
        return fw::fat32_logs(g_card_sectors, *g_volume, out, g_card_scratch, first);
    }

    std::optional<std::size_t> read_log(std::uint32_t number, std::uint32_t offset,
                                        std::span<std::uint8_t> out) override {
        if (!card_readable()) {
            return std::nullopt;
        }
        if (g_log_reader_number != number) {
            // Found in the folder, then read from where it was left.
            const std::optional<fw::LogFile> found =
                fw::fat32_find_log(g_card_sectors, *g_volume, number, g_card_scratch);
            if (!found) {
                return std::nullopt;
            }
            g_log_reader.open(*g_volume, *found);
            g_log_reader_number = number;
        }
        return g_log_reader.read(g_card_sectors, offset, out, g_read_sector, g_read_fat);
    }

    // While a motor's ESC is being told which way to turn, every motor stays stopped: the ESC
    // takes the command only then. The reply says so, as the values used: all 0.
    std::array<float, 4> test_motors(const std::array<float, 4>& values) override {
        if (g_motor_direction.busy()) {
            g_motor_test.stop();
            return {};
        }
        return g_motor_test.request(values, hal::millis());
    }

    // The main loop sends the change's frames, one a millisecond. PWM has no commands to send
    // it with.
    bool set_motor_direction(std::size_t motor, bool reversed) override {
        if (board::kMotorProtocol == hal::MotorProtocol::Pwm ||
            !g_motor_direction.start(motor, reversed)) {
            return false;
        }
        g_motor_test.stop(); // an ESC takes the command only with its motor stopped
        return true;
    }

    // step() feeds the measurement from here on. Not without an IMU, nor before the gyro has
    // its bias, which is what the measurement tells "still" by; and one thing at a time, as
    // save() has it. The motor test ends: a turning motor shakes the accelerometer.
    bool start_accel_calibration() override {
        const fc::State& state = g_controller.state();
        if (!g_imu_ok || !state.calibrated || state.imu_fault || g_motor_direction.busy()) {
            return false;
        }
        g_motor_test.stop();
        g_accel_calibrator.start();
        return true;
    }

    [[nodiscard]] fw::AccelCalibration accel_calibration() const override {
        return {.state = g_accel_calibrator.state(), .offset_g = g_accel_calibrator.offset_g()};
    }

    // Only says yes: the main loop restarts once it has sent the reply (leave_for_the_loader).
    // Not while a motor's ESC is being told which way to turn, for the reason save() gives.
    bool restart_into_loader() override {
        if (!board::kHasLoader || g_motor_direction.busy()) {
            return false;
        }
        g_loader_asked = true;
        return true;
    }
};

// Leaves the bus, as unplugging would, if the settings link's port is one that can (USB): so the
// computer sees the device go before the loader comes, rather than taking the two for one.
template <typename Port> void leave_the_bus(Port& port) {
    if constexpr (requires { port.disconnect(); }) {
        port.disconnect();
    }
}

// LOADER's second half, with its reply already queued for sending: the firmware stops here, and
// the chip restarts into its own loader. On a board with no loader this is never reached.
void leave_for_the_loader() {
    // Only ever disarmed (changes_allowed), as a save is. End the motor test if it is running,
    // and send "stop": the last thing the ESC hears from this program. After the restart the
    // motor pins drive nothing, and an ESC that hears nothing keeps its motors stopped.
    g_motor_test.stop();
    g_motor_direction.stop();
    send_stop();
    // No step runs from here on, so nothing else feeds the watchdog. This pass of the loop may
    // already have waited for the card (kCardReadsMs, and a last read at its slowest): without
    // a feed here the wait below could run past kWatchdogMs, and the watchdog's restart goes
    // back into this firmware, not the loader.
    hal::watchdog_feed();
    hal::delay_ms(kLoaderReplyMs);
    leave_the_bus(g_settings_port);
    board::restart_into_loader();
}

// One control step, for the sample that arrived at `sample_us`: from the IMU, or from the tick
// standing in for an IMU that isn't there or has stopped.
void step(std::uint32_t sample_us, bool from_imu, std::uint32_t now_ms) {
    static std::uint32_t last_sample_us = 0;
    const std::uint32_t start_us = hal::micros();
    hal::watchdog_feed();

    fc::ImuSample imu{};
    fw::ImuRaw raw;
    // The tick's samples aren't read: a stopped IMU's registers hold its last reading, or the
    // values of one that has reset, and the controller would fly on either.
    if (g_imu_ok && from_imu && g_imu.read(raw)) {
        imu = fw::imu_sample(raw, board::ImuDriver::kGyroRange.counts_per_unit,
                             board::ImuDriver::kAccelRange.counts_per_unit, board::kImuAxes,
                             sample_us);
    } else {
        // No reading: a NaN makes the controller treat it as a sensor fault, motors off.
        imu.gyro_dps.x = std::numeric_limits<float>::quiet_NaN();
        imu.t_us = sample_us;
    }

    float dt = g_steps == 0 ? kStepDt : static_cast<float>(sample_us - last_sample_us) * 1e-6F;
    dt = std::clamp(dt, kMinDt, kMaxDt);
    last_sample_us = sample_us;

    g_link_ok = g_receiver.link_ok(now_ms);
    fc::RcInput rc = fw::rc_from_channels(g_receiver.channels_us(), g_link_ok);
    // So that the controller takes the sticks in once a frame, and can tell how often they come.
    rc.frame = g_receiver.rc_frames();
    // A motor's direction being sent counts as the tool still talking: it outlasts the 2 s hold,
    // and arming would cut it short, perhaps with the ESC turning the new way unsaved. So does a
    // save, which can outlast the hold too: no arming until the settings are stored. And so
    // does the accelerometer's calibration, which changes what "level" is when it ends.
    const bool measuring = g_accel_calibrator.state() == fc::AccelCalibrator::State::Measuring;
    const bool talking = tool_talking(now_ms) || g_motor_direction.busy() || g_saving || measuring;
    if (talking) {
        g_arm_hold = true;
    } else if (g_arm_hold && !rc.arm_switch) {
        g_arm_hold = false;
    }
    if (g_arm_hold && g_controller.state().arm_state == fc::ArmState::Disarmed) {
        rc.arm_switch = false;
    }
    // A part it can't fly without didn't start, or its saved settings were lost and none have
    // been saved since: the switch is never seen on.
    if (g_start_up.blocks_arming()) {
        rc.arm_switch = false;
    }

    const fc::MotorOutputs outputs = g_controller.update(imu, rc, dt);
    // While the motor test runs, its values instead. It runs only while disarmed, when the
    // outputs are all stopped anyway, and it ends itself if the quad arms.
    const bool disarmed = g_controller.state().arm_state == fc::ArmState::Disarmed;
    // The accelerometer's calibration, while one is being made: the reading as the IMU gave it,
    // before the offsets in use come off, and the gyro less its bias. A step with no good
    // reading, or an armed one, ends it with nothing measured.
    if (measuring) {
        if (disarmed && !g_controller.state().imu_fault) {
            g_accel_calibrator.add(imu.accel_g, g_controller.state().gyro_raw_dps, dt);
        } else {
            g_accel_calibrator.abandon();
        }
    }
    if (const auto change = g_motor_direction.next(disarmed, sample_us)) {
        // A motor's ESC is being told which way to turn, a frame a millisecond: that is the
        // pace the ESC took the change at on the bench. It runs only while disarmed, with every
        // motor stopped. Going by the samples' times, that is every eighth step with the IMU
        // running and every step of the tick's without it; on the steps between
        // (change->send is false) nothing is sent.
        g_motor_commands = {};
        if (change->send && (change->command == proto::kDshotStop ||
                             !g_motors.write_command(change->motor, change->command))) {
            g_motors.write(g_motor_commands);
        }
    } else if (g_beacon.due(now_ms, disarmed, g_link_ok, talking)) {
        // The lost-model finder: this step's frame is a beep, to every motor, in place of "stop".
        g_motor_commands = {};
        if (!g_motors.write_command_to_all(proto::kDshotBeacon1)) {
            g_motors.write(g_motor_commands);
        }
    } else {
        g_motor_commands = g_motor_test.commands(now_ms, disarmed).value_or(outputs.m);
        g_motors.write(g_motor_commands);
    }

    // The flight log: begun by arming, a frame a step, ended by disarming. Into memory only:
    // the loop puts it on the card.
    const fw::FlightLogStep log_step{.time_us = sample_us,
                                     .state = &g_controller.state(),
                                     .rc = &rc,
                                     .motors = g_motor_commands,
                                     .battery_mv = g_battery.millivolts(),
                                     .link_ok = g_link_ok,
                                     .config_version = g_controller.config_version()};
    g_flight_log.step(log_step, g_controller.config(), now_ms);

    g_steps = g_steps + 1;
    const std::uint32_t took_us = hal::micros() - start_us;
    if (took_us > g_slowest_step_us) {
        g_slowest_step_us = took_us;
    }
}

// The battery, for the radio to show (docs/protocols/1-crsf.md, "Telemetry"): sent just after a
// frame of channels has come in, as Betaflight's newer CRSF does, so that on a receiver whose
// two wires are one it can't clash with the next. None while no frames come.
void send_telemetry(std::uint32_t now_ms) {
    const std::uint32_t frames = g_receiver.rc_frames();
    if (frames == g_telemetry_frames) {
        return;
    }
    g_telemetry_frames = frames;
    if (now_ms - g_telemetry_ms < kTelemetryEveryMs) {
        return;
    }
    g_telemetry_ms = now_ms;
    // No current or mAh: the current sensor's scale hasn't been checked on the board.
    const proto::CrsfBattery battery{
        .decivolts = static_cast<std::uint16_t>((g_battery_gauge.millivolts() + 50U) / 100U),
        .remaining_percent = g_battery_gauge.percent()};
    std::array<std::uint8_t, proto::kCrsfBatteryFrameSize> frame{};
    const std::size_t size = proto::crsf_pack_battery(battery, frame);
    (void)g_receiver_uart.write(std::span{frame}.first(size));
}

// The LED says what state it's in: a slow blink disarmed, on armed, a fast flicker in failsafe,
// a double blink with no IMU readings, whether there was never an IMU or it has stopped, and a
// triple blink if it won't arm because of how it started (fw::StartUp::blocks_arming: the motor
// outputs, the clock, or saved settings that were lost), or if the settings port didn't start,
// which leaves the LED as the only way to say so.
void update_led(std::uint32_t now_ms) {
    bool on = false;
    const std::uint32_t phase = now_ms % 1000U;
    if (!g_imu_ok || g_controller.state().imu_fault) {
        on = phase < 100U || (phase >= 200U && phase < 300U);
    } else if (g_start_up.blocks_arming() || g_start_up.failed(fw::StartUpPart::SettingsPort)) {
        on = phase < 100U || (phase >= 200U && phase < 300U) || (phase >= 400U && phase < 500U);
    } else {
        switch (g_controller.state().arm_state) {
        case fc::ArmState::Armed:
            on = true;
            break;
        case fc::ArmState::Failsafe:
            on = (now_ms / 50U) % 2U == 0U;
            break;
        case fc::ArmState::Disarmed:
            on = (now_ms / 500U) % 2U == 0U;
            break;
        }
    }
    hal::gpio_write(board::kLed, on == board::kLedOnHigh);
}

} // namespace

int main() {
    board::init();
    hal::time_init();
    hal::gpio_output(board::kLed, !board::kLedOnHigh);

    // The motors first, stopped, so the ESC sees a valid "stop" from as early as possible. How
    // this and each part below started is kept, for the settings page to ask (STARTUP).
    g_start_up.note(fw::StartUpPart::Motors, g_motors.init(board::kMotorProtocol));
    // And the clock all of it is timed by, which board::init() carries on without if the crystal
    // or the regulator doesn't come up: slower than the control loop needs, so it mustn't fly.
    g_start_up.note(fw::StartUpPart::Clock, board::clock_as_designed());

    // If the last run crashed, the fault handler wrote down where: the settings page asks (FAULT).
    g_last_fault = hal::take_fault_report();
    // And why the chip restarted at all: a watchdog restart leaves nothing else behind.
    g_start_up.restarted_by = hal::take_reset_cause();

    // The saved settings, or the defaults if there are none (or they were for another firmware,
    // or damaged: which, is kept too).
    fc::Config cfg = g_controller.config();
    g_start_up.saved_settings = fw::load_settings(hal::settings_flash(), cfg);
    g_controller.set_config(cfg);
    // The first log's header, while no step can be late for it (the loop builds the later ones).
    g_flight_log.prepare(g_controller.config(), g_controller.config_version());
    static Host host;
    static fw::SettingsLink link{host, fc::version(), board::kName, cfg};

    g_start_up.note(fw::StartUpPart::SettingsPort, g_settings_port.init(board::kSettingsPort));
    g_start_up.note(fw::StartUpPart::ReceiverPort, g_receiver_uart.init(board::kReceiverUart));
    g_start_up.note(fw::StartUpPart::Battery, g_battery.init());

    // The microSD card, for the flight log: started, its volume found (three sectors read at
    // most), and the first log got ready, or as much of that as kStartUpCardMs allows.
    // With no card, or one that didn't start, the loop goes on looking for one.
    const bool card_started = g_card.init(board::kSdCard);
    if (card_started) {
        mount_card();
        const std::uint32_t start_ms = hal::millis();
        while (readying_next_log() && hal::millis() - start_ms < kStartUpCardMs) {
            g_card_sectors.allow(kCardReadsMs);
            ready_next_log(/*disarmed=*/true);
        }
    }
    g_card_watch.reset(card_started, hal::millis());

    // The IMU, only if its bus started: the driver's first write would go through a bus that
    // isn't there. (The self-test holds back the same way.)
    const bool imu_bus_ok =
        g_start_up.note(fw::StartUpPart::ImuBus, g_imu_bus.init(board::kImuSpi));
    if (imu_bus_ok) {
        g_imu_spi.init();
    }
    g_imu_ok = g_start_up.note(fw::StartUpPart::Imu, imu_bus_ok && g_imu.init());
    g_imu_who_am_i = g_imu.who_am_i();
    if (g_imu_ok) {
        // If this fails no sample is ever announced: the tick's steps stand in, which read
        // nothing, and the controller holds a sensor fault.
        g_start_up.note(fw::StartUpPart::ImuInterrupt,
                        hal::exti_enable(board::kImuInt, true, on_sample_ready, 1));
    }
    hal::set_tick_callback(on_tick);
    // Last, so that nothing slow at start-up comes into it.
    hal::watchdog_start(kWatchdogMs);

    std::array<std::uint8_t, proto::kMspMaxPacket> reply{};
    for (;;) {
        const std::uint32_t now = hal::millis();
        g_receiver.poll(now);
        g_log_writer.poll(g_card_writes, now);
        g_card_sectors.allow(kCardReadsMs); // this pass's share of waiting for the card
        // A log just finished, or failed: the next goes after it, and is got ready from here
        // on. After one that failed too: a card that failed a write four times in a row may
        // take the next. If it is gone, the readying's reads fail, and the watch on the card
        // (watch_card) starts it again.
        const bool disarmed = g_controller.state().arm_state == fc::ArmState::Disarmed;
        const fw::LogFileWriter::State log_state = g_log_writer.state();
        if ((log_state == fw::LogFileWriter::State::Done ||
             log_state == fw::LogFileWriter::State::Failed) &&
            disarmed) {
            g_log_from_cluster = g_log_writer.plan().first_cluster + g_log_writer.clusters_used();
            g_log_writer.close();
            plan_next_log();
        }
        watch_card(now);
        ready_next_log(disarmed);
        g_battery.poll(now);
        g_battery_gauge.update(g_battery.millivolts(), now);
        send_telemetry(now);

        std::uint8_t byte = 0;
        for (int i = 0; i < kSettingsBytesPerPass && g_settings_port.read(byte); ++i) {
            const std::size_t size = link.on_byte(byte, reply);
            if (size > 0) {
                answer_the_tool(std::span{reply}.first(size), now);
                if (g_loader_asked) {
                    leave_for_the_loader();
                }
            }
        }

        // A save or a calibration under way is moved on a step; when it has ended, this is
        // SAVE's answer, or CALIBRATE's. It starts the hold on arming like any other answer:
        // arming was held off while it ran (step), and is for kToolHoldMs after it.
        if (const std::size_t size = link.poll(reply); size > 0) {
            answer_the_tool(std::span{reply}.first(size), now);
        }

        // The next log's header, built here and not by the step that arms: it is a tenth of a
        // millisecond's work, most of a step. After the settings link's bytes above, so that a
        // setting just changed is in it before any step can arm.
        if (disarmed && !g_flight_log.prepared_for(g_controller.config_version())) {
            g_flight_log.prepare(g_controller.config(), g_controller.config_version());
        }

        if (g_sample_due) {
            // Take the sample and clear the flag together, so an interrupt between the two can't
            // be lost.
            std::uint32_t sample_us = 0;
            bool from_imu = false;
            {
                const hal::CriticalSection lock;
                sample_us = g_sample_us;
                from_imu = g_sample_from_imu;
                g_sample_due = false;
            }
            step(sample_us, from_imu, now);
        }

        update_led(now);
    }
}
