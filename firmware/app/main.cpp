// The flight-controller firmware. Every board runs this same program; what is wired where is in
// its bsp/<board>/board.hpp.
//
// Start-up: clocks, timers, motors (stopped), what the fault handler left if the last run
// crashed, settings from flash, serial ports, the battery's voltage, then the IMU. Then the
// loop, for ever:
//   - take what the receiver sent (CRSF) and what the settings page asked (MSP, answered at once),
//     and keep the battery's voltage up to date;
//   - when the IMU has a new sample (its data-ready pin interrupts at 1 kHz), run one step:
//     read the IMU, turn the channels into sticks, FlightController::update, send the motors.
// With no IMU found, the millisecond tick paces the steps instead and every sample is a sensor
// fault, so the motors stay stopped but the settings link and the receiver still work. While the
// settings page's motor test runs (disarmed only), its values go to the motors instead. And the
// loop ends one way: on a board that has a loader, the settings link can ask for a restart into
// it (LOADER, disarmed only), for the next program.

#include "board.hpp"
#include "devices/crsf_receiver.hpp"
#include "hal/battery.hpp"
#include "hal/fault.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/spi.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"
#include "hal/uart.hpp"

#include <fc/flight_controller.hpp>
#include <fc/version.hpp>
#include <fw/fault_report.hpp>
#include <fw/imu_convert.hpp>
#include <fw/live_data.hpp>
#include <fw/motor_direction.hpp>
#include <fw/motor_test.hpp>
#include <fw/rc_mapping.hpp>
#include <fw/settings_link.hpp>
#include <fw/settings_store.hpp>
#include <proto/dshot.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

// For the debugger (docs/firmware/1-building-and-flashing.md, "Seeing what it's doing"), so
// outside the anonymous namespace where it finds them by name.
volatile std::uint32_t g_slowest_step_us = 0; // the longest a step has taken
volatile std::uint32_t g_missed_steps = 0;    // samples that arrived while the last was waiting
volatile std::uint32_t g_steps = 0;           // steps run since start-up
volatile std::uint8_t g_imu_who_am_i = 0;     // what the IMU's identity register read
volatile bool g_imu_ok = false;               // the IMU answered and was set up

namespace {

// After a request from the settings page, no arming for this long
// (docs/firmware/3-settings-link.md).
constexpr std::uint32_t kToolHoldMs = 2000;
// How long LOADER's reply is given to reach the computer before the restart. It is nine bytes,
// and the computer collects it within a millisecond or two of asking.
constexpr std::uint32_t kLoaderReplyMs = 100;
// A step's dt is measured, but held inside this range in case a sample went missing.
constexpr float kMinDt = 0.0005F;
constexpr float kMaxDt = 0.004F;

board::SettingsPort g_settings_port; // a serial port, or the board's USB socket
hal::Uart g_receiver_uart;
hal::SpiBus g_imu_bus;
hal::SpiDevice g_imu_spi{g_imu_bus, board::kImuCs};
board::ImuDriver g_imu{g_imu_spi};
hal::Motors g_motors;
hal::Battery g_battery;
devices::CrsfReceiver g_receiver{g_receiver_uart};
fc::FlightController g_controller;
fw::MotorTest g_motor_test;
fw::MotorDirection g_motor_direction;
// What the motors were last sent: the flight controller's outputs, or the motor test's values.
std::array<float, 4> g_motor_commands{};
// What the fault handler wrote down before the restart that began this run, if any.
std::optional<fw::FaultReport> g_last_fault;

// Set by the IMU's interrupt (or the tick, with no IMU), cleared by the step it starts.
volatile bool g_sample_due = false;
volatile std::uint32_t g_sample_us = 0;

std::uint32_t g_last_tool_ms = 0;
bool g_tool_seen = false;
// Holds the ARM switch off after a tool talked, until the pilot turns the real switch off: so the
// end of the hold can't look like the switch being flipped on.
bool g_arm_hold = false;
bool g_link_ok = false;
// The settings link has asked for a restart into the chip's loader, and been told yes.
bool g_loader_asked = false;

void on_sample_ready() {
    if (g_sample_due) {
        g_missed_steps = g_missed_steps + 1;
    }
    g_sample_us = hal::micros();
    g_sample_due = true;
}

void on_tick() {
    if (!g_imu_ok) {
        on_sample_ready();
    }
}

bool tool_talking(std::uint32_t now_ms) {
    return g_tool_seen && (now_ms - g_last_tool_ms) < kToolHoldMs;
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

    bool save(const fc::Config& cfg) override {
        std::array<std::uint8_t, 256> record{};
        const std::size_t size = fw::encode_settings(cfg, record);
        // Not while a motor's ESC is being told which way to turn: the erase would cut that run
        // of frames short, and could leave the ESC turning the new way without having stored it.
        if (g_motor_direction.busy()) {
            return false;
        }
        // Only ever disarmed (changes_allowed), so the flight controller's outputs are stopped.
        // The motor test's may not be: end it, and send "stop" now, before the CPU stalls for the
        // erase. The ESC then sees no frames for a second or two and keeps the motors stopped.
        g_motor_test.stop();
        send_stop();
        return size > 0 && hal::settings_flash_write(std::span{record}.first(size));
    }

    [[nodiscard]] fw::LiveData live() const override {
        const std::uint32_t now = hal::millis();
        fw::LiveData live;
        live.time_ms = now;
        fw::fill_from_state(g_controller.state(), live);
        live.motors = g_motor_commands; // what was sent, the motor test's values included
        if (live.state == fc::ArmState::Disarmed && live.arm_block != fw::LiveArmBlock::NoLink &&
            live.arm_block != fw::LiveArmBlock::Calibrating) {
            if (tool_talking(now)) {
                live.arm_block = fw::LiveArmBlock::ToolTalking;
            } else if (g_arm_hold) {
                live.arm_block = fw::LiveArmBlock::SwitchNotCycled;
            }
        }
        live.battery_mv = g_battery.millivolts(); // 0 on a board that can't measure it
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

    // While a motor's ESC is being told which way to turn, every motor stays stopped: the ESC
    // takes the command only then. The reply says so, as the values used: all 0.
    std::array<float, 4> test_motors(const std::array<float, 4>& values) override {
        if (g_motor_direction.busy()) {
            g_motor_test.stop();
            return {};
        }
        return g_motor_test.request(values, hal::millis());
    }

    // The main loop sends the change's frames, one a step. PWM has no commands to send it with.
    bool set_motor_direction(std::size_t motor, bool reversed) override {
        if (board::kMotorProtocol == hal::MotorProtocol::Pwm ||
            !g_motor_direction.start(motor, reversed)) {
            return false;
        }
        g_motor_test.stop(); // an ESC takes the command only with its motor stopped
        return true;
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

// LOADER's second half, with its reply already queued for sending: the firmware stops here, and
// the chip restarts into its own loader. On a board with no loader this is never reached.
void leave_for_the_loader() {
    // Only ever disarmed (changes_allowed), as a save is. End the motor test if it is running,
    // and send "stop": the last thing the ESC hears from this program. After the restart the
    // motor pins drive nothing, and an ESC that hears nothing keeps its motors stopped.
    g_motor_test.stop();
    g_motor_direction.stop();
    send_stop();
    hal::delay_ms(kLoaderReplyMs);
    board::restart_into_loader();
}

// One control step, for the sample that arrived at `sample_us`.
void step(std::uint32_t sample_us, std::uint32_t now_ms) {
    static std::uint32_t last_sample_us = 0;
    const std::uint32_t start_us = hal::micros();

    fc::ImuSample imu{};
    fw::ImuRaw raw;
    if (g_imu_ok && g_imu.read(raw)) {
        imu = fw::imu_sample(raw, fw::kGyroCountsPerDps2000, fw::kAccelCountsPerG16,
                             board::kImuAxes, sample_us);
    } else {
        // No reading: a NaN makes the controller treat it as a sensor fault, motors off.
        imu.gyro_dps.x = std::numeric_limits<float>::quiet_NaN();
        imu.t_us = sample_us;
    }

    float dt = g_steps == 0 ? 0.001F : static_cast<float>(sample_us - last_sample_us) * 1e-6F;
    dt = std::clamp(dt, kMinDt, kMaxDt);
    last_sample_us = sample_us;

    g_link_ok = g_receiver.link_ok(now_ms);
    fc::RcInput rc = fw::rc_from_channels(g_receiver.channels_us(), g_link_ok);
    const bool talking = tool_talking(now_ms);
    if (talking) {
        g_arm_hold = true;
    } else if (g_arm_hold && !rc.arm_switch) {
        g_arm_hold = false;
    }
    if (g_arm_hold && g_controller.state().arm_state == fc::ArmState::Disarmed) {
        rc.arm_switch = false;
    }

    const fc::MotorOutputs outputs = g_controller.update(imu, rc, dt);
    // While the motor test runs, its values instead. It runs only while disarmed, when the
    // outputs are all stopped anyway, and it ends itself if the quad arms.
    const bool disarmed = g_controller.state().arm_state == fc::ArmState::Disarmed;
    if (const auto change = g_motor_direction.next(disarmed)) {
        // A motor's ESC is being told which way to turn: this step's frame is the change's, with
        // every motor stopped. It too runs only while disarmed.
        g_motor_commands = {};
        if (change->command == proto::kDshotStop ||
            !g_motors.write_command(change->motor, change->command)) {
            g_motors.write(g_motor_commands);
        }
    } else {
        g_motor_commands = g_motor_test.commands(now_ms, disarmed).value_or(outputs.m);
        g_motors.write(g_motor_commands);
    }

    g_steps = g_steps + 1;
    const std::uint32_t took_us = hal::micros() - start_us;
    if (took_us > g_slowest_step_us) {
        g_slowest_step_us = took_us;
    }
}

// The LED says what state it's in: a slow blink disarmed, on armed, a fast flicker in failsafe,
// and a double blink with no IMU.
void update_led(std::uint32_t now_ms) {
    bool on = false;
    if (!g_imu_ok) {
        const std::uint32_t phase = now_ms % 1000U;
        on = phase < 100U || (phase >= 200U && phase < 300U);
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

    // The motors first, stopped, so the ESC sees a valid "stop" from as early as possible.
    (void)g_motors.init(board::kMotorProtocol);

    // If the last run crashed, the fault handler wrote down where: the settings page asks (FAULT).
    g_last_fault = hal::take_fault_report();

    // The saved settings, or the defaults if there are none (or they were for another firmware).
    fc::Config cfg = g_controller.config();
    (void)fw::decode_settings(hal::settings_flash(), cfg);
    g_controller.set_config(cfg);
    static Host host;
    static fw::SettingsLink link{host, fc::version(), board::kName, cfg};

    (void)g_settings_port.init(board::kSettingsPort);
    (void)g_receiver_uart.init(board::kReceiverUart);
    (void)g_battery.init();

    (void)g_imu_bus.init(board::kImuSpi);
    g_imu_spi.init();
    g_imu_ok = g_imu.init();
    g_imu_who_am_i = g_imu.who_am_i();
    if (g_imu_ok) {
        (void)hal::exti_enable(board::kImuInt, true, on_sample_ready, 1);
    }
    hal::set_tick_callback(on_tick);

    std::array<std::uint8_t, proto::kMspMaxPacket> reply{};
    for (;;) {
        const std::uint32_t now = hal::millis();
        g_receiver.poll(now);
        g_battery.poll(now);

        std::uint8_t byte = 0;
        while (g_settings_port.read(byte)) {
            const std::size_t size = link.on_byte(byte, reply);
            if (size > 0) {
                (void)g_settings_port.write(std::span{reply}.first(size));
                // The loop's `now`, not a fresh hal::millis(): this pass's step compares with
                // the same `now`, so the hold starts at once, even if the count just ticked on.
                g_last_tool_ms = now;
                g_tool_seen = true;
                if (g_loader_asked) {
                    leave_for_the_loader();
                }
            }
        }

        if (g_sample_due) {
            // Take the sample's time and clear the flag together, so an interrupt between the two
            // can't be lost.
            std::uint32_t sample_us = 0;
            {
                const hal::CriticalSection lock;
                sample_us = g_sample_us;
                g_sample_due = false;
            }
            step(sample_us, now);
        }

        update_led(now);
    }
}
