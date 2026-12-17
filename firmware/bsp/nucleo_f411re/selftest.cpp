// The Nucleo-F411RE's self-test: a second program for the board that checks the drivers against
// the chip itself. It needs nothing wired up; with the IMU module plugged in it checks that too.
//
//   cmake --build --preset firmware-nucleo-debug --target selftest
//
// flashes it and runs it. (By hand: --target flash-selftest, then open the board's serial port at
// 115 200 baud and press Enter.) It runs every check and prints one line each, ending in [PASS]
// or [FAIL]. Flash the firmware again afterwards (--target flash).
//
// How it measures without a logic analyser:
//   - Timer 2 is set to count only while a signal inside the chip is high ("gated mode"), and
//     that signal is one of timer 3's motor outputs. So after a DShot frame, timer 2's count is
//     how long that motor's line was high in total, in timer ticks: every bit of the frame adds
//     its pulse to it. PWM pulses are measured one at a time the same way.
//   - The receiver's serial port is put in half-duplex mode, which joins its receiver to its own
//     TX line inside the chip: it hears the CRSF frames it sends itself.
//   - A pin nothing is connected to follows its own pull-up or pull-down resistor, which makes
//     edges for the IMU's interrupt pin and known values on the SPI bus's MISO.
//   - The last check makes a real fault on purpose. The fault handler restarts the board, and the
//     self-test picks up where it left off (its counts are kept in .noinit RAM, as the fault
//     handler's record is) and checks what the handler wrote down.
//
// What reaches the motor pins: the "stop" frames and idle pulses the firmware sends when it
// starts, and one DShot frame slowed 10 000 times (pulses of 6 and 12 ms, which no ESC protocol
// accepts) to read back from the pins. Everything at real speed, with throttle in it, is made
// with the pins switched away from the timer. Even so: ESC unplugged, or propellers off.

#include "board.hpp"
#include "chip/stm32f4/clocks.hpp"
#include "devices/crsf_receiver.hpp"
#include "hal/fault.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/spi.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"
#include "hal/uart.hpp"

#include <fc/version.hpp>
#include <fw/fault_report.hpp>
#include <fw/imu_convert.hpp>
#include <fw/settings_store.hpp>
#include <proto/crc.hpp>
#include <proto/crsf.hpp>
#include <proto/dshot.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stm32f4xx.h>
#include <string_view>

namespace {

hal::Uart g_console;
hal::Uart g_receiver_uart;
hal::SpiBus g_imu_bus;
hal::SpiDevice g_imu_spi{g_imu_bus, board::kImuCs};
board::ImuDriver g_imu{g_imu_spi};
bool g_imu_found = false;
volatile std::uint32_t g_edges = 0;

// ---- Printing, without printf -----------------------------------------------------------------

void put(std::string_view text) {
    for (const char ch : text) {
        const auto byte = static_cast<std::uint8_t>(ch);
        while (g_console.write({&byte, 1}) == 0) {
            // The queue is full: the interrupt handler is emptying it.
        }
    }
}

void put_u32(std::uint32_t value) {
    std::array<char, 10> digits{};
    std::size_t count = 0;
    do {
        digits[count++] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value != 0);
    while (count > 0) {
        put({&digits[--count], 1});
    }
}

void put_i32(std::int32_t value) {
    if (value < 0) {
        put("-");
        put_u32(static_cast<std::uint32_t>(-value));
    } else {
        put_u32(static_cast<std::uint32_t>(value));
    }
}

void put_hex(std::uint32_t value, unsigned digits) {
    constexpr std::array<char, 16> kDigits{'0', '1', '2', '3', '4', '5', '6', '7',
                                           '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};
    for (unsigned i = digits; i > 0; --i) {
        put({&kDigits[(value >> (4U * (i - 1U))) & 0xFU], 1});
    }
}

// A number with two decimals.
void put_fixed(float value) {
    const auto hundredths =
        static_cast<std::int32_t>((value * 100.0F) + (value < 0.0F ? -0.5F : 0.5F));
    const std::int32_t magnitude = hundredths < 0 ? -hundredths : hundredths;
    put(hundredths < 0 ? "-" : "");
    put_u32(static_cast<std::uint32_t>(magnitude / 100));
    put(".");
    put_u32(static_cast<std::uint32_t>((magnitude / 10) % 10));
    put_u32(static_cast<std::uint32_t>(magnitude % 10));
}

// ---- Measuring timer 3's outputs with timer 2 --------------------------------------------------

// Timer 2 (32 bits, the same 100 MHz clock as timer 3) counts only while its trigger input is
// high, and its trigger input is timer 3's trigger output (internal trigger 2: RM0383 13.4.3, the
// table "TIMx internal trigger connection").
void gate_counter_start() {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SMCR = (0b010U << TIM_SMCR_TS_Pos) | (0b101U << TIM_SMCR_SMS_Pos); // ITR2, gated mode
    TIM2->CNT = 0;
    TIM2->CR1 = TIM_CR1_CEN;
}

// Makes timer 3's trigger output follow one of its four channels' outputs (0 to 3).
void gate_select(std::size_t channel) {
    TIM3->CR2 = (TIM3->CR2 & ~TIM_CR2_MMS) |
                ((4U + static_cast<std::uint32_t>(channel)) << TIM_CR2_MMS_Pos);
}

void gate_counter_stop() {
    TIM2->CR1 = 0;
    TIM3->CR2 &= ~TIM_CR2_MMS;
}

// The gate counter stands still while the measured line is low.
bool gate_idle() {
    const std::uint32_t before = TIM2->CNT;
    hal::delay_us(5);
    return TIM2->CNT == before;
}

// The width of the next whole pulse on the measured line, in timer ticks, and when it started.
// Returns 0 if no pulse comes within 10 ms.
std::uint32_t measure_pulse_ticks(std::uint32_t& started_us) {
    constexpr std::uint32_t kTimeoutUs = 10'000;
    const std::uint32_t begin = hal::micros();
    while (!gate_idle()) { // a pulse is going by: let it finish
        if (hal::micros() - begin > kTimeoutUs) {
            return 0;
        }
    }
    TIM2->CNT = 0;
    while (TIM2->CNT == 0) { // the next one starts
        if (hal::micros() - begin > kTimeoutUs) {
            return 0;
        }
    }
    started_us = hal::micros();
    while (!gate_idle()) { // and ends
        if (hal::micros() - begin > 2U * kTimeoutUs) {
            return 0;
        }
    }
    return TIM2->CNT;
}

// Switches the motor pins from the timer to plain outputs held low, so nothing the timer does
// from here on leaves the chip.
void detach_motor_pins() {
    for (const hal::Pin& pin : board::kMotorPins) {
        hal::gpio_output(pin, false);
    }
}

// Waits for a DShot frame's last slot to be fetched: the DMA stream then switches itself off.
bool dshot_frame_done() {
    for (std::uint32_t i = 0; i < 1'000'000U; ++i) {
        if ((DMA1_Stream2->CR & DMA_SxCR_EN) == 0) {
            return true;
        }
    }
    return false;
}

std::uint32_t next_random(std::uint32_t& state) {
    state ^= state << 13U;
    state ^= state >> 17U;
    state ^= state << 5U;
    return state;
}

// ---- The checks. Each prints what it found and returns whether that was right. ----------------

bool check_clock() {
    put_u32(hal::cpu_hz());
    put(" Hz, from ");
    put(board::clock_from_hse() ? "the ST-Link's 8 MHz clock"
                                : "the internal oscillator (no clock on the HSE pin)");

    // 100 ticks of the millisecond count, timed with the microsecond timer.
    std::uint32_t start_ms = hal::millis();
    while (hal::millis() == start_ms) {
    }
    start_ms = hal::millis();
    const std::uint32_t start_us = hal::micros();
    while (hal::millis() - start_ms < 100U) {
    }
    const std::uint32_t took_us = hal::micros() - start_us;
    put("; 100 ticks took ");
    put_u32(took_us);
    put(" us");
    return hal::cpu_hz() == 100'000'000U && board::clock_from_hse() && took_us > 99'900U &&
           took_us < 100'100U;
}

// One DShot600 frame for each motor, slowed 10 000 times, read back from the pins themselves:
// the right frame on the right pin, most significant bit first, 16 pulses and then low.
// Either four throttles from write(), or (`command`) what a change of a motor's direction
// sends: "turn the reversed way" for motor 2 alone from write_command(), and "stop" for the
// other three.
bool check_frames_on_pins(bool command) {
    constexpr std::uint32_t kSlowdown = 10'000;
    constexpr std::array<float, 4> kCommands{0.0F, 0.3F, 0.6F, 1.0F};
    constexpr std::uint32_t kToleranceUs = 150;

    hal::Motors motors;
    (void)motors.init(hal::MotorProtocol::Dshot600);
    hal::delay_ms(1); // the stop frame that init sends
    const proto::DshotTiming timing = proto::dshot_timing(chip::timer_hz(false), 600);
    const std::uint32_t tick_us = kSlowdown / (chip::timer_hz(false) / 1'000'000U);
    const std::uint32_t zero_us = timing.zero * tick_us;
    const std::uint32_t one_us = timing.one * tick_us;
    TIM3->PSC = kSlowdown - 1U; // takes effect when the frame starts
    constexpr std::size_t kCommandMotor = 1;
    std::array<std::uint16_t, 4> expected_frames{};
    bool sent = true;
    if (command) {
        expected_frames[kCommandMotor] = proto::dshot_frame(proto::kDshotSpinReversed, true);
        sent = motors.write_command(kCommandMotor, proto::kDshotSpinReversed);
    } else {
        for (std::size_t i = 0; i < expected_frames.size(); ++i) {
            expected_frames[i] = proto::dshot_frame(proto::dshot_throttle(kCommands[i]));
        }
        motors.write(kCommands);
    }

    struct Trace {
        bool high{};
        bool bad_width{};
        std::uint32_t rise_us{};
        std::uint32_t pulses{};
        std::uint16_t bits{};
    };
    std::array<Trace, 4> traces{};
    const std::uint32_t frame_us = (proto::kDshotBits + 3U) * timing.period * tick_us;
    const std::uint32_t start = hal::micros();
    while (hal::micros() - start < frame_us) {
        const std::uint32_t now = hal::micros();
        for (std::size_t i = 0; i < traces.size(); ++i) {
            Trace& t = traces[i];
            const bool level = hal::gpio_read(board::kMotorPins[i]);
            if (level == t.high) {
                continue;
            }
            t.high = level;
            if (level) {
                t.rise_us = now;
                continue;
            }
            const std::uint32_t width = now - t.rise_us;
            const bool one = width > (zero_us + one_us) / 2U;
            const std::uint32_t nominal = one ? one_us : zero_us;
            if (width + kToleranceUs < nominal || width > nominal + kToleranceUs) {
                t.bad_width = true;
            }
            t.bits = static_cast<std::uint16_t>((t.bits << 1U) | (one ? 1U : 0U));
            ++t.pulses;
        }
    }
    TIM3->PSC = 0;

    bool ok = sent;
    for (std::size_t i = 0; i < traces.size(); ++i) {
        const Trace& t = traces[i];
        const std::uint16_t expected = expected_frames[i];
        put(i == 0 ? "M" : ", M");
        put_u32(static_cast<std::uint32_t>(i) + 1U);
        put(" 0x");
        put_hex(t.bits, 4);
        if (t.pulses != proto::kDshotBits || t.bits != expected || t.bad_width || t.high) {
            ok = false;
            put(" (expected 0x");
            put_hex(expected, 4);
            put("; ");
            put_u32(t.pulses);
            put(t.bad_width ? " pulses, some the wrong width)" : " pulses)");
        }
    }
    put(": read back from the pins, slowed 10000 times");
    return ok;
}

bool check_dshot_pins() {
    return check_frames_on_pins(false);
}

bool check_dshot_command() {
    return check_frames_on_pins(true);
}

// Frames at real speed with random throttle on every motor, kept inside the chip. After each
// frame the measured motor's line must have been high for exactly as long as its own frame's
// bits add up to: a frame that was cut short, stretched, or mixed with another motor's shows.
// `gap_us` is the pause between frames: none, or as long as the firmware's loop leaves.
bool check_dshot_timing(hal::MotorProtocol protocol, std::uint32_t kbaud, std::uint32_t frames,
                        std::uint32_t gap_us) {
    constexpr std::int32_t kToleranceTicks = 16; // one tick a bit

    hal::Motors motors;
    (void)motors.init(protocol);
    hal::delay_ms(1);
    detach_motor_pins();
    gate_counter_start();
    const proto::DshotTiming timing = proto::dshot_timing(chip::timer_hz(false), kbaud);

    std::uint32_t random = 0x2545F491U;
    std::int32_t lowest = 0;
    std::int32_t highest = 0;
    std::uint32_t wrong = 0;
    std::uint32_t stuck = 0;
    std::uint32_t longest_cycles = 0;
    for (std::size_t motor = 0; motor < 4; ++motor) {
        gate_select(motor);
        for (std::uint32_t n = 0; n < frames; ++n) {
            std::array<float, 4> commands{};
            for (float& command : commands) {
                const std::uint32_t r = next_random(random);
                // One in eight is "stop"; the rest are spread over the whole throttle range.
                command = (r & 7U) == 0 ? 0.0F : static_cast<float>(r >> 8U) / 16777216.0F;
            }
            hal::delay_us(gap_us);
            TIM2->CNT = 0;
            const std::uint32_t start = hal::cycles();
            motors.write(commands);
            if (!dshot_frame_done()) {
                ++stuck;
                continue;
            }
            longest_cycles = std::max(longest_cycles, hal::cycles() - start);
            hal::delay_us(2);
            const auto high = static_cast<std::int32_t>(TIM2->CNT);
            const std::uint16_t frame = proto::dshot_frame(proto::dshot_throttle(commands[motor]));
            const auto ones = static_cast<std::uint32_t>(std::popcount(frame));
            const auto expected = static_cast<std::int32_t>(
                (ones * timing.one) + ((proto::kDshotBits - ones) * timing.zero));
            const std::int32_t error = high - expected;
            lowest = std::min(lowest, error);
            highest = std::max(highest, error);
            if (error < -kToleranceTicks || error > kToleranceTicks) {
                ++wrong;
            }
        }
    }
    gate_counter_stop();

    put_u32(4U * frames);
    put(" frames, ");
    put_u32(gap_us);
    put(" us apart: time high within ");
    put_i32(lowest);
    put(" .. ");
    put_i32(highest);
    put(" ticks of the bits sent; a frame takes ");
    put_u32(longest_cycles / (hal::cpu_hz() / 1'000'000U));
    put(" us");
    if (wrong > 0 || stuck > 0 || motors.skipped() > 0) {
        put("; ");
        put_u32(wrong);
        put(" wrong, ");
        put_u32(stuck);
        put(" never finished, ");
        put_u32(motors.skipped());
        put(" skipped");
    }
    return wrong == 0 && stuck == 0 && motors.skipped() == 0;
}

bool check_dshot600() {
    return check_dshot_timing(hal::MotorProtocol::Dshot600, 600, 5000, 0);
}

bool check_dshot600_paced() {
    return check_dshot_timing(hal::MotorProtocol::Dshot600, 600, 500, 900);
}

bool check_dshot300() {
    return check_dshot_timing(hal::MotorProtocol::Dshot300, 300, 2000, 0);
}

// PWM: one pulse of each motor measured, and the time from one pulse to the next.
bool check_pwm() {
    constexpr std::array<float, 4> kCommands{0.0F, 0.25F, 0.5F, 1.0F};
    constexpr std::array<std::uint32_t, 4> kExpectedUs{1000, 1250, 1500, 2000};
    constexpr std::uint32_t kPeriodUs = 2500;

    hal::Motors motors;
    (void)motors.init(hal::MotorProtocol::Pwm);
    detach_motor_pins();
    gate_counter_start();
    motors.write(kCommands);
    hal::delay_ms(6); // two periods: the new widths are in effect

    const std::uint32_t ticks_per_us = chip::timer_hz(false) / 1'000'000U;
    bool ok = true;
    std::uint32_t first_us = 0;
    std::uint32_t second_us = 0;
    for (std::size_t motor = 0; motor < 4; ++motor) {
        gate_select(motor);
        const std::uint32_t ticks = measure_pulse_ticks(first_us);
        put(motor == 0 ? "M" : ", M");
        put_u32(static_cast<std::uint32_t>(motor) + 1U);
        put(" ");
        put_fixed(static_cast<float>(ticks) / static_cast<float>(ticks_per_us));
        const std::uint32_t expected = kExpectedUs[motor] * ticks_per_us;
        if (ticks + ticks_per_us < expected || ticks > expected + ticks_per_us) {
            ok = false;
            put(" (expected ");
            put_u32(kExpectedUs[motor]);
            put(")");
        }
    }
    (void)measure_pulse_ticks(second_us);
    gate_counter_stop();
    const std::uint32_t period = second_us - first_us;
    put(" us; one every ");
    put_u32(period);
    put(" us");
    return ok && period + 3U > kPeriodUs && period < kPeriodUs + 3U;
}

// The receiver's serial port at 420 000 baud, hearing three CRSF frames it sends itself, through
// its interrupt handler, its queue, the CRSF parser and the link watchdog.
bool check_receiver_uart() {
    constexpr std::array<std::uint16_t, proto::kCrsfChannelCount> kChannels{
        172, 992, 1811, 1000, 1811, 172, 992, 500, 1500, 300, 700, 1100, 1300, 1700, 200, 1792};

    (void)g_receiver_uart.init(board::kReceiverUart);
    // Half-duplex: the receiver listens to the TX line. Pulled up, so the line idles high
    // between bytes, when the transmitter lets go of it.
    USART1->CR1 &= ~USART_CR1_UE;
    USART1->CR3 |= USART_CR3_HDSEL;
    USART1->CR1 |= USART_CR1_UE;
    hal::gpio_alternate(board::kReceiverUart.tx, board::kReceiverUart.af, hal::Pull::Up);
    hal::delay_ms(2);
    std::uint8_t junk = 0;
    while (g_receiver_uart.read(junk)) {
    }
    const std::uint32_t lost_before = g_receiver_uart.rx_lost();

    // An RC channels frame: address, length, type, sixteen 11-bit channels packed low bit first,
    // then the CRC of everything after the length.
    std::array<std::uint8_t, 26> frame{};
    frame[0] = proto::kCrsfAddressFlightController;
    frame[1] = 24;
    frame[2] = proto::kCrsfTypeRcChannels;
    std::size_t bit = 0;
    for (const std::uint16_t value : kChannels) {
        for (unsigned b = 0; b < 11; ++b, ++bit) {
            if (((value >> b) & 1U) != 0) {
                frame[3 + (bit / 8)] =
                    static_cast<std::uint8_t>(frame[3 + (bit / 8)] | (1U << (bit % 8)));
            }
        }
    }
    frame[25] = proto::crc8_dvb_s2(std::span{frame}.subspan(2, 23));

    devices::CrsfReceiver receiver{g_receiver_uart};
    for (int i = 0; i < 3; ++i) {
        (void)g_receiver_uart.write(frame);
        hal::delay_ms(2); // 26 bytes take 0.6 ms
        receiver.poll(hal::millis());
    }
    const bool link_came_up = receiver.link_ok(hal::millis());
    bool channels_right = true;
    for (std::size_t i = 0; i < kChannels.size(); ++i) {
        channels_right =
            channels_right && receiver.channels_us()[i] == proto::crsf_to_us(kChannels[i]);
    }
    hal::delay_ms(300);
    receiver.poll(hal::millis());
    const bool link_went_down = !receiver.link_ok(hal::millis());

    USART1->CR1 &= ~USART_CR1_UE;
    USART1->CR3 &= ~USART_CR3_HDSEL;
    USART1->CR1 |= USART_CR1_UE;
    hal::gpio_alternate(board::kReceiverUart.tx, board::kReceiverUart.af);

    const std::uint32_t lost = g_receiver_uart.rx_lost() - lost_before;
    put_u32(receiver.rc_frames());
    put(" of 3 frames heard back at 420000 baud, ");
    put_u32(receiver.crc_errors());
    put(" CRC errors, ");
    put_u32(lost);
    put(" bytes lost, channels ");
    put(channels_right ? "right" : "WRONG");
    put("; link ");
    put(link_came_up ? "up" : "NOT up");
    put(link_went_down ? ", then lost after 300 ms of silence"
                       : ", and NOT lost after 300 ms of silence");
    return receiver.rc_frames() == 3 && receiver.crc_errors() == 0 && lost == 0 && channels_right &&
           link_came_up && link_went_down;
}

// The IMU, if one answers: its identity, then half a second of readings, which at rest should
// show 1 g and no rotation. With none, the SPI bus on its own.
bool check_imu() {
    (void)g_imu_bus.init(board::kImuSpi);
    g_imu_spi.init();
    g_imu_found = g_imu.init();
    put("identity register reads 0x");
    put_hex(g_imu.who_am_i(), 2);

    if (!g_imu_found) {
        // Nothing drives MISO, so a read returns whatever the pin's own pull makes it. Seeing
        // both all ones and all zeroes shows the bus is clocking bytes in.
        const std::uint8_t pulled_up = g_imu_spi.read_reg(0x75);
        hal::gpio_alternate(board::kImuSpi.miso, board::kImuSpi.af, hal::Pull::Down);
        const std::uint8_t pulled_down = g_imu_spi.read_reg(0x75);
        hal::gpio_alternate(board::kImuSpi.miso, board::kImuSpi.af, hal::Pull::Up);
        put(", not the ");
        put(g_imu.name());
        put("'s 0x");
        put_hex(board::ImuDriver::kWhoAmI, 2);
        put(": no IMU answered. The bus alone reads 0x");
        put_hex(pulled_up, 2);
        put(" pulled up and 0x");
        put_hex(pulled_down, 2);
        put(" pulled down");
        return pulled_up == 0xFF && pulled_down == 0x00;
    }

    constexpr int kSamples = 500;
    fc::Vec3 accel{};
    fc::Vec3 gyro{};
    for (int i = 0; i < kSamples; ++i) {
        hal::delay_ms(1);
        fw::ImuRaw raw;
        if (!g_imu.read(raw)) {
            put(": the ");
            put(g_imu.name());
            put(" answered, then a read failed");
            return false;
        }
        const fc::ImuSample sample = fw::imu_sample(raw, fw::kGyroCountsPerDps2000,
                                                    fw::kAccelCountsPerG16, board::kImuAxes, 0);
        accel.x += sample.accel_g.x / kSamples;
        accel.y += sample.accel_g.y / kSamples;
        accel.z += sample.accel_g.z / kSamples;
        gyro.x += sample.gyro_dps.x / kSamples;
        gyro.y += sample.gyro_dps.y / kSamples;
        gyro.z += sample.gyro_dps.z / kSamples;
    }
    const float g = std::sqrt((accel.x * accel.x) + (accel.y * accel.y) + (accel.z * accel.z));
    put(": ");
    put(g_imu.name());
    put(". Forward, right, down: accelerometer ");
    put_fixed(accel.x);
    put(", ");
    put_fixed(accel.y);
    put(", ");
    put_fixed(accel.z);
    put(" g (flat and still it should read 0, 0, -1), gyro ");
    put_fixed(gyro.x);
    put(", ");
    put_fixed(gyro.y);
    put(", ");
    put_fixed(gyro.z);
    put(" deg/s");
    constexpr float kStillDps = 5.0F;
    return g > 0.9F && g < 1.1F && std::fabs(gyro.x) < kStillDps && std::fabs(gyro.y) < kStillDps &&
           std::fabs(gyro.z) < kStillDps;
}

void on_edge() {
    g_edges = g_edges + 1;
}

// The IMU's data-ready pin as an interrupt. With an IMU it should pulse 1000 times a second;
// with none, the pin's own pull resistors make three rising edges.
bool check_imu_interrupt() {
    static bool enabled = false;
    if (!enabled) {
        enabled = hal::exti_enable(board::kImuInt, true, on_edge, 1);
    }
    if (!enabled) {
        put("the pin's interrupt line is taken");
        return false;
    }
    if (g_imu_found) {
        g_edges = 0;
        hal::delay_ms(200);
        const std::uint32_t edges = g_edges;
        put_u32(edges);
        put(" data-ready pulses in 200 ms (200 at 1 kHz)");
        return edges >= 196 && edges <= 204;
    }
    hal::gpio_input(board::kImuInt, hal::Pull::Down);
    hal::delay_ms(1);
    g_edges = 0;
    for (int i = 0; i < 3; ++i) {
        hal::gpio_input(board::kImuInt, hal::Pull::Up);
        hal::delay_ms(1);
        hal::gpio_input(board::kImuInt, hal::Pull::Down);
        hal::delay_ms(1);
    }
    const std::uint32_t edges = g_edges;
    put_u32(edges);
    put(" of 3 rising edges caught (made with the pin's own pull resistors: no IMU)");
    return edges == 3;
}

// The settings' flash sector, read only: nothing is erased or written here.
bool check_settings_flash() {
    const auto region = hal::settings_flash();
    fc::Config cfg;
    const bool saved = fw::decode_settings(region, cfg);
    put_u32(static_cast<std::uint32_t>(region.size() / 1024U));
    put(" KiB at 0x");
    put_hex(reinterpret_cast<std::uintptr_t>(region.data()), 8);
    put(saved ? ", holding saved settings"
              : ", holding no saved settings (the firmware uses the defaults)");
    return region.size() == 128U * 1024U;
}

// A bit for each motor pin seen high in the next `us` microseconds: bit 0 for motor 1.
std::uint32_t motor_pins_seen_high(std::uint32_t us) {
    std::uint32_t seen = 0;
    const std::uint32_t start = hal::micros();
    while (hal::micros() - start < us) {
        for (std::size_t i = 0; i < board::kMotorPins.size(); ++i) {
            if (hal::gpio_read(board::kMotorPins[i])) {
                seen |= 1U << i;
            }
        }
    }
    return seen;
}

void put_motors(std::uint32_t seen) {
    if (seen == 0) {
        put("none");
        return;
    }
    bool first = true;
    for (std::uint32_t i = 0; i < 4; ++i) {
        if ((seen & (1U << i)) != 0) {
            put(first ? "M" : " M");
            put_u32(i + 1U);
            first = false;
        }
    }
}

// What the fault handler does first, hal::Motors::stop_now(), without a fault: the outputs are
// pulsing, and afterwards no motor pin goes high, even as the loop's write() goes on starting
// DShot frames. Only "stop" reaches the pins: PWM's 1000 us pulse and DShot's frame of 0, which
// the firmware sends at start too.
bool check_motors_stop_now() {
    constexpr std::array<float, 4> kStop{0.0F, 0.0F, 0.0F, 0.0F};
    hal::Motors motors;

    (void)motors.init(hal::MotorProtocol::Pwm); // a 1000 us pulse on every pin every 2500 us
    const std::uint32_t before = motor_pins_seen_high(3000);
    hal::Motors::stop_now();
    const bool timer_stopped = (TIM3->CR1 & TIM_CR1_CEN) == 0;
    std::uint32_t after = motor_pins_seen_high(10'000);

    (void)motors.init(hal::MotorProtocol::Dshot600);
    hal::Motors::stop_now();
    for (int frame = 0; frame < 20; ++frame) {
        motors.write(kStop);
        after |= motor_pins_seen_high(100);
    }

    put("PWM pulsing on ");
    put_motors(before);
    put("; high after stop_now(), PWM or 20 DShot frames: ");
    put_motors(after);
    put(timer_stopped ? "; timer stopped" : "; timer still running");
    return before == 0xFU && after == 0 && timer_stopped;
}

// ---- The fault handler: a check that spans a restart ------------------------------------------

// The run's counts, kept across the restart the fault check makes: in .noinit, like the fault
// handler's own record, so the start-up code leaves them alone.
struct Resume {
    std::uint32_t marker;
    std::uint32_t passed;
    std::uint32_t failed;
};
[[gnu::section(".noinit")]] Resume g_resume;
// Says g_resume holds a run's counts, not whatever RAM powered up with.
constexpr std::uint32_t kResumeMarker = 0x5E1F7E57U;

// CFSR's "undefined instruction" bit, and HFSR's "passed on to the hard fault" bit
// (docs/firmware/3-settings-link.md, "Faults").
constexpr std::uint32_t kUndefinedInstruction = 1U << 16U;
constexpr std::uint32_t kForced = 1U << 30U;

// Runs an instruction the chip doesn't have. UDF, "permanently undefined", is in every Arm
// instruction set for exactly this.
[[gnu::noinline, noreturn]] void make_a_fault() {
    asm volatile("udf #0");
    __builtin_unreachable();
}

// The first half: keep the counts so far, then fault. The fault handler restarts the board.
[[noreturn]] void start_fault_check(std::uint32_t passed, std::uint32_t failed) {
    g_resume = {.marker = kResumeMarker, .passed = passed, .failed = failed};
    hal::delay_ms(60); // the console sends what's queued first: 512 bytes take 45 ms
    make_a_fault();
}

// The second half, after the restart: is what the fault handler wrote down the fault made above?
bool check_fault_record(const std::optional<fw::FaultReport>& report) {
    if (!report) {
        put("the board restarted, but the fault handler left no record");
        return false;
    }
    // A function's address has bit 0 set, which marks Thumb code; the instruction is at the even
    // address below it.
    const auto made_at = reinterpret_cast<std::uintptr_t>(&make_a_fault) & ~std::uintptr_t{1};
    const bool right_place = report->pc >= made_at && report->pc < made_at + 8U;
    const bool in_loop = (report->xpsr & 0x1FFU) == 0U;
    put("the board restarted; the record says PC 0x");
    put_hex(report->pc, 8);
    put(right_place ? " (where the fault was made)" : " (not where the fault was made)");
    put(in_loop ? ", in the main loop" : ", in an interrupt");
    put(", CFSR 0x");
    put_hex(report->cfsr, 8);
    put(", HFSR 0x");
    put_hex(report->hfsr, 8);
    return right_place && in_loop && (report->cfsr & kUndefinedInstruction) != 0 &&
           (report->hfsr & kForced) != 0;
}

struct Check {
    std::string_view name;
    bool (*run)();
};

constexpr std::array kChecks{
    Check{.name = "clock", .run = check_clock},
    Check{.name = "DShot on the pins", .run = check_dshot_pins},
    Check{.name = "DShot command on the pins", .run = check_dshot_command},
    Check{.name = "DShot600", .run = check_dshot600},
    Check{.name = "DShot600, paced", .run = check_dshot600_paced},
    Check{.name = "DShot300", .run = check_dshot300},
    Check{.name = "PWM", .run = check_pwm},
    Check{.name = "motors stop now", .run = check_motors_stop_now},
    Check{.name = "receiver port", .run = check_receiver_uart},
    Check{.name = "IMU", .run = check_imu},
    Check{.name = "IMU interrupt", .run = check_imu_interrupt},
    Check{.name = "settings flash", .run = check_settings_flash},
};

// Every check, then the fault check, whose fault restarts the board: finish() prints the rest.
[[noreturn]] void run_all() {
    put("\r\nSelf-test, ");
    put(board::kName);
    put(", firmware ");
    put(fc::version());
    put("\r\n");
    std::uint32_t failed = 0;
    for (const Check& check : kChecks) {
        put(check.name);
        put(": ");
        const bool ok = check.run();
        put(ok ? "  [PASS]\r\n" : "  [FAIL]\r\n");
        failed += ok ? 0U : 1U;
    }
    start_fault_check(static_cast<std::uint32_t>(kChecks.size()) - failed, failed);
}

// After the fault check's restart: its line, then the totals.
void finish(const std::optional<fw::FaultReport>& report, std::uint32_t passed,
            std::uint32_t failed) {
    put("fault handler: ");
    const bool ok = check_fault_record(report);
    put(ok ? "  [PASS]\r\n" : "  [FAIL]\r\n");
    passed += ok ? 1U : 0U;
    failed += ok ? 0U : 1U;

    // Leave the motor outputs as the firmware does: the board's protocol, stopped.
    hal::Motors motors;
    (void)motors.init(board::kMotorProtocol);

    put_u32(passed);
    put(" passed, ");
    put_u32(failed);
    put(" failed.\r\n");
}

} // namespace

int main() {
    board::init();
    hal::time_init();
    hal::gpio_output(board::kLed, !board::kLedOnHigh);
    (void)g_console.init(board::kSettingsPort);

    // Back from the fault check's restart, or from a crash of the self-test itself.
    const std::optional<fw::FaultReport> report = hal::take_fault_report();
    if (g_resume.marker == kResumeMarker) {
        g_resume.marker = 0;
        finish(report, g_resume.passed, g_resume.failed);
    } else if (report) {
        put("\r\nThe self-test crashed last time: PC 0x");
        put_hex(report->pc, 8);
        put(", CFSR 0x");
        put_hex(report->cfsr, 8);
        put("\r\n");
    }

    constexpr std::uint32_t kPromptEveryMs = 3000;
    std::uint32_t last_prompt_ms = 0;
    bool prompted = false;
    for (;;) {
        const std::uint32_t now = hal::millis();
        std::uint8_t byte = 0;
        if (g_console.read(byte)) {
            run_all(); // doesn't come back: its last check restarts the board
        }
        if (!prompted || now - last_prompt_ms >= kPromptEveryMs) {
            put("Self-test ready. ESC unplugged or propellers off? Then press Enter.\r\n");
            last_prompt_ms = hal::millis();
            prompted = true;
        }
        // A short flash every second: not the firmware's blink, so the two can be told apart.
        hal::gpio_write(board::kLed, ((now % 1000U) < 50U) == board::kLedOnHigh);
    }
}
