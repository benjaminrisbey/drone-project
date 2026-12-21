// The Lucid H7's self-test: a second program for the board that checks the drivers against the
// chip itself, with nothing wired up.
//
//   cmake --build --preset firmware-lucid-debug --target selftest
//
// sends it to the board, runs it and prints its report. The report goes the way the program
// came, which needs none of our drivers to work: the self-test writes it to a page of RAM
// (report.hpp), restarts the chip into its USB loader, and the computer reads the page out.
// The first time, the board must be in the loader already (hold BOOT while plugging in). After
// that it is whenever the self-test has run, which it does each time the board is powered: no
// button needed to send the next program. Nor from the flight firmware, which goes there when
// the settings link asks it to.
//
// How it checks without anything connected:
//   - The two IMUs are on the board: each is asked who it is, then read for half a second, which
//     at rest should show 1 g and no rotation. The first one's data-ready pulses are counted.
//   - The motor outputs are measured inside the chip. A second timer is set to count only while
//     a signal inside the chip is high ("gated mode"), and that signal is one motor's output. So
//     after a DShot frame its count is how long that motor's line was high in total, in timer
//     ticks: every bit of the frame adds its pulse to it. PWM pulses are measured one at a time
//     the same way. TIM1 measures TIM3's two motors, and TIM8 measures TIM5's.
//   - The receiver's serial port is put in half-duplex mode, which joins its receiver to its own
//     TX line inside the chip: it hears the bytes it sends itself.
//   - The converter that measures the battery measures two things inside the chip whose right
//     answers are known, its reference voltage and its temperature, and then the battery's pin,
//     which with no battery reads only what leaks back from the USB socket's 5 V.
//   - The settings' flash sector is read, and that is all: nothing here erases or writes it
//     unless it holds a request to, which only `scripts/run-selftest-dfu.sh --try-saving` puts
//     there (it erases the sector to do so). Then the self-test saves to it for real: see "The
//     settings' flash sector" below.
//   - The USB socket is the one thing that is connected, to the computer the report goes to.
//     The self-test joins the bus as a serial port for a few seconds, as the firmware does for
//     good, and passes if the computer finds it and sets it up, with the chip's 48 MHz clock
//     following the computer's. `scripts/run-selftest-dfu.sh --try-usb` also sends it bytes,
//     which must all come back with every bit turned over. Then it leaves the bus: the loader
//     is another USB device, on the same socket.
//   - The last check makes a real fault on purpose. The fault handler restarts the board, and the
//     self-test picks up where it left off (its counts are kept in .noinit RAM, as the fault
//     handler's record is) and checks what the handler wrote down.
//   - The report itself is a check: it crosses two restarts in RAM, and its last line is written
//     just before the second.
//
// What reaches the motor pins, and so the ESC plugged into them: the "stop" frames and idle
// pulses the firmware sends when it starts, and one DShot frame slowed 10 000 times (pulses of 6
// and 12 ms, which no ESC protocol accepts) to read back from the pins. Everything at real speed,
// with throttle in it, is made with the pins switched away from the timers. Even so: no battery,
// and propellers off. The battery check runs before the motor checks, and unless it shows that
// no battery is plugged in they send nothing and fail. The board runs this each time it is powered,
// for as long as it holds it.

#include "board.hpp"
#include "chip/stm32h7/clocks.hpp"
#include "hal/adc.hpp"
#include "hal/battery.hpp"
#include "hal/fault.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/sd_card.hpp"
#include "hal/spi.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"
#include "hal/uart.hpp"
#include "hal/usb_serial.hpp"
#include "report.hpp"

#include <fc/flight_controller.hpp>
#include <fc/version.hpp>
#include <fw/fault_report.hpp>
#include <fw/imu_convert.hpp>
#include <fw/settings.hpp>
#include <fw/settings_store.hpp>
#include <proto/dshot.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stm32h7xx.h>
#include <string_view>

namespace {

hal::Uart g_serial;

hal::SpiBus g_imu_bus;
hal::SpiDevice g_imu_spi{g_imu_bus, board::kImuCs};
board::ImuDriver g_imu{g_imu_spi};
bool g_imu_found = false;

hal::SpiBus g_imu2_bus;
hal::SpiDevice g_imu2_spi{g_imu2_bus, board::kImu2Cs};
board::ImuDriver g_imu2{g_imu2_spi};

volatile std::uint32_t g_edges = 0; // counted by the data-ready pin's interrupt

// ---- Printing, into the report ----------------------------------------------------------------

void put(std::string_view text) {
    board::report_put(text);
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

// To two decimal places.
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

void put_three(const std::array<float, 3>& values) {
    put_fixed(values[0]);
    put(", ");
    put_fixed(values[1]);
    put(", ");
    put_fixed(values[2]);
}

// ---- Measuring the motor timers' outputs with two more timers -----------------------------------

// Each motor's timer has a trigger output that can follow one of its channels' outputs, and a
// second timer, the "gate counter", that counts only while that trigger is high. Which timer's
// trigger reaches which counter, and on which of its trigger inputs, is fixed inside the chip:
// TIM3's reaches TIM1 on input 2, TIM5's reaches TIM8 on input 3. With the wrong one the count
// would stand still, and every frame below would be wrong.
struct Gate {
    TIM_TypeDef* motor_timer;
    TIM_TypeDef* counter;
    std::uint32_t input;   // which of the counter's internal trigger inputs
    std::uint32_t channel; // the motor's channel on its timer, 1 to 4
};

Gate gate_of(std::size_t motor) {
    switch (motor) {
    case 0:
        return {.motor_timer = TIM3, .counter = TIM1, .input = 2, .channel = 3};
    case 1:
        return {.motor_timer = TIM3, .counter = TIM1, .input = 2, .channel = 4};
    case 2:
        return {.motor_timer = TIM5, .counter = TIM8, .input = 3, .channel = 1};
    default:
        return {.motor_timer = TIM5, .counter = TIM8, .input = 3, .channel = 2};
    }
}

// Starts the gate counter for one motor (0 to 3), counting its timer's clock divided by `divide`
// while that motor's output is high. Both counters have 16 bits: a DShot frame's pulses fit
// undivided, a PWM pulse doesn't. Returns the counter.
TIM_TypeDef* gate_start(std::size_t motor, std::uint32_t divide) {
    const Gate gate = gate_of(motor);
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;
    // The trigger output follows the channel's output: 4 for channel 1, up to 7 for channel 4.
    gate.motor_timer->CR2 =
        (gate.motor_timer->CR2 & ~TIM_CR2_MMS) | ((3U + gate.channel) << TIM_CR2_MMS_Pos);
    TIM_TypeDef* counter = gate.counter;
    counter->CR1 = 0;
    counter->PSC = divide - 1U;
    counter->ARR = 0xFFFFU;
    counter->EGR = TIM_EGR_UG;
    counter->SMCR = (gate.input << TIM_SMCR_TS_Pos) | (0b101U << TIM_SMCR_SMS_Pos); // gated mode
    counter->CNT = 0;
    counter->CR1 = TIM_CR1_CEN;
    return counter;
}

void gates_stop() {
    for (TIM_TypeDef* counter : {TIM1, TIM8}) {
        counter->CR1 = 0;
        counter->SMCR = 0;
    }
    TIM3->CR2 &= ~TIM_CR2_MMS;
    TIM5->CR2 &= ~TIM_CR2_MMS;
}

// The gate counter stands still while the measured line is low.
bool gate_idle(const TIM_TypeDef* counter) {
    const std::uint32_t before = counter->CNT;
    hal::delay_us(5);
    return counter->CNT == before;
}

// The width of the next whole pulse on the measured line, in the counter's ticks, and when it
// started. Returns 0 if no pulse comes within 10 ms.
std::uint32_t measure_pulse_ticks(TIM_TypeDef* counter, std::uint32_t& started_us) {
    constexpr std::uint32_t kTimeoutUs = 10'000;
    const std::uint32_t begin = hal::micros();
    while (!gate_idle(counter)) { // a pulse is going by: let it finish
        if (hal::micros() - begin > kTimeoutUs) {
            return 0;
        }
    }
    counter->CNT = 0;
    while (counter->CNT == 0) { // the next one starts
        if (hal::micros() - begin > kTimeoutUs) {
            return 0;
        }
    }
    started_us = hal::micros();
    while (!gate_idle(counter)) { // and ends
        if (hal::micros() - begin > 2U * kTimeoutUs) {
            return 0;
        }
    }
    return counter->CNT;
}

// Switches the motor pins from the timers to plain outputs held low, so nothing the timers do
// from here on leaves the chip.
void detach_motor_pins() {
    for (const hal::Pin& pin : board::kMotorPins) {
        hal::gpio_output(pin, false);
    }
}

// Waits for a DShot frame's last slots to be fetched: both DMA streams then switch themselves
// off.
bool dshot_frame_done() {
    for (std::uint32_t i = 0; i < 1'000'000U; ++i) {
        if (((DMA1_Stream0->CR | DMA1_Stream1->CR) & DMA_SxCR_EN) == 0) {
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

// A bit for each motor pin that is a plain output set low, as board::init() leaves them: bit 0
// for motor 1. Read from the port's registers: MODER says how the pin is used (0b01 is an
// output), and ODR what level it is told to drive.
std::uint32_t motor_pins_held_low() {
    std::uint32_t held = 0;
    for (std::size_t i = 0; i < board::kMotorPins.size(); ++i) {
        const hal::Pin pin = board::kMotorPins[i];
        const auto* gpio = reinterpret_cast<const GPIO_TypeDef*>(
            GPIOA_BASE + (static_cast<std::uint32_t>(pin.port) * 0x400U));
        const bool output = ((gpio->MODER >> (2U * pin.number)) & 0b11U) == 0b01U;
        const bool low = (gpio->ODR & (1U << pin.number)) == 0;
        held |= (output && low) ? 1U << i : 0U;
    }
    return held;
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

// ---- The checks. Each prints what it found and returns whether that was right. ----------------

// Which chip this is, from its identity register: the device (0x450 is the H742, H743, H753 and
// H750) and its revision, which decides how fast it may run.
bool check_chip() {
    const std::uint32_t idcode = DBGMCU->IDCODE;
    const std::uint32_t device = idcode & DBGMCU_IDCODE_DEV_ID;
    const std::uint32_t revision = idcode >> DBGMCU_IDCODE_REV_ID_Pos;
    put("device 0x");
    put_hex(device, 3);
    put(", revision ");
    switch (revision) {
    case 0x1001U:
        put("Z");
        break;
    case 0x1003U:
        put("Y");
        break;
    case 0x2001U:
        put("X");
        break;
    case 0x2003U:
        put("V");
        break;
    default:
        put("unknown");
        break;
    }
    put(" (0x");
    put_hex(revision, 4);
    put(revision == 0x2003U ? "): may run at 480 MHz" : "): 400 MHz is its limit");
    return device == 0x450U;
}

// One region of the memory protection unit, read back: whether it is on, starts at `start`, is
// `size_field` in size, and is ordinary memory that is never cached.
bool region_never_cached(std::uint32_t region, std::uintptr_t start, std::uint32_t size_field) {
    MPU->RNR = region;
    const std::uint32_t rasr = MPU->RASR;
    constexpr std::uint32_t kKind = MPU_RASR_TEX_Msk | MPU_RASR_C_Msk | MPU_RASR_B_Msk;
    return (MPU->RBAR & MPU_RBAR_ADDR_Msk) == start && (rasr & MPU_RASR_ENABLE_Msk) != 0 &&
           ((rasr & MPU_RASR_SIZE_Msk) >> MPU_RASR_SIZE_Pos) == size_field &&
           (rasr & kKind) == (4U << MPU_RASR_TEX_Pos);
}

// How long the CPU takes to read 8 KiB of the program's own flash, a word at a time.
std::uint32_t read_flash_us() {
    const auto* words = reinterpret_cast<const volatile std::uint32_t*>(FLASH_BANK1_BASE);
    std::uint32_t sum = 0;
    const std::uint32_t start = hal::micros();
    for (std::size_t i = 0; i < 2048; ++i) {
        sum += words[i];
    }
    (void)sum;
    return hal::micros() - start;
}

// The caches, as board::init() left them: both on, and the two stretches of memory that change
// without the CPU writing them (the buffers DMA uses, and the settings' sector of flash) marked
// as never cached, in every mode the CPU runs in.
bool check_caches() {
    const bool icache = (SCB->CCR & SCB_CCR_IC_Msk) != 0;
    const bool dcache = (SCB->CCR & SCB_CCR_DC_Msk) != 0;
    put(icache ? "instruction cache on" : "instruction cache OFF");
    put(dcache ? ", data cache on" : ", data cache OFF");
    constexpr std::uint32_t kUnitOn =
        MPU_CTRL_ENABLE_Msk | MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_HFNMIENA_Msk;
    const bool unit_on = (MPU->CTRL & kUnitOn) == kUnitOn;
    const bool buffers = region_never_cached(0, 0x24000000U, ARM_MPU_REGION_SIZE_512KB);
    const bool settings = region_never_cached(1, 0x081E0000U, ARM_MPU_REGION_SIZE_128KB);
    put(unit_on ? "; never cached: " : "; the memory protection unit is OFF; never cached: ");
    put(buffers ? "AXI SRAM (the DMA's buffers)" : "NOT AXI SRAM");
    put(settings ? ", the settings' sector" : ", NOT the settings' sector");
    // Not a pass or a fail, only what the data cache is worth: the same flash read twice.
    const std::uint32_t first_us = read_flash_us();
    const std::uint32_t second_us = read_flash_us();
    put("; 8 KiB of flash read in ");
    put_u32(first_us);
    put(" us, and again in ");
    put_u32(second_us);
    put(" us");
    return icache && dcache && unit_on && buffers && settings;
}

// The chip's own USB loader, which this report leaves through: is it where
// board::restart_into_loader() looks for it? Its stack is printed because the report's page is
// RAM the loader must leave alone.
bool check_loader() {
    const board::Loader loader = board::loader();
    put("its stack starts at 0x");
    put_hex(loader.stack, 8);
    put(", its code at 0x");
    put_hex(loader.entry, 8);
    return loader.plausible();
}

bool check_clock() {
    put_u32(hal::cpu_hz());
    put(" Hz, from ");
    put(board::clock_from_hse() ? "the board's 8 MHz crystal"
                                : "the internal oscillator (the crystal didn't start)");

    // 100 ticks of the millisecond count, timed with the microsecond timer, and the same stretch
    // counted in the CPU's cycles.
    std::uint32_t start_ms = hal::millis();
    while (hal::millis() == start_ms) {
    }
    start_ms = hal::millis();
    const std::uint32_t start_us = hal::micros();
    const std::uint32_t start_cycles = hal::cycles();
    while (hal::millis() - start_ms < 100U) {
    }
    const std::uint32_t took_us = hal::micros() - start_us;
    const std::uint32_t took_cycles = hal::cycles() - start_cycles;
    put("; 100 ticks took ");
    put_u32(took_us);
    put(" us and ");
    put_u32(took_cycles);
    put(" CPU cycles");

    const std::uint32_t cycles_per_100_ms = hal::cpu_hz() / 10U;
    return hal::cpu_hz() == board::kCpuHz && board::clock_from_hse() && took_us > 99'900U &&
           took_us < 100'100U && took_cycles > cycles_per_100_ms - (cycles_per_100_ms / 1000U) &&
           took_cycles < cycles_per_100_ms + (cycles_per_100_ms / 1000U);
}

// One IMU: its identity, then half a second of readings, which at rest should add up to 1 g
// with no rotation. Printed along the chip's own axes, and as `axes` turns them into the quad's.
// Returns whether the chip was found and whether its readings were right. Which way the 1 g
// points isn't checked: the test runs however the drone happens to be lying.
struct ImuResult {
    bool found;
    bool ok;
};
ImuResult check_one_imu(hal::SpiBus& bus, const hal::SpiConfig& config, hal::SpiDevice& spi,
                        board::ImuDriver& imu, const fw::AxisMap& axes) {
    if (!bus.init(config)) {
        put("SPI");
        put_u32(config.index);
        put(" has no clock, or isn't one of the chip's buses");
        return {.found = false, .ok = false};
    }
    spi.init();
    const bool found = imu.init();
    put("identity register reads 0x");
    put_hex(imu.who_am_i(), 2);

    if (!found) {
        // Nothing drives MISO, so a read returns whatever the pin's own pull makes it. Seeing
        // both all ones and all zeroes shows the bus is clocking bytes in.
        const std::uint8_t pulled_up = spi.read_reg(0x75);
        hal::gpio_alternate(config.miso, config.af, hal::Pull::Down);
        const std::uint8_t pulled_down = spi.read_reg(0x75);
        hal::gpio_alternate(config.miso, config.af, hal::Pull::Up);
        put(", not the ");
        put(imu.name());
        put("'s 0x");
        put_hex(board::ImuDriver::kWhoAmI, 2);
        put(", or its set-up didn't read back. The bus reads 0x");
        put_hex(pulled_up, 2);
        put(" pulled up and 0x");
        put_hex(pulled_down, 2);
        put(" pulled down");
        return {.found = false, .ok = false};
    }

    constexpr int kSamples = 500;
    std::array<float, 3> accel_g{};
    std::array<float, 3> gyro_dps{};
    for (int i = 0; i < kSamples; ++i) {
        hal::delay_ms(1);
        fw::ImuRaw raw;
        if (!imu.read(raw)) {
            put(": the ");
            put(imu.name());
            put(" answered, then a read failed");
            return {.found = true, .ok = false};
        }
        for (std::size_t axis = 0; axis < 3; ++axis) {
            accel_g[axis] += static_cast<float>(raw.accel[axis]) /
                             board::ImuDriver::kAccelRange.counts_per_unit / kSamples;
            gyro_dps[axis] += static_cast<float>(raw.gyro[axis]) /
                              board::ImuDriver::kGyroRange.counts_per_unit / kSamples;
        }
    }
    const float g = std::sqrt((accel_g[0] * accel_g[0]) + (accel_g[1] * accel_g[1]) +
                              (accel_g[2] * accel_g[2]));
    put(": ");
    put(imu.name());
    put(". Along the chip's X, Y, Z: accelerometer ");
    put_three(accel_g);
    put(" g (");
    put_fixed(g);
    put(" g in all), gyro ");
    put_three(gyro_dps);
    put(" deg/s. As forward, right, down: ");
    const fc::Vec3 body = fw::to_body(accel_g, axes);
    put_three({body.x, body.y, body.z});
    put(" g (level and still it should read 0, 0, -1)");
    constexpr float kStillDps = 5.0F;
    const bool ok = g > 0.9F && g < 1.1F && std::fabs(gyro_dps[0]) < kStillDps &&
                    std::fabs(gyro_dps[1]) < kStillDps && std::fabs(gyro_dps[2]) < kStillDps;
    return {.found = true, .ok = ok};
}

// The IMU the firmware flies on.
bool check_imu() {
    const ImuResult result =
        check_one_imu(g_imu_bus, board::kImuSpi, g_imu_spi, g_imu, board::kImuAxes);
    g_imu_found = result.found;
    return result.ok;
}

// The second IMU, which the firmware doesn't use yet.
bool check_imu2() {
    return check_one_imu(g_imu2_bus, board::kImu2Spi, g_imu2_spi, g_imu2, board::kImu2Axes).ok;
}

void on_edge() {
    g_edges = g_edges + 1;
}

// The first IMU's data-ready pin as an interrupt: it should pulse once a sample, as often as
// the driver says it set the chip up for (kSampleHz), which is the rate the control loop runs
// at.
bool check_imu_interrupt() {
    if (!g_imu_found) {
        put("not tried: the IMU didn't answer");
        return false;
    }
    if (!hal::exti_enable(board::kImuInt, true, on_edge, 1)) {
        put("the pin's interrupt line is taken");
        return false;
    }
    g_edges = 0;
    hal::delay_ms(200);
    const std::uint32_t edges = g_edges;
    // The chip's clock is its own: within 2 % of ours.
    const std::uint32_t expected = board::ImuDriver::kSampleHz / 5U;
    put_u32(edges);
    put(" data-ready pulses in 200 ms (");
    put_u32(expected);
    put(" at ");
    put_u32(board::ImuDriver::kSampleHz);
    put(" a second)");
    return edges >= expected - (expected / 50U) && edges <= expected + (expected / 50U);
}

// The receiver's serial port at its real speed, hearing what it sends itself: through the
// interrupt handler and both queues.
bool check_serial_port() {
    static_assert(board::kReceiverUart.index == 6, "the half-duplex switch below is USART6's");
    constexpr std::size_t kCount = 256;

    (void)g_serial.init(board::kReceiverUart);
    // Half-duplex: the receiver listens to the TX line. Pulled up, so the line idles high
    // between bytes, when the transmitter lets go of it.
    USART6->CR1 &= ~USART_CR1_UE;
    USART6->CR3 |= USART_CR3_HDSEL;
    USART6->CR1 |= USART_CR1_UE;
    hal::gpio_alternate(board::kReceiverUart.tx, board::kReceiverUart.af, hal::Pull::Up);
    hal::delay_ms(2);
    std::uint8_t byte = 0;
    while (g_serial.read(byte)) {
    }
    const std::uint32_t lost_before = g_serial.rx_lost();

    std::array<std::uint8_t, kCount> sent{};
    for (std::size_t i = 0; i < sent.size(); ++i) {
        sent[i] = static_cast<std::uint8_t>((i * 7U) + 3U);
    }
    const std::size_t queued = g_serial.write(sent);
    hal::delay_ms(20); // 256 bytes take 6 ms

    std::size_t heard = 0;
    bool in_order = true;
    while (g_serial.read(byte)) {
        in_order = in_order && heard < sent.size() && byte == sent[heard];
        ++heard;
    }

    USART6->CR1 &= ~USART_CR1_UE;
    USART6->CR3 &= ~USART_CR3_HDSEL;
    USART6->CR1 |= USART_CR1_UE;
    hal::gpio_alternate(board::kReceiverUart.tx, board::kReceiverUart.af);

    const std::uint32_t lost = g_serial.rx_lost() - lost_before;
    put_u32(static_cast<std::uint32_t>(heard));
    put(" of ");
    put_u32(static_cast<std::uint32_t>(kCount));
    put(" bytes heard back at ");
    put_u32(board::kReceiverUart.baud);
    put(in_order ? " baud, in order, " : " baud, NOT in order, ");
    put_u32(lost);
    put(" lost");
    return queued == kCount && heard == kCount && in_order && lost == 0;
}

// ---- The converter that measures the battery ----------------------------------------------------

// What one input read over kAdcReadings readings.
struct AdcReadings {
    std::uint32_t mean{};
    std::uint32_t lowest{};
    std::uint32_t highest{};
    bool all_came{};
};

constexpr std::uint32_t kAdcReadings = 64;
constexpr std::uint32_t kAdcStarts = 50;
// Under this, in millivolts of battery, no battery is plugged in: it is more than the USB
// socket's 5 V can put on the battery's wires by leaking back through the board (2.6 V on ours),
// and less than a two-cell pack has unless it is ruined.
constexpr std::uint32_t kNoBatteryMv = 5500;
// How long the firmware's own reading is given to settle, and how far it may be from the
// figure worked out here.
constexpr std::uint32_t kBatterySettleMs = 300;
constexpr std::uint32_t kBatteryAgreeMv = 100;

// Cleared by the battery check only once it has shown that no battery is plugged in. Until then
// the motor checks after it send nothing: the self-test's rule is no battery, and this is the
// self-test keeping it. It starts set, so that a battery check that gives up part of the way
// (the converter won't start, a reading never comes) or is never reached leaves the motors
// alone, rather than letting them run as if it had found no battery.
bool g_battery_may_be_connected = true;

// For the top of each motor check: true, with the reason printed, if it mustn't run.
bool battery_forbids() {
    if (g_battery_may_be_connected) {
        put("not run: the battery check didn't show that no battery is connected");
    }
    return g_battery_may_be_connected;
}

AdcReadings read_input(hal::Adc& adc, hal::AdcInput input) {
    AdcReadings found{.lowest = 0xFFFFU, .all_came = true};
    std::uint32_t sum = 0;
    for (std::uint32_t i = 0; i < kAdcReadings; ++i) {
        const auto reading = adc.read(input);
        if (!reading) {
            found.all_came = false;
            return found;
        }
        sum += *reading;
        found.lowest = std::min<std::uint32_t>(found.lowest, *reading);
        found.highest = std::max<std::uint32_t>(found.highest, *reading);
    }
    found.mean = (sum + (kAdcReadings / 2U)) / kAdcReadings;
    return found;
}

// A reading as millivolts at the pin, given the supply's.
std::uint32_t pin_mv(std::uint32_t reading, float supply_volts) {
    return static_cast<std::uint32_t>(
        (static_cast<float>(reading) / hal::kAdcFullScale * supply_volts * 1000.0F) + 0.5F);
}

// With no battery there is no battery voltage to check, so this checks the converter, against
// the two things inside the chip whose right answers are known: the reference voltage, which the
// factory measured on this chip at 3.3 V, and the temperature sensor. If the converter's clock,
// its calibration or its arithmetic were wrong, the supply wouldn't come out near 3.3 V and the
// chip near room temperature. Then the two battery pins. The current pin should read nothing,
// and the voltage pin little: the USB socket's 5 V leaks back to the battery's wires through
// the board, but more than kNoBatteryMv there means a battery is plugged in, which the
// self-test's rule forbids. It runs before the motor checks so that they can keep that rule.
bool check_battery() {
    hal::gpio_analog(board::kBatteryVoltage);
    hal::gpio_analog(board::kBatteryCurrent);
    // Started many times over, because a start that fails now and then would be easy to miss:
    // each start is a reset of the converter and a new calibration.
    hal::Adc adc;
    std::uint32_t failed_starts = 0;
    std::uint32_t slowest_start_us = 0;
    for (std::uint32_t i = 0; i < kAdcStarts; ++i) {
        const std::uint32_t init_start = hal::micros();
        failed_starts += adc.init() ? 0U : 1U;
        slowest_start_us = std::max(slowest_start_us, hal::micros() - init_start);
    }
    put("converter at ");
    put_u32(hal::Adc::clock_hz());
    put(" Hz; started ");
    put_u32(kAdcStarts);
    put(" times, ");
    put_u32(failed_starts);
    put(" failed, the slowest ");
    put_u32(slowest_start_us);
    put(" us; calibration ");
    put_u32(ADC3->CALFACT & ADC_CALFACT_CALFACT_S);
    if (failed_starts != 0 || !adc.init()) {
        return false;
    }

    // One reading the way the firmware takes them: started, then asked for until it comes.
    if (!adc.start(hal::Adc::reference())) {
        put("; a reading wouldn't start");
        return false;
    }
    const std::uint32_t reading_start = hal::micros();
    std::optional<std::uint16_t> first;
    while (!first && hal::micros() - reading_start < 10'000U) {
        first = adc.result();
    }
    const std::uint32_t reading_us = hal::micros() - reading_start;
    if (!first) {
        put("; a reading never finished");
        return false;
    }
    put("; a reading takes ");
    put_u32(reading_us);
    put(" us");

    const AdcReadings reference = read_input(adc, hal::Adc::reference());
    const AdcReadings temperature = read_input(adc, hal::Adc::temperature());
    const AdcReadings voltage = read_input(adc, board::kBatteryVoltageInput);
    const AdcReadings current = read_input(adc, board::kBatteryCurrentInput);
    if (!reference.all_came || !temperature.all_came || !voltage.all_came || !current.all_came) {
        put("; a reading never finished");
        return false;
    }

    const float supply = hal::Adc::supply_volts(static_cast<std::uint16_t>(reference.mean));
    const auto supply_mv = static_cast<std::uint32_t>((supply * 1000.0F) + 0.5F);
    const float chip_c =
        hal::Adc::temperature_c(static_cast<std::uint16_t>(temperature.mean), supply);
    const std::uint32_t voltage_mv = pin_mv(voltage.mean, supply);
    const std::uint32_t battery_mv = static_cast<std::uint32_t>(
        (static_cast<float>(voltage_mv) * board::kBatteryVoltageScale) + 0.5F);
    const std::uint32_t current_mv = pin_mv(current.mean, supply);

    put("; reference reads ");
    put_u32(reference.mean);
    put(" (");
    put_u32(reference.lowest);
    put(" .. ");
    put_u32(reference.highest);
    put("), so the supply is ");
    put_u32(supply_mv);
    put(" mV; chip at ");
    put_fixed(chip_c);
    put(" C; voltage pin ");
    put_u32(voltage_mv);
    put(" mV (");
    put_u32(pin_mv(voltage.lowest, supply));
    put(" .. ");
    put_u32(pin_mv(voltage.highest, supply));
    put("), a battery of ");
    put_u32(battery_mv);
    put(" mV; current pin ");
    put_u32(current_mv);
    put(" mV");

    // Then the firmware's own way to the same figure (battery.cpp): started as the firmware
    // starts it, and asked as often as the main loop asks.
    hal::Battery battery;
    const bool firmware_started = battery.init();
    const std::uint32_t settle_start = hal::millis();
    while (hal::millis() - settle_start < kBatterySettleMs) {
        battery.poll(hal::millis());
    }
    const std::uint32_t firmware_mv = battery.millivolts();
    put(firmware_started ? "; the firmware reads " : "; THE FIRMWARE'S READING DIDN'T START: ");
    put_u32(firmware_mv);
    put(" mV");

    // The regulator's 3.3 V within 5 %, readings of the reference within 1 % of each other, a
    // chip between a cold room and its own warmth, the firmware agreeing, and no battery.
    const bool supply_ok = supply_mv > 3135U && supply_mv < 3465U;
    const bool steady = (reference.highest - reference.lowest) * 100U < reference.mean;
    const bool temperature_ok = chip_c > 5.0F && chip_c < 90.0F;
    const bool agrees = firmware_started && firmware_mv < battery_mv + kBatteryAgreeMv &&
                        battery_mv < firmware_mv + kBatteryAgreeMv;
    const bool no_battery = battery_mv < kNoBatteryMv;
    // The battery's figure is worked out from the supply's, so it is only believed when the
    // supply's is: every reading came (or this line isn't reached), the supply is in range, and
    // the battery reads under the limit.
    g_battery_may_be_connected = !(supply_ok && no_battery);
    if (!no_battery) {
        put(": A BATTERY IS CONNECTED, and the self-test is run with none");
    } else if (!supply_ok) {
        put(": with the supply out of range, the battery's figure can't be trusted");
    }
    return supply_ok && steady && temperature_ok && agrees && no_battery;
}

// What the fault handler does first, hal::Motors::stop_now(), without a fault. But before it,
// that the motor pins are already held low, by board::init(): they mustn't float from reset
// until the motor driver starts. Then stop_now() before the outputs have ever been started, as a
// fault early in start-up would find them: the timers' and the DMA's clocks are still off. Then
// with the outputs pulsing: afterwards no motor pin goes high, even as the loop's write() goes on
// starting DShot frames. Only "stop" reaches the pins: PWM's 1000 us pulse and DShot's frame of 0,
// which the firmware sends at start too.
bool check_motors_stop_now() {
    if (battery_forbids()) {
        return false;
    }
    constexpr std::array<float, 4> kStop{0.0F, 0.0F, 0.0F, 0.0F};
    const std::uint32_t held_low = motor_pins_held_low();
    const bool clocks_off = (RCC->AHB1ENR & RCC_AHB1ENR_DMA1EN) == 0 &&
                            (RCC->APB1LENR & (RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN)) == 0;
    hal::Motors::stop_now();
    std::uint32_t after = motor_pins_seen_high(1000);

    hal::Motors motors;
    (void)motors.init(hal::MotorProtocol::Pwm); // a 1000 us pulse on every pin every 2500 us
    const std::uint32_t before = motor_pins_seen_high(3000);
    hal::Motors::stop_now();
    const bool timers_stopped = ((TIM3->CR1 | TIM5->CR1) & TIM_CR1_CEN) == 0;
    after |= motor_pins_seen_high(10'000);

    (void)motors.init(hal::MotorProtocol::Dshot600);
    hal::Motors::stop_now();
    for (int frame = 0; frame < 20; ++frame) {
        motors.write(kStop);
        after |= motor_pins_seen_high(100);
    }

    put("held low from start-up: ");
    put_motors(held_low);
    put("; PWM pulsing on ");
    put_motors(before);
    put("; high after stop_now(), with ");
    put(clocks_off ? "the clocks still off" : "the clocks already on");
    put(", PWM or 20 DShot frames: ");
    put_motors(after);
    put(timers_stopped ? "; timers stopped" : "; a timer still running");
    return held_low == 0xFU && before == 0xFU && after == 0 && timers_stopped;
}

// What check_frames_on_pins() sends.
enum class Frames : std::uint8_t {
    Throttles,  // four throttles, from write()
    OneCommand, // what a change of a motor's direction sends: "turn the reversed way" for motor 2
                // alone, from write_command(), and "stop" for the other three
    Beacon,     // the lost-model finder's beep to all four, from write_command_to_all()
};

// One DShot600 frame for each motor, slowed 10 000 times, read back from the pins themselves:
// the right frame on the right pin, most significant bit first, 16 pulses and then low.
bool check_frames_on_pins(Frames what) {
    if (battery_forbids()) {
        return false;
    }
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
    TIM5->PSC = kSlowdown - 1U;
    constexpr std::size_t kCommandMotor = 1;
    std::array<std::uint16_t, 4> expected_frames{};
    bool sent = true;
    switch (what) {
    case Frames::Throttles:
        for (std::size_t i = 0; i < expected_frames.size(); ++i) {
            expected_frames[i] = proto::dshot_frame(proto::dshot_throttle(kCommands[i]));
        }
        motors.write(kCommands);
        break;
    case Frames::OneCommand:
        expected_frames[kCommandMotor] = proto::dshot_frame(proto::kDshotSpinReversed, true);
        sent = motors.write_command(kCommandMotor, proto::kDshotSpinReversed);
        break;
    case Frames::Beacon:
        expected_frames.fill(proto::dshot_frame(proto::kDshotBeacon1, true));
        sent = motors.write_command_to_all(proto::kDshotBeacon1);
        break;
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
    TIM5->PSC = 0;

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
    return check_frames_on_pins(Frames::Throttles);
}

bool check_dshot_command() {
    return check_frames_on_pins(Frames::OneCommand);
}

bool check_dshot_beacon() {
    return check_frames_on_pins(Frames::Beacon);
}

// Frames at real speed with random throttle on every motor, kept inside the chip. After each
// frame the measured motor's line must have been high for exactly as long as its own frame's
// bits add up to: a frame that was cut short, stretched, or mixed with another motor's shows.
// `gap_us` is the pause between frames: none, or as long as the firmware's loop leaves.
bool check_dshot_timing(hal::MotorProtocol protocol, std::uint32_t kbaud, std::uint32_t frames,
                        std::uint32_t gap_us) {
    if (battery_forbids()) {
        return false;
    }
    constexpr std::int32_t kToleranceTicks = 16; // one tick a bit

    if (chip::timer_hz(true) != chip::timer_hz(false)) {
        put("the gate counters' clock isn't the motor timers': the ticks can't be compared");
        return false;
    }
    hal::Motors motors;
    (void)motors.init(protocol);
    hal::delay_ms(1);
    detach_motor_pins();
    const proto::DshotTiming timing = proto::dshot_timing(chip::timer_hz(false), kbaud);

    std::uint32_t random = 0x2545F491U;
    std::int32_t lowest = 0;
    std::int32_t highest = 0;
    std::uint32_t wrong = 0;
    std::uint32_t stuck = 0;
    std::uint32_t longest_cycles = 0;
    for (std::size_t motor = 0; motor < 4; ++motor) {
        TIM_TypeDef* counter = gate_start(motor, 1);
        for (std::uint32_t n = 0; n < frames; ++n) {
            std::array<float, 4> commands{};
            for (float& command : commands) {
                const std::uint32_t r = next_random(random);
                // One in eight is "stop"; the rest are spread over the whole throttle range.
                command = (r & 7U) == 0 ? 0.0F : static_cast<float>(r >> 8U) / 16777216.0F;
            }
            hal::delay_us(gap_us);
            counter->CNT = 0;
            const std::uint32_t start = hal::cycles();
            motors.write(commands);
            if (!dshot_frame_done()) {
                ++stuck;
                continue;
            }
            longest_cycles = std::max(longest_cycles, hal::cycles() - start);
            hal::delay_us(2);
            const auto high = static_cast<std::int32_t>(counter->CNT);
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
    gates_stop();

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
    return wrong == 0 && stuck == 0 && motors.skipped() == 0 && motors.restarts() == 0;
}

bool check_dshot600() {
    return check_dshot_timing(hal::MotorProtocol::Dshot600, 600, 5000, 0);
}

// As the firmware's loop sends them: a frame a control step. At 8 kHz a step is 125 us, and a
// DShot600 frame is on the wire for 27 of it. The pause is the step less what this check takes
// over each frame, sending it and waiting to measure it: 46 us.
bool check_dshot600_paced() {
    constexpr std::uint32_t kStepUs = 1'000'000U / board::ImuDriver::kSampleHz;
    constexpr std::uint32_t kFrameUs = 46;
    static_assert(kStepUs > kFrameUs, "a DShot600 frame must fit in a control step");
    return check_dshot_timing(hal::MotorProtocol::Dshot600, 600, 4000, kStepUs - kFrameUs);
}

bool check_dshot300() {
    return check_dshot_timing(hal::MotorProtocol::Dshot300, 300, 2000, 0);
}

// A frame that never finishes, made on purpose: TIM3 is told to stop asking its DMA for
// anything, so the stream for motors 1 and 2 stays on for ever. Asked for again while a frame
// could still be going out, a frame is only skipped. Asked for a millisecond later, the driver
// must see that this one is going nowhere, start the outputs afresh, and send: that frame and
// the ones after it are measured on motor 1's line as check_dshot_timing() measures them.
bool check_dshot_restart() {
    if (battery_forbids()) {
        return false;
    }
    constexpr std::int32_t kToleranceTicks = 16; // one tick a bit
    constexpr std::uint32_t kFramesAfter = 200;
    constexpr std::array<float, 4> kCommands{0.25F, 0.5F, 0.75F, 1.0F};

    hal::Motors motors;
    (void)motors.init(hal::MotorProtocol::Dshot600);
    hal::delay_ms(1);
    detach_motor_pins();
    const proto::DshotTiming timing = proto::dshot_timing(chip::timer_hz(false), 600);
    const std::uint16_t frame = proto::dshot_frame(proto::dshot_throttle(kCommands[0]));
    const auto ones = static_cast<std::uint32_t>(std::popcount(frame));
    const auto expected =
        static_cast<std::int32_t>((ones * timing.one) + ((proto::kDshotBits - ones) * timing.zero));

    motors.write(kCommands);
    if (!dshot_frame_done() || motors.skipped() != 0 || motors.restarts() != 0) {
        put("a frame didn't go out as usual before anything was broken");
        return false;
    }

    // Broken: this frame's stream for TIM3 is switched on, and is never asked for a word.
    TIM3->DIER &= ~TIM_DIER_UDE;
    hal::delay_us(100);
    motors.write(kCommands);
    hal::delay_us(100); // three frames' time
    const bool never_ended = (DMA1_Stream0->CR & DMA_SxCR_EN) != 0;
    motors.write(kCommands); // too soon to tell: skipped
    const std::uint32_t skipped = motors.skipped();
    const std::uint32_t restarts_so_soon = motors.restarts();

    hal::delay_ms(1); // as long as the firmware's loop leaves
    TIM_TypeDef* counter = gate_start(0, 1);
    std::int32_t lowest = 0;
    std::int32_t highest = 0;
    std::uint32_t wrong = 0;
    std::uint32_t stuck = 0;
    for (std::uint32_t n = 0; n <= kFramesAfter; ++n) {
        counter->CNT = 0;
        motors.write(kCommands); // the first of these is the one that starts them afresh
        if (!dshot_frame_done()) {
            ++stuck;
            continue;
        }
        hal::delay_us(2);
        const std::int32_t error = static_cast<std::int32_t>(counter->CNT) - expected;
        lowest = std::min(lowest, error);
        highest = std::max(highest, error);
        if (error < -kToleranceTicks || error > kToleranceTicks) {
            ++wrong;
        }
        hal::delay_us(900);
    }
    gates_stop();

    put(never_ended ? "the broken frame never ended; " : "THE BROKEN FRAME ENDED; ");
    put("asked again 100 us on: ");
    put_u32(skipped);
    put(" skipped, ");
    put_u32(restarts_so_soon);
    put(" fresh starts; asked 1 ms on: ");
    put_u32(motors.restarts());
    put(" fresh start, then ");
    put_u32(kFramesAfter + 1U);
    put(" frames within ");
    put_i32(lowest);
    put(" .. ");
    put_i32(highest);
    put(" ticks of the bits sent");
    if (wrong > 0 || stuck > 0) {
        put("; ");
        put_u32(wrong);
        put(" wrong, ");
        put_u32(stuck);
        put(" never finished");
    }
    return never_ended && skipped == 1 && restarts_so_soon == 0 && motors.restarts() == 1 &&
           motors.skipped() == 1 && wrong == 0 && stuck == 0;
}

// PWM: one pulse of each motor measured, and the time from one pulse to the next.
bool check_pwm() {
    if (battery_forbids()) {
        return false;
    }
    constexpr std::array<float, 4> kCommands{0.0F, 0.25F, 0.5F, 1.0F};
    constexpr std::array<std::uint32_t, 4> kExpectedUs{1000, 1250, 1500, 2000};
    constexpr std::uint32_t kPeriodUs = 2500;
    constexpr std::uint32_t kTicksPerUs = 10; // a 2000 us pulse fits the counters' 16 bits

    hal::Motors motors;
    (void)motors.init(hal::MotorProtocol::Pwm);
    detach_motor_pins();
    motors.write(kCommands);
    hal::delay_ms(6); // two periods: the new widths are in effect

    const std::uint32_t divide = chip::timer_hz(true) / (kTicksPerUs * 1'000'000U);
    bool ok = true;
    std::uint32_t first_us = 0;
    std::uint32_t second_us = 0;
    TIM_TypeDef* counter = nullptr;
    for (std::size_t motor = 0; motor < 4; ++motor) {
        counter = gate_start(motor, divide);
        const std::uint32_t ticks = measure_pulse_ticks(counter, first_us);
        put(motor == 0 ? "M" : ", M");
        put_u32(static_cast<std::uint32_t>(motor) + 1U);
        put(" ");
        put_fixed(static_cast<float>(ticks) / static_cast<float>(kTicksPerUs));
        const std::uint32_t expected = kExpectedUs[motor] * kTicksPerUs;
        if (ticks + kTicksPerUs < expected || ticks > expected + kTicksPerUs) {
            ok = false;
            put(" (expected ");
            put_u32(kExpectedUs[motor]);
            put(")");
        }
    }
    (void)measure_pulse_ticks(counter, second_us);
    gates_stop();
    const std::uint32_t period = second_us - first_us;
    put(" us; one every ");
    put_u32(period);
    put(" us");
    return ok && period + 3U > kPeriodUs && period < kPeriodUs + 3U;
}

// ---- The settings' flash sector ---------------------------------------------------------------

// What `scripts/run-selftest-dfu.sh --try-saving` writes at the start of the settings' sector, to
// ask for the checks that erase and write it. Saved settings start with other bytes ("DRST"), and
// putting this there erases them: so the checks can't run over settings anyone meant to keep
// without that command having been given.
constexpr std::string_view kSaveRequest =
    "TRY SAVING: the self-test may erase and write this flash sector.";
static_assert(kSaveRequest.size() == 64);

bool save_requested() {
    const auto region = hal::settings_flash();
    return region.size() >= kSaveRequest.size() &&
           std::equal(kSaveRequest.begin(), kSaveRequest.end(), region.begin(),
                      [](char want, std::uint8_t have) {
                          return static_cast<std::uint8_t>(want) == have;
                      });
}

// The CRC a settings record ends with, low byte first: a number to know one record by.
std::uint32_t record_crc(std::span<const std::uint8_t> region) {
    const std::size_t size = fw::settings_record_size();
    std::uint32_t crc = 0;
    for (std::size_t i = 0; i < 4 && size <= region.size(); ++i) {
        crc |= static_cast<std::uint32_t>(region[size - 4U + i]) << (8U * i);
    }
    return crc;
}

std::uint32_t settings_off_default(const fc::Config& cfg) {
    std::uint32_t count = 0;
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        count += fw::setting_value(cfg, i) != fw::setting_default(i) ? 1U : 0U;
    }
    return count;
}

// True if the flash's three locks are all on: bank 1's, where the program is, bank 2's, where
// the settings are, and the option bytes'. They are after every reset, and a save unlocks only
// bank 2 and locks it again.
bool flash_locked() {
    return (FLASH->CR1 & FLASH_CR_LOCK) != 0 && (FLASH->CR2 & FLASH_CR_LOCK) != 0 &&
           (FLASH->OPTCR & FLASH_OPTCR_OPTLOCK) != 0;
}

// ---- The microSD card -------------------------------------------------------------------------

// What the card's controller's DMA reads into: in AXI SRAM, where it reaches.
constexpr std::size_t kSdTestBlocks = 64;
alignas(32) [[gnu::section(
    ".dma_buffers")]] std::array<std::uint8_t, kSdTestBlocks * hal::kSdBlock> g_sd_buffer;

std::uint32_t little_endian(std::span<const std::uint8_t> bytes, std::size_t at, std::size_t size) {
    std::uint32_t value = 0;
    for (std::size_t i = size; i > 0; --i) {
        value = (value << 8U) | bytes[at + i - 1];
    }
    return value;
}

// A FAT32 volume's first sector: a jump, then 512-byte sectors and "FAT32   " where FAT32 puts
// its file system's name.
bool fat32_boot_sector(std::span<const std::uint8_t> s) {
    return (s[0] == 0xEB || s[0] == 0xE9) && little_endian(s, 11, 2) == 512 &&
           std::string_view{reinterpret_cast<const char*>(&s[82]), 8} == "FAT32   ";
}

// The card, read only: it starts, says what it is, and its first sectors are read, and the
// volume on it described. Nothing is written.
bool check_sd_card() {
    hal::SdCard card;
    const std::uint32_t start = hal::millis();
    if (!card.init(board::kSdCard)) {
        put("no card answered as an SD card should (is one in the slot?)");
        return false;
    }
    const std::array<std::uint32_t, 4> cid = card.cid();
    put("started in ");
    put_u32(hal::millis() - start);
    put(" ms: maker 0x");
    put_hex(cid[0] >> 24U, 2);
    put(", \"");
    // The product's name, five characters in CID bits 103:64.
    const std::array<char, 5> name{
        static_cast<char>(cid[0] & 0xFFU), static_cast<char>(cid[1] >> 24U),
        static_cast<char>((cid[1] >> 16U) & 0xFFU), static_cast<char>((cid[1] >> 8U) & 0xFFU),
        static_cast<char>(cid[1] & 0xFFU)};
    put({name.data(), name.size()});
    put("\", ");
    put_u32(static_cast<std::uint32_t>((static_cast<std::uint64_t>(card.blocks()) * 512U) >> 20U));
    put(" MiB");

    const std::span<std::uint8_t> one = std::span{g_sd_buffer}.first(hal::kSdBlock);
    const std::uint32_t read_start = hal::micros();
    if (!card.read(0, std::span{g_sd_buffer})) {
        put("; reading its first 64 blocks failed");
        return false;
    }
    const std::uint32_t read_us = hal::micros() - read_start;
    put("; 32 KiB read in ");
    put_u32(read_us);
    put(" us");
    if (one[510] != 0x55 || one[511] != 0xAA) {
        put("; its first block isn't a partition table or a boot sector");
        return false;
    }
    std::uint32_t volume = 0;
    if (!fat32_boot_sector(one)) {
        // A partition table: the first entry's type, at 450, and where it starts, at 454.
        const std::uint8_t type = one[450];
        volume = little_endian(one, 454, 4);
        put("; partition 1: type 0x");
        put_hex(type, 2);
        put(" from block ");
        put_u32(volume);
        if (!card.read(volume, one)) {
            put(", which wouldn't read");
            return false;
        }
    }
    if (fat32_boot_sector(one)) {
        const std::uint32_t cluster = little_endian(one, 13, 1) * 512U;
        const std::uint32_t sectors = little_endian(one, 32, 4);
        put("; FAT32: clusters of ");
        put_u32(cluster / 1024U);
        put(" KiB, ");
        put_u32(sectors / 2048U);
        put(" MiB");
    } else if (std::string_view{reinterpret_cast<const char*>(&one[3]), 8} == "EXFAT   ") {
        put("; exFAT, which the flight log can't use: it needs FAT32");
    } else {
        put("; not FAT32");
    }
    return true;
}

// The card started a second time, a step at a time, as the firmware's loop starts one that has
// stopped answering: how long the loop would wait at each step, and that the card is the same
// card afterwards. Read only.
bool check_sd_card_again() {
    hal::SdCard card;
    const std::span<std::uint8_t> before = std::span{g_sd_buffer}.first(hal::kSdBlock);
    const std::span<std::uint8_t> after =
        std::span{g_sd_buffer}.subspan(hal::kSdBlock, hal::kSdBlock);
    if (!card.init(board::kSdCard) || !card.read(0, before)) {
        put("no card to start again");
        return false;
    }
    if (!card.answers()) {
        put("the card, started, doesn't answer when asked its state");
        return false;
    }

    card.begin(board::kSdCard);
    if (card.ready() || card.answers()) {
        put("the card is still called ready with its start-up only begun");
        return false;
    }
    const std::uint32_t start_ms = hal::millis();
    std::uint32_t longest_us = 0;
    std::uint32_t commands = 0; // steps that sent one: the others only looked at the time
    hal::SdCard::Start start = hal::SdCard::Start::Working;
    while (start == hal::SdCard::Start::Working && hal::millis() - start_ms < 3000U) {
        const std::uint32_t step_us = hal::micros();
        start = card.step();
        const std::uint32_t took = hal::micros() - step_us;
        longest_us = std::max(longest_us, took);
        commands += took >= 50U ? 1U : 0U;
    }
    put("started again in ");
    put_u32(hal::millis() - start_ms);
    put(" ms, a step at a time: ");
    put_u32(commands);
    put(" steps sent a command, and the longest took ");
    put_u32(longest_us);
    put(" us");
    if (start != hal::SdCard::Start::Ready || !card.ready()) {
        put("; but it didn't start");
        return false;
    }
    if (!card.answers() || !card.read(0, after)) {
        put("; but then it wouldn't answer, or read");
        return false;
    }
    if (!std::ranges::equal(before, after)) {
        put("; but its first block reads differently");
        return false;
    }
    put("; it answers, and its first block reads as before");
    // A step is one command, or two: a millisecond at the very most at 400 kHz.
    return longest_us < 2000U;
}

// The card's driver and the data cache. A buffer that isn't in .dma_buffers is refused, for a
// read and for a write, before anything is asked of the card. And one that is, is never in the
// cache: filled by the CPU and read back, so that a cache would hold it, then read into from
// the card, it shows the card's block at once, not what the CPU put there.
bool check_sd_card_buffers() {
    hal::SdCard card;
    const std::span<std::uint8_t> block = std::span{g_sd_buffer}.first(hal::kSdBlock);
    const std::span<std::uint8_t> again =
        std::span{g_sd_buffer}.subspan(hal::kSdBlock, hal::kSdBlock);
    if (!card.init(board::kSdCard) || !card.read(0, block)) {
        put("no card to try it on");
        return false;
    }
    alignas(4) static std::array<std::uint8_t, hal::kSdBlock> elsewhere{}; // in DTCM
    // The write is asked for at the block after the card's last, which no card would store:
    // so that if it were ever not refused here, nothing on the card could come to harm.
    if (card.read(0, elsewhere) || card.start_write(card.blocks(), elsewhere) ||
        card.poll() != hal::SdCard::Write::Idle) {
        put("a buffer outside .dma_buffers was NOT refused");
        return false;
    }
    put("a buffer outside .dma_buffers is refused, for a read and for a write");

    std::ranges::fill(again, std::uint8_t{0xA5});
    std::uint32_t seen = 0;
    for (const std::uint8_t byte : again) {
        seen += byte == 0xA5 ? 1U : 0U;
    }
    if (seen != again.size() || !card.read(0, again)) {
        put("; but the card then wouldn't read");
        return false;
    }
    if (!std::ranges::equal(block, again)) {
        put("; but a block read into a buffer the CPU had just filled doesn't show: the CPU "
            "still sees what it wrote");
        return false;
    }
    put("; a block read into a buffer the CPU had just filled shows at once");
    return card.answers();
}

// The sector, read only: nothing is erased or written here.
bool check_settings_flash() {
    // How long the firmware spends on this as it starts: every flash word is read once, with
    // the fault a bad one gives ignored, before any of the sector is trusted.
    const std::uint32_t start_us = hal::micros();
    const auto region = hal::settings_flash();
    const std::uint32_t read_us = hal::micros() - start_us;
    if (region.empty()) {
        put("a flash word in the settings' sector can't be read, as a save cut short by a power "
            "cut can leave it. The firmware would start on the defaults, and its next save "
            "erases the sector, which mends it");
        return false;
    }
    // Read from the chip's registers, none written: which sector that address is, whether the
    // option bytes protect it from writing (a 1 means they don't), and the three locks.
    const auto address = reinterpret_cast<std::uintptr_t>(region.data());
    const bool in_bank2 = address >= FLASH_BANK2_BASE && address <= FLASH_END;
    const std::uint32_t sector = in_bank2 ? (address - FLASH_BANK2_BASE) / FLASH_SECTOR_SIZE : 0;
    const bool writable = in_bank2 && (FLASH->WPSN_CUR2 & (1U << sector)) != 0;
    put_u32(static_cast<std::uint32_t>(region.size() / 1024U));
    put(" KiB at 0x");
    put_hex(address, 8);
    if (in_bank2) {
        put(", bank 2's sector ");
        put_u32(sector);
        put(writable ? ", not write-protected" : ", WRITE-PROTECTED by the option bytes");
    } else {
        put(", NOT in bank 2");
    }
    put(", every flash word of it readable (");
    put_u32(read_us);
    put(" us to read them all)");
    put(flash_locked() ? "; both banks and the option bytes locked"
                       : "; a bank or the option bytes NOT locked");
    fc::Config cfg;
    if (fw::decode_settings(region, cfg)) {
        put(", holding saved settings (");
        put_u32(settings_off_default(cfg));
        put(" of ");
        put_u32(static_cast<std::uint32_t>(fw::setting_count()));
        put(" away from their defaults; record CRC 0x");
        put_hex(record_crc(region), 8);
        put(")");
    } else if (save_requested()) {
        put(", holding a request to try saving");
    } else {
        put(", holding no saved settings (the firmware uses the defaults)");
    }
    return region.size() == 128U * 1024U && in_bank2 && writable && flash_locked();
}

// True if the sector holds `record` at its start and reads as erased from there to its end.
bool sector_is(std::span<const std::uint8_t> record) {
    const auto region = hal::settings_flash();
    if (region.size() < record.size() ||
        !std::equal(record.begin(), record.end(), region.begin())) {
        return false;
    }
    const auto rest = region.subspan(record.size());
    return std::all_of(rest.begin(), rest.end(), [](std::uint8_t byte) { return byte == 0xFFU; });
}

// Saves `cfg` the way main.cpp's SAVE does, and checks that the sector then holds exactly its
// record and that the record reads back as the same settings. `ms` is how long the save took.
bool save_and_read_back(const fc::Config& cfg, std::uint32_t& ms, std::uint32_t& crc) {
    std::array<std::uint8_t, fw::kSettingsRecordSize> record{};
    const std::size_t size = fw::encode_settings(cfg, record);
    const std::uint32_t start = hal::micros();
    const bool written = size > 0 && hal::settings_flash_write(std::span{record}.first(size));
    ms = (hal::micros() - start + 500U) / 1000U;
    fc::Config loaded;
    const auto region = hal::settings_flash();
    crc = record_crc(region);
    return written && sector_is(std::span{record}.first(size)) &&
           fw::decode_settings(region, loaded) && fw::same_settings(loaded, cfg);
}

// Every setting moved off its default, to one of its limits.
fc::Config every_setting_changed() {
    fc::Config cfg;
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        const auto info = fw::setting_info(i);
        if (info) {
            const float value =
                fw::setting_default(i) == info->lowest ? info->highest : info->lowest;
            (void)fw::set_setting(cfg, i, value);
        }
    }
    return cfg;
}

// Only when asked for. A save, a second save over the first, and a write too big to fit. Leaves
// the sector holding a record of the default settings, which the firmware reads as it would
// read none.
bool check_settings_save() {
    const fc::Config defaults;
    const fc::Config changed = every_setting_changed();
    const auto changed_count = settings_off_default(changed);

    // While the first save runs: does the millisecond count, an interrupt's work, keep time?
    const std::uint32_t before_ms = hal::millis();
    const std::uint32_t before_us = hal::micros();
    std::uint32_t first_ms = 0;
    std::uint32_t first_crc = 0;
    const bool first = save_and_read_back(changed, first_ms, first_crc);
    const std::uint32_t by_ticks = hal::millis() - before_ms;
    const std::uint32_t by_timer = (hal::micros() - before_us + 500U) / 1000U;

    std::uint32_t second_ms = 0;
    std::uint32_t second_crc = 0;
    const bool second = save_and_read_back(defaults, second_ms, second_crc);

    // A source that is certainly there to be read, though the write must refuse before reading
    // any of it: the program's own flash.
    const std::span<const std::uint8_t> too_big{
        reinterpret_cast<const std::uint8_t*>(FLASH_BANK1_BASE), (128U * 1024U) + 1U};
    const bool refused = !hal::settings_flash_write(too_big);
    fc::Config loaded;
    const auto region = hal::settings_flash();
    const bool kept = fw::decode_settings(region, loaded) && fw::same_settings(loaded, defaults) &&
                      record_crc(region) == second_crc;

    constexpr std::string_view kSaved = "saved, the sector holding it and nothing else, and read "
                                        "back as the same settings";
    constexpr std::string_view kNotSaved = "NOT saved and read back as the same settings";
    put("a record of ");
    put_u32(static_cast<std::uint32_t>(fw::settings_record_size()));
    put(" bytes with ");
    put_u32(changed_count);
    put(" of ");
    put_u32(static_cast<std::uint32_t>(fw::setting_count()));
    put(" settings changed: ");
    put(first ? kSaved : kNotSaved);
    put(" (");
    put_u32(first_ms);
    put(" ms). Over it, a record of the defaults: ");
    put(second ? kSaved : kNotSaved);
    put(" (");
    put_u32(second_ms);
    put(" ms, record CRC 0x");
    put_hex(second_crc, 8);
    put("). A write one byte bigger than the sector: ");
    put(refused ? "refused" : "NOT refused");
    put(kept ? ", the record kept" : ", the record NOT kept");
    put(". Through the first save the millisecond count read ");
    put_u32(by_ticks);
    put(" ms and the timer ");
    put_u32(by_timer);
    const bool kept_time = by_ticks + 2U >= by_timer && by_ticks <= by_timer + 2U;
    put(kept_time ? ": interrupts were served" : ": interrupts were NOT all served");
    const bool locked = flash_locked();
    put(locked ? ". Both banks and the option bytes locked afterwards"
               : ". A bank or the option bytes NOT locked afterwards");
    return first && second && refused && kept && kept_time && locked &&
           changed_count == fw::setting_count();
}

// Bank 2's keys and flags, as chip/stm32h7/system.cpp has them: for the check below only.
constexpr std::uint32_t kFlashKey1 = 0x45670123U;
constexpr std::uint32_t kFlashKey2 = 0xCDEF89ABU;
constexpr std::uint32_t kFlashClearAll =
    FLASH_CCR_CLR_EOP | FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR |
    FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_OPERR | FLASH_CCR_CLR_RDPERR | FLASH_CCR_CLR_RDSERR |
    FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_CRCEND | FLASH_CCR_CLR_CRCRDERR;
// What write_flash_word_unerased() returns if bank 2 wouldn't unlock: no status has every bit.
constexpr std::uint32_t kFlashStillLocked = 0xFFFFFFFFU;

bool flash_bank2_idle() {
    for (std::uint32_t i = 0; i < 400'000'000U; ++i) {
        if ((FLASH->SR2 & (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE)) == 0) {
            return true;
        }
    }
    return false;
}

// Writes the flash word at `address`, in bank 2, whether or not it is erased: what the driver
// takes care never to do. Returns bank 2's status afterwards.
std::uint32_t write_flash_word_unerased(std::uintptr_t address,
                                        const std::array<std::uint32_t, 8>& words) {
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0) {
        const hal::CriticalSection together;
        FLASH->KEYR2 = kFlashKey1;
        FLASH->KEYR2 = kFlashKey2;
    }
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0) {
        return kFlashStillLocked;
    }
    (void)flash_bank2_idle();
    FLASH->CCR2 = kFlashClearAll;
    FLASH->CR2 |= FLASH_CR_PG;
    auto* to = reinterpret_cast<volatile std::uint32_t*>(address);
    __ISB();
    __DSB();
    for (std::size_t i = 0; i < words.size(); ++i) {
        to[i] = words[i];
    }
    __ISB();
    __DSB();
    (void)flash_bank2_idle();
    const std::uint32_t status = FLASH->SR2;
    FLASH->CR2 &= ~FLASH_CR_PG;
    FLASH->CR2 |= FLASH_CR_LOCK;
    return status;
}

// What the chip says when one word of flash is read with bus faults ignored, the way the
// driver reads the sector: the CPU's fault status and fault address, and the flash's own flags
// and the address it blames.
struct FlashRead {
    std::uint32_t cfsr;
    std::uint32_t bfar;
    std::uint32_t sr2;
    std::uint32_t sr2_reads; // how many reads of the flash's status before it raised a flag
    std::uint32_t ecc_address;
};

[[gnu::noinline]] FlashRead read_flash_guarded(std::uintptr_t address) {
    const auto* from = reinterpret_cast<const volatile std::uint32_t*>(address);
    const std::uint32_t faultmask = __get_FAULTMASK();
    __set_FAULTMASK(1);
    const std::uint32_t ccr = SCB->CCR;
    SCB->CCR = ccr | SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    FLASH->CCR2 = FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
    (void)*from;
    __DSB();
    __ISB();
    FlashRead read{
        .cfsr = SCB->CFSR, .bfar = SCB->BFAR, .sr2 = 0, .sr2_reads = 0, .ecc_address = 0};
    // The CPU has its record as soon as the read is over. The flash raises its own flag a little
    // later, so its status is watched for a moment, not read once.
    constexpr std::uint32_t kPatience = 1000;
    do {
        read.sr2 = FLASH->SR2;
        ++read.sr2_reads;
    } while ((read.sr2 & (FLASH_SR_DBECCERR | FLASH_SR_SNECCERR)) == 0 &&
             read.sr2_reads < kPatience);
    read.ecc_address = FLASH->ECC_FA2;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    FLASH->CCR2 = FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
    SCB->CCR = ccr;
    __DSB();
    __ISB();
    __set_FAULTMASK(faultmask);
    return read;
}

// Only when asked for. Makes what a save cut short by a power cut can leave: flash words whose
// bits and error-correcting code don't match, here by writing each a second time without an
// erase. Reading one is a bus error. The check is that the firmware meets them without a
// fault, takes the sector as holding nothing, and that a save mends it.
bool check_settings_bad_word() {
    constexpr std::size_t kWords = 8;
    constexpr std::size_t kWordBytes = 32;
    const auto region = hal::settings_flash();
    if (region.size() != 128U * 1024U) {
        put("the sector wasn't readable to begin with");
        return false;
    }
    const auto first =
        reinterpret_cast<std::uintptr_t>(region.data()) + region.size() - (kWords * kWordBytes);

    // The sector's last flash words, far from the record: written once, then again with other
    // bits.
    std::uint32_t random = 0x2F6E2B1U;
    std::uint32_t write_status = 0;
    for (std::size_t word = 0; word < kWords; ++word) {
        for (int pass = 0; pass < 2; ++pass) {
            std::array<std::uint32_t, 8> bits{};
            for (std::uint32_t& value : bits) {
                value = next_random(random);
            }
            write_status |= write_flash_word_unerased(first + (word * kWordBytes), bits);
        }
    }

    // Each of them, read with the fault ignored.
    std::uint32_t refused = 0;
    std::uint32_t corrected = 0;
    FlashRead seen{};
    for (std::size_t word = 0; word < kWords; ++word) {
        const FlashRead read = read_flash_guarded(first + (word * kWordBytes));
        if ((read.cfsr & SCB_CFSR_BUSFAULTSR_Msk) != 0 || (read.sr2 & FLASH_SR_DBECCERR) != 0) {
            if (refused == 0) {
                seen = read;
            }
            ++refused;
        } else if ((read.sr2 & FLASH_SR_SNECCERR) != 0) {
            ++corrected;
        }
    }
    const bool as_nothing = hal::settings_flash().empty();

    std::uint32_t ms = 0;
    std::uint32_t crc = 0;
    const bool mended = save_and_read_back(fc::Config{}, ms, crc);

    put_u32(kWords);
    put(" flash words written a second time with no erase between (the flash's status after: 0x");
    put_hex(write_status, 8);
    put("). Read with the fault ignored: ");
    put_u32(refused);
    put(" refused, ");
    put_u32(corrected);
    put(" handed over with one bit corrected");
    if (refused != 0) {
        put(". The first refusal: CFSR 0x");
        put_hex(seen.cfsr, 8);
        put(", fault address 0x");
        put_hex(seen.bfar, 8);
        put(", the flash's status 0x");
        put_hex(seen.sr2, 8);
        put(" at read ");
        put_u32(seen.sr2_reads);
        put(" of it");
        // The flash counts in flash words from the start of the bank (RM0433, 4.9.23).
        put(", the flash word it blames at 0x");
        put_hex(FLASH_BANK2_BASE + ((seen.ecc_address & FLASH_ECC_FA_FAIL_ECC_ADDR) * 32U), 8);
    }
    put(as_nothing ? ". The sector then counted as holding nothing"
                   : ". The sector did NOT then count as holding nothing");
    put(mended ? ". A save mended it: every flash word readable, the defaults' record read back"
               : ". A save did NOT mend it");
    put(" (record CRC 0x");
    put_hex(crc, 8);
    put(")");
    const bool locked = flash_locked();
    put(locked ? ". Both banks and the option bytes locked afterwards"
               : ". A bank or the option bytes NOT locked afterwards");
    return refused != 0 && as_nothing && mended && locked;
}

// ---- The USB socket, as a serial port ---------------------------------------------------------

// The self-test is the device for a few seconds: it joins the bus as the firmware will, waits for
// the computer to find it and set it up, and then for a program to open its port. Whatever that
// program sends comes back with every bit turned over, so that it can tell the board's answer
// from an echo of its own. `scripts/run-selftest-dfu.sh --try-usb` is such a program; with none,
// only the finding and setting up are checked. Either way the board then leaves the bus, as the
// self-test must before it restarts into the loader, which is another USB device.

hal::UsbSerial g_usb;

// How long the computer has to find the device and set it up, and then a program to open the
// port. Linux takes about half a second over the first, and a script about as long again over
// the second.
constexpr std::uint32_t kUsbFoundWithinMs = 3000;
constexpr std::uint32_t kUsbOpenedWithinMs = 2000;
// An open port with nothing arriving and nothing left to send back is done with after this
// long, and whatever happens the check ends after the last.
constexpr std::uint32_t kUsbQuietMs = 2000;
constexpr std::uint32_t kUsbLongestMs = 30'000;

bool check_usb() {
    const std::uint32_t start = hal::millis();
    put("as ");
    put_hex(board::kSettingsPort.vendor, 4);
    put(":");
    put_hex(board::kSettingsPort.product, 4);
    // The check of the transceiver's supply: only when it is off here has the driver shown
    // that it switches it on itself. It has been off in every run on the board, the ones
    // started from the chip's loader included, though the loader had just used USB.
    const bool supply_checked_before = (PWR->CR3 & PWR_CR3_USB33DEN) != 0;
    if (!g_usb.init(board::kSettingsPort)) {
        // Which of them, from what each was waited on for: the supply's "ready" (bit 26), the
        // oscillator's (bit 13), the core's "idle" and "being reset" (bits 31 and 0), and
        // whether the core is a device (bit 0 clear).
        put(", the chip's USB supply, clock or core didn't start (PWR_CR3 0x");
        put_hex(PWR->CR3, 8);
        put(", RCC_CR 0x");
        put_hex(RCC->CR, 8);
        put(", GRSTCTL 0x");
        put_hex(USB2_OTG_FS->GRSTCTL, 8);
        put(", GINTSTS 0x");
        put_hex(USB2_OTG_FS->GINTSTS, 8);
        put(")");
        return false;
    }
    // Which version of Synopsys's core the chip has, which the driver goes by in one place, and
    // how much memory it has for its queues, in 32-bit words.
    put(", core ");
    put_hex(USB2_OTG_FS->GSNPSID, 8);
    put(" with ");
    put_u32(USB2_OTG_FS->GHWCFG3 >> 16U);
    put(" words of queue");
    put(supply_checked_before ? "; its supply's check was on already, from the loader"
                              : "; its supply's check was off until now");

    hal::UsbSerialStatus status = g_usb.status();
    while (!status.configured && hal::millis() - start < kUsbFoundWithinMs) {
        status = g_usb.status();
    }
    const std::uint32_t found_ms = hal::millis() - start;
    const auto put_counts = [&status] {
        put_u32(status.resets);
        put(status.resets == 1 ? " bus reset, " : " bus resets, ");
        put_u32(status.requests);
        put(" requests, ");
        put_u32(status.refused);
        put(" of them refused");
    };
    if (!status.configured) {
        put(status.gave_up ? ", THE DRIVER GAVE UP on an interrupt that came too often to be real; "
                           : ", ");
        put("no computer set it up within ");
        put_u32(kUsbFoundWithinMs);
        put(" ms (address ");
        put_u32(status.address);
        put(", ");
        put_counts();
        put(")");
        g_usb.disconnect();
        hal::delay_ms(50);
        return false;
    }
    put(", found and set up by the computer in ");
    put_u32(found_ms);
    put(" ms (address ");
    put_u32(status.address);
    put(", ");
    put_counts();
    put(")");

    // Is the 48 MHz oscillator following the computer's clock? The computer marks each
    // millisecond on the bus, and the CRS counts the oscillator between two marks: 48 000 if it
    // is exact. The CRS nudges the oscillator's trim a step (about 0.14 %) when a count is more
    // than 34 out, flags a warning at 102 out (0.21 %), and an error when a mark comes far off
    // or not at all. USB allows 0.25 %, which is 120. So: forget what it has seen so far, watch
    // 50 marks, and ask for marks, no warning and no error.
    const auto trim = [] { return (CRS->CR & CRS_CR_TRIM) >> CRS_CR_TRIM_Pos; };
    const std::uint32_t trim_before = trim();
    CRS->ICR = CRS_ICR_SYNCOKC | CRS_ICR_SYNCWARNC | CRS_ICR_ERRC | CRS_ICR_ESYNCC;
    std::uint32_t furthest = 0;
    for (int i = 0; i < 50; ++i) {
        hal::delay_ms(1);
        furthest = std::max(furthest, CRS->ISR >> CRS_ISR_FECAP_Pos);
    }
    const std::uint32_t crs = CRS->ISR;
    const bool in_step =
        (crs & CRS_ISR_SYNCOKF) != 0 && (crs & (CRS_ISR_SYNCWARNF | CRS_ISR_ERRF)) == 0;
    put(in_step ? ". Its 48 MHz clock is following the computer's: "
                : ". ITS 48 MHZ CLOCK IS NOT FOLLOWING THE COMPUTER'S: ");
    if ((crs & CRS_ISR_SYNCMISS) != 0) {
        put("no millisecond marks reach the CRS");
    } else {
        put("over 50 ms, never more than ");
        put_u32(furthest);
        put(" in 48000 out (");
        put_u32(crs >> CRS_ISR_FECAP_Pos);
        put((crs & CRS_ISR_FEDIR) != 0 ? " slow" : " fast");
        put(" at the end), trim ");
        put_u32(trim_before);
        if (trim() != trim_before) {
            put(" then ");
            put_u32(trim());
        }
    }
    put(" (flags 0x");
    put_hex(crs & 0xFFFFU, 4);
    put(")");

    // A program opening the port raises DTR, on Linux and macOS; on any system, bytes arriving
    // mean one has.
    const std::uint32_t set_up = hal::millis();
    bool opened = false;
    std::uint32_t last_busy = set_up;
    std::uint32_t sent_back = 0;
    std::array<std::uint8_t, 64> chunk{};
    std::size_t size = 0;
    std::size_t written = 0;
    for (;;) {
        const std::uint32_t now = hal::millis();
        status = g_usb.status();
        if (!opened) {
            if (status.dtr || status.received > 0) {
                opened = true;
                last_busy = now;
            } else if (now - set_up > kUsbOpenedWithinMs) {
                break;
            }
        } else {
            const bool all_back = written == size && status.sent == sent_back;
            if ((!status.dtr && all_back) || now - last_busy > kUsbQuietMs) {
                break;
            }
        }
        if (now - start > kUsbLongestMs || !status.configured) {
            break;
        }

        // Take up to a packet's worth, turn every bit over, and send it back as there is room.
        if (written == size) {
            size = 0;
            written = 0;
            std::uint8_t byte = 0;
            while (size < chunk.size() && g_usb.read(byte)) {
                chunk[size++] = static_cast<std::uint8_t>(~byte);
            }
        }
        if (written < size) {
            const std::size_t count = std::min(size - written, g_usb.room());
            const std::size_t took = g_usb.write(std::span{chunk}.subspan(written, count));
            written += took;
            sent_back += static_cast<std::uint32_t>(took);
            last_busy = now;
        }
    }
    status = g_usb.status();
    const bool still_there = status.configured;

    // Off the bus, and long enough for the computer to notice.
    g_usb.disconnect();
    hal::delay_ms(50);

    if (!opened) {
        put(". No program opened the port within ");
        put_u32(kUsbOpenedWithinMs);
        put(" ms, so no bytes were tried: scripts/run-selftest-dfu.sh --try-usb sends some");
        return in_step && !status.gave_up;
    }
    put(". A program opened the port: ");
    put_u32(status.received);
    put(" bytes received, ");
    put_u32(sent_back);
    put(" sent back with every bit turned over, ");
    put_u32(status.sent);
    put(" of those taken by the computer");
    put(status.dtr ? "; it left the port open" : "; it closed the port");
    put(" (speed set: ");
    put_u32(status.baud);
    put(" baud)");
    if (!still_there) {
        put("; THE COMPUTER LET GO OF THE DEVICE before the end");
    }
    if (status.gave_up) {
        put("; THE DRIVER GAVE UP on an interrupt that came too often to be real");
    }
    // Whether the bytes were the right ones is the program's to say: it knows what it sent.
    return still_there && in_step && !status.gave_up && status.received == sent_back &&
           status.sent == sent_back;
}

// ---- The fault handler: a check that spans a restart ------------------------------------------

// The run's counts, kept across the restart the fault check makes: in .noinit, like the fault
// handler's own record, so the start-up code leaves them alone. Volatile, so that each is
// written as one whole word, which is in RAM at once (the linker script's note on .noinit).
struct Resume {
    volatile std::uint32_t marker;
    volatile std::uint32_t passed;
    volatile std::uint32_t failed;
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
    g_resume.passed = passed;
    g_resume.failed = failed;
    g_resume.marker = kResumeMarker;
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
    Check{.name = "chip", .run = check_chip},
    Check{.name = "caches", .run = check_caches},
    Check{.name = "USB loader", .run = check_loader},
    Check{.name = "clock", .run = check_clock},
    Check{.name = "IMU 1", .run = check_imu},
    Check{.name = "IMU 1 interrupt", .run = check_imu_interrupt},
    Check{.name = "IMU 2", .run = check_imu2},
    Check{.name = "serial port", .run = check_serial_port},
    Check{.name = "battery", .run = check_battery},
    Check{.name = "motors stop now", .run = check_motors_stop_now},
    Check{.name = "DShot on the pins", .run = check_dshot_pins},
    Check{.name = "DShot command on the pins", .run = check_dshot_command},
    Check{.name = "DShot beacon on the pins", .run = check_dshot_beacon},
    Check{.name = "DShot600", .run = check_dshot600},
    Check{.name = "DShot600, paced", .run = check_dshot600_paced},
    Check{.name = "DShot300", .run = check_dshot300},
    Check{.name = "DShot, a frame that never ends", .run = check_dshot_restart},
    Check{.name = "PWM", .run = check_pwm},
    Check{.name = "SD card", .run = check_sd_card},
    Check{.name = "SD card, started again", .run = check_sd_card_again},
    Check{.name = "SD card, its buffers", .run = check_sd_card_buffers},
    Check{.name = "settings flash", .run = check_settings_flash},
    Check{.name = "USB", .run = check_usb},
};

// The checks that erase and write the settings' sector: only when it holds the request.
constexpr std::array kSaveChecks{
    Check{.name = "settings save", .run = check_settings_save},
    Check{.name = "settings, a bad flash word", .run = check_settings_bad_word},
};

// Every check, then the fault check, whose fault restarts the board: finish() writes the rest.
[[noreturn]] void run_all() {
    put("Self-test, ");
    put(board::kName);
    put(", firmware ");
    put(fc::version());
    put("\n");
    const bool save_asked_for = save_requested(); // before anything can erase the request
    std::uint32_t passed = 0;
    std::uint32_t failed = 0;
    const auto run = [&passed, &failed](const Check& check) {
        put(check.name);
        put(": ");
        const bool ok = check.run();
        put(ok ? "  [PASS]\n" : "  [FAIL]\n");
        passed += ok ? 1U : 0U;
        failed += ok ? 0U : 1U;
    };
    for (const Check& check : kChecks) {
        run(check);
    }
    if (save_asked_for) {
        for (const Check& check : kSaveChecks) {
            run(check);
        }
    } else {
        put("settings save: not tried. It erases the sector, so it runs only when asked: "
            "scripts/run-selftest-dfu.sh --try-saving\n");
    }
    start_fault_check(passed, failed);
}

// After the fault check's restart: its line, then the totals.
void finish(const std::optional<fw::FaultReport>& report, std::uint32_t passed,
            std::uint32_t failed) {
    put("fault handler: ");
    const bool ok = check_fault_record(report);
    put(ok ? "  [PASS]\n" : "  [FAIL]\n");
    passed += ok ? 1U : 0U;
    failed += ok ? 0U : 1U;

    put_u32(passed);
    put(" passed, ");
    put_u32(failed);
    put(" failed.\n");
}

} // namespace

int main() {
    board::init();
    hal::time_init();
    hal::gpio_output(board::kLed, board::kLedOnHigh); // lit while the self-test runs

    const std::optional<fw::FaultReport> report = hal::take_fault_report();
    if (g_resume.marker == kResumeMarker) {
        // Back from the fault check's restart.
        g_resume.marker = 0;
        finish(report, g_resume.passed, g_resume.failed);
    } else if (report) {
        // Back from a crash of the self-test itself: the report so far ends where it happened.
        put("\nThe self-test crashed here: PC 0x");
        put_hex(report->pc, 8);
        put(", LR 0x");
        put_hex(report->lr, 8);
        put(", CFSR 0x");
        put_hex(report->cfsr, 8);
        put("\n");
    } else {
        board::report_clear();
        run_all(); // doesn't come back: its last check restarts the board
    }

    // The report is complete: back to the loader, for the computer to read it.
    board::restart_into_loader();
}
