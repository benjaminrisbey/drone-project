// The Lucid H7's self-test: a second program for the board that checks the drivers against the
// chip itself, with nothing wired up.
//
//   cmake --build --preset firmware-lucid-debug --target selftest
//
// sends it to the board, runs it and prints its report. The board has no serial link to the
// computer yet, so the report goes the way the program came: the self-test writes it to a page of
// RAM (report.hpp), restarts the chip into its USB loader, and the computer reads the page out.
// The first time, the board must be in the loader already (hold BOOT while plugging in). After
// that it is whenever the self-test has run, which it does each time the board is powered: no
// button needed to send the next program.
//
// How it checks without anything connected:
//   - The two IMUs are on the board: each is asked who it is, then read for half a second, which
//     at rest should show 1 g and no rotation. The first one's data-ready pulses are counted.
//   - The receiver's serial port is put in half-duplex mode, which joins its receiver to its own
//     TX line inside the chip: it hears the bytes it sends itself.
//   - The last check makes a real fault on purpose. The fault handler restarts the board, and the
//     self-test picks up where it left off (its counts are kept in .noinit RAM, as the fault
//     handler's record is) and checks what the handler wrote down.
//   - The report itself is a check: it crosses two restarts in RAM, and its last line is written
//     just before the second.
//
// What reaches the motor pins: a steady low, from stop_now(). Even so: propellers off.

#include "board.hpp"
#include "hal/fault.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/spi.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"
#include "hal/uart.hpp"
#include "report.hpp"

#include <fc/version.hpp>
#include <fw/fault_report.hpp>
#include <fw/imu_convert.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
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
            accel_g[axis] +=
                static_cast<float>(raw.accel[axis]) / fw::kAccelCountsPerG16 / kSamples;
            gyro_dps[axis] +=
                static_cast<float>(raw.gyro[axis]) / fw::kGyroCountsPerDps2000 / kSamples;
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

// The first IMU's data-ready pin as an interrupt: it should pulse 1000 times a second.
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
    put_u32(edges);
    put(" data-ready pulses in 200 ms (200 at 1 kHz)");
    return edges >= 196 && edges <= 204;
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

// What the fault handler does first, hal::Motors::stop_now(), without a fault: afterwards no
// motor pin goes high. There are no motor outputs to stop yet (step 5), so this only shows that
// the pins end up held low.
bool check_motors_stop_now() {
    hal::Motors::stop_now();

    std::uint32_t seen = 0;
    const std::uint32_t start = hal::micros();
    while (hal::micros() - start < 10'000U) {
        for (std::size_t i = 0; i < board::kMotorPins.size(); ++i) {
            if (hal::gpio_read(board::kMotorPins[i])) {
                seen |= 1U << i;
            }
        }
    }

    put("motor pins high in the 10 ms after stop_now():");
    if (seen == 0) {
        put(" none");
    }
    for (std::uint32_t i = 0; i < 4; ++i) {
        if ((seen & (1U << i)) != 0) {
            put(" M");
            put_u32(i + 1U);
        }
    }
    return seen == 0;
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
    Check{.name = "USB loader", .run = check_loader},
    Check{.name = "clock", .run = check_clock},
    Check{.name = "IMU 1", .run = check_imu},
    Check{.name = "IMU 1 interrupt", .run = check_imu_interrupt},
    Check{.name = "IMU 2", .run = check_imu2},
    Check{.name = "serial port", .run = check_serial_port},
    Check{.name = "motors stop now", .run = check_motors_stop_now},
};

// Every check, then the fault check, whose fault restarts the board: finish() writes the rest.
[[noreturn]] void run_all() {
    put("Self-test, ");
    put(board::kName);
    put(", firmware ");
    put(fc::version());
    put("\n");
    std::uint32_t failed = 0;
    for (const Check& check : kChecks) {
        put(check.name);
        put(": ");
        const bool ok = check.run();
        put(ok ? "  [PASS]\n" : "  [FAIL]\n");
        failed += ok ? 0U : 1U;
    }
    start_fault_check(static_cast<std::uint32_t>(kChecks.size()) - failed, failed);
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
