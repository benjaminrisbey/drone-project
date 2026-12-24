// The TBS Lucid H7 flight controller (STM32H743): what is wired to which pin.
//
// The pins are from Betaflight's and ArduPilot's files for this board, checked against each
// other and against the chip's datasheet. Most have since been checked on the board itself: the
// wiki's Lucid page (docs/firmware/5-lucid-h7.md) says where each came from, how it was checked,
// and what is still to check. Checked: the LEDs and the clocks, by the blink program
// (blink.cpp); both IMUs with the first one's data-ready pin, the four motor pins, the
// settings' flash sector, the battery's voltage and the card, by the self-test (selftest.cpp);
// and under the flight firmware, the receiver on USART6, USB, and each motor in its place.
// NOT CHECKED YET: the second IMU's data-ready pin, that the 9 V supply's pin high is "on", the
// beeper's pin, the VTX's port, and the current sensor's scale.
//
//   LEDs                       PE3 (blue), PE4 (green): lit when the pin is LOW
//   Beeper                     PA15: sounds when the pin is high
//   9 V supply for the VTX     PC13: on when the pin is high (our Walksnail VTX runs from it)
//   Receiver (RP3), USART6     PC6 TX, PC7 RX: both firmwares' default port, and where ours is
//   VTX (MSP DisplayPort)      USART3: PD8 TX, PD9 RX
//   IMU 1 (ICM-42688-P), SPI1  PA5 SCK, PA6 MISO, PD7 MOSI, PC15 CS, PB2 data ready
//   IMU 2 (ICM-42688-P), SPI4  PE12 SCK, PE13 MISO, PE14 MOSI, PE11 CS, PE15 data ready
//   Motors 1-2, TIM3 CH3-4     PB0, PB1
//   Motors 3-4, TIM5 CH1-2     PA0, PA1
//   Battery voltage, current   PC0 (1/11 of the battery), PC1 (25 mV per amp)
//   USB                        PA11, PA12
//   Other chips' selects       PB12 (the analogue OSD), PD4, PE2: pulled high so they stay quiet
#pragma once

#include "devices/icm42688.hpp"
#include "hal/adc.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/sd_card.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"
#include "hal/usb_serial.hpp"

#include <fw/imu_convert.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace board {

inline constexpr std::string_view kName = "TBS-LUCID-H7";

inline constexpr hal::Pin kLed{hal::Port::E, 3};
inline constexpr hal::Pin kLedGreen{hal::Port::E, 4};
inline constexpr bool kLedOnHigh = false;

inline constexpr hal::Pin kBeeper{hal::Port::A, 15};
inline constexpr hal::Pin kVtxPower{hal::Port::C, 13};

// Chip-selects of chips we don't use, on buses we might: pulled high at start-up, not driven
// (board.cpp says why).
inline constexpr std::array<hal::Pin, 3> kUnusedChipSelects{
    hal::Pin{hal::Port::B, 12}, hal::Pin{hal::Port::D, 4}, hal::Pin{hal::Port::E, 2}};

// The settings link's port: the board's USB socket, which goes straight to the chip. To the
// computer it is a serial port, with these to tell it by: the maker and the product by number
// and by name.
//
// The numbers are a TEST pair, not ours. A maker's number is bought from the USB body; 0x1209
// belongs to pid.codes, which hands out product numbers under it to open-source projects, and
// keeps 0x0001 to 0x0010 for anyone's testing at home. Its terms: the pair "MUST NOT be used on
// any device that will be redistributed, sold, or manufactured", and it isn't unique, so another
// tinkerer's board may answer to the same pair. Before this firmware is given to anyone else it
// needs a product number of its own (pid.codes/howto: free, for a public repository with an
// open-source licence). The same pair is in scripts/udev/70-drone-project.rules and
// scripts/run-selftest-dfu.sh.
using SettingsPort = hal::UsbSerial;
inline constexpr hal::UsbSerialConfig kSettingsPort{
    .vendor = 0x1209, .product = 0x0001, .maker = "drone-project", .name = kName};

inline constexpr hal::UartConfig kReceiverUart{.index = 6,
                                               .baud = 420'000,
                                               .tx = {hal::Port::C, 6},
                                               .rx = {hal::Port::C, 7},
                                               .af = 7,
                                               .priority = 3};

inline constexpr hal::UartConfig kVtxUart{
    .index = 3, .baud = 115'200, .tx = {hal::Port::D, 8}, .rx = {hal::Port::D, 9}, .af = 7};

// The microSD slot, on SDMMC1 with all four data lines (Betaflight's SDIO_..._PIN and
// SDIO_USE_4BIT; ArduPilot's hwdef agrees). AF12 on every pin (DS12110, table 9).
inline constexpr hal::SdCardConfig kSdCard{
    .clock = {hal::Port::C, 12},
    .command = {hal::Port::D, 2},
    .data = {{{hal::Port::C, 8}, {hal::Port::C, 9}, {hal::Port::C, 10}, {hal::Port::C, 11}}},
    .af = 12};

inline constexpr hal::SpiConfig kImuSpi{.index = 1,
                                        .sck = {hal::Port::A, 5},
                                        .miso = {hal::Port::A, 6},
                                        .mosi = {hal::Port::D, 7},
                                        .af = 5};
inline constexpr hal::Pin kImuCs{hal::Port::C, 15};
inline constexpr hal::Pin kImuInt{hal::Port::B, 2};
// Lucids were built with either of two IMU chips. Ours has two ICM-42688-Ps: both answer with
// that chip's identity, 0x47 (the self-test's IMU lines).
using ImuDriver = devices::Icm42688;
static_assert(
    ImuDriver::kHasRunOnAChip,
    "this IMU driver has never run on its chip: bench-test it before a board flies on it");

// The second IMU, unused for now. Its chip-select must still be held high.
inline constexpr hal::SpiConfig kImu2Spi{.index = 4,
                                         .sck = {hal::Port::E, 12},
                                         .miso = {hal::Port::E, 13},
                                         .mosi = {hal::Port::E, 14},
                                         .af = 5};
inline constexpr hal::Pin kImu2Cs{hal::Port::E, 11};
inline constexpr hal::Pin kImu2Int{hal::Port::E, 15};

// How each IMU sits in the drone, as the board is mounted in ours: turn the board in the frame
// and these change. Measured on 16 December 2026 from gravity, with the drone level, then
// nose down, then right side down (docs/firmware/5-lucid-h7.md, "Which way round the IMUs sit").
// An accelerometer at rest reads +1 g along whichever of its axes points up.
//
//   IMU 1: its Y points forward, its X left and its Z down.
//   IMU 2: its X points back, its Y left and its Z down: IMU 1 a quarter-turn round.
//
// The gyro's axes are the accelerometer's (the chip's data sheet), so the same map serves both.
// Watched on the board on 17 December 2026, tilting the drone by hand: the gyro agrees with the
// accelerometer in sign and in size (docs/firmware/5-lucid-h7.md, "The gyro, by hand").
inline constexpr fw::AxisMap kImuAxes{.from = {fw::Axis::Y, fw::Axis::X, fw::Axis::Z},
                                      .sign = {1, -1, 1}};
inline constexpr fw::AxisMap kImu2Axes{.from = {fw::Axis::X, fw::Axis::Y, fw::Axis::Z},
                                       .sign = {-1, -1, 1}};
static_assert(fw::is_rotation(kImuAxes) && fw::is_rotation(kImu2Axes));

// Motors 1 and 2 are TIM3's channels 3 and 4; motors 3 and 4 are TIM5's channels 1 and 2. Both
// are alternate function 2.
inline constexpr std::array<hal::Pin, 4> kMotorPins{
    hal::Pin{hal::Port::B, 0}, hal::Pin{hal::Port::B, 1}, hal::Pin{hal::Port::A, 0},
    hal::Pin{hal::Port::A, 1}};
inline constexpr std::uint8_t kMotorPinsAf = 2;
inline constexpr hal::MotorProtocol kMotorProtocol = hal::MotorProtocol::Dshot600;

// The battery, through the chip's converter (hal/adc.hpp), each pin with the number the chip
// gives it as an input of ADC3. The scales are the board's defaults. The voltage's agrees with a
// multimeter at 2.56 V and at a 6S pack's 23.9 V; the current's hasn't been measured.
inline constexpr hal::Pin kBatteryVoltage{hal::Port::C, 0};
inline constexpr hal::AdcInput kBatteryVoltageInput{.channel = 10};
inline constexpr float kBatteryVoltageScale = 11.0F; // battery volts per volt at the pin
inline constexpr hal::Pin kBatteryCurrent{hal::Port::C, 1};
inline constexpr hal::AdcInput kBatteryCurrentInput{.channel = 11};
inline constexpr float kBatteryAmpsPerVolt = 40.0F;
// The cells of the pack this quad flies on, for what the radio is told is left of it
// (fw::BatteryGauge). 0 has the firmware count them from the voltage, as Betaflight does, which
// takes a part-used 6-cell pack for a nearly full 5-cell one.
inline constexpr std::uint8_t kBatteryCells = 6;

// The CPU's clock once init() has done all it set out to.
inline constexpr std::uint32_t kCpuHz = 400'000'000;

// Puts the pins that can't be left floating at their resting levels (beeper off, every
// chip-select high, the VTX's 9 V supply on), then runs the chip at 400 MHz from the PLL, fed by
// the board's 8 MHz crystal (or the internal 64 MHz oscillator if the crystal doesn't start).
// Called first thing in main().
void init() noexcept;

// True if the PLL runs from the crystal rather than the internal oscillator.
[[nodiscard]] bool clock_from_hse() noexcept;

// True if init() did all it set out to: the CPU at kCpuHz, from the crystal. The firmware asks as
// it starts, and won't arm otherwise (fw::StartUpPart::Clock). If the regulator or the PLL didn't
// come up the chip is still on its internal oscillator's 64 MHz, where a control step takes
// longer than the time between two.
[[nodiscard]] bool clock_as_designed() noexcept;

// The chip's built-in USB loader, the program in ROM that the BOOT button starts: its first two
// words, which like any program's are where its stack starts and where its code does.
struct Loader {
    std::uint32_t stack;
    std::uint32_t entry;

    // Whether these look like a program's: a stack in the chip's RAM, and code in its ROM (at an
    // odd address, as all Thumb code is called).
    [[nodiscard]] constexpr bool plausible() const noexcept {
        const bool stack_in_dtcm = stack > 0x2000'0000U && stack <= 0x2002'0000U;
        const bool stack_in_axi_sram = stack > 0x2400'0000U && stack <= 0x2408'0000U;
        const bool entry_in_rom = entry >= 0x1FF0'0000U && entry < 0x1FF2'0000U;
        return (stack_in_dtcm || stack_in_axi_sram) && entry_in_rom && (entry & 1U) != 0;
    }
};
[[nodiscard]] Loader loader() noexcept;

// Restarts the chip into that loader, without the button: the board shows up as a DFU device,
// ready to be sent a new program or to have its report read (report.hpp). Nothing but the
// report's page of RAM is kept. If the loader isn't where it should be (not plausible()), the
// board restarts into this program again instead.
[[noreturn]] void restart_into_loader() noexcept;

// The loader is on the socket the settings link uses, so the firmware does that when the
// settings link asks it to (LOADER): the next program needs no button.
inline constexpr bool kHasLoader = true;

} // namespace board
