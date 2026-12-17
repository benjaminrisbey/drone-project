// The Nucleo-F411RE on the breadboard: what is wired to which pin
// (docs/firmware/4-the-nucleo.md, "Wiring"), and how the board starts its clocks.
//
//   Green LED (LD2)            PA5
//   Settings link, USART2      PA2 TX, PA3 RX: the ST-Link's USB serial port, 115 200 baud
//   Receiver (RP3), USART1     PA9 TX (D8) to the receiver's RX, PA10 RX (D2) from its TX
//   IMU (ICM-42688), SPI2      PB13 SCK, PB14 MISO, PB15 MOSI, PB12 CS (all on CN10)
//   IMU data ready (INT1)      PC7 (D9)
//   Motors 1-4, TIM3 CH1-4     PA6 (D12), PA7 (D11), PB0 (A3), PB1 (CN10)
//
// Only connect a motor signal and GND from the ESC: its cable carries battery voltage too.
#pragma once

#include "devices/icm42688.hpp"
#include "hal/gpio.hpp"
#include "hal/motors.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"

#include <fw/imu_convert.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace board {

inline constexpr std::string_view kName = "NUCLEO-F411RE";

inline constexpr hal::Pin kLed{hal::Port::A, 5};
inline constexpr bool kLedOnHigh = true;

// The settings link's port: USART2, which the ST-Link half of the board carries to the computer
// as a USB serial port.
using SettingsPort = hal::Uart;
inline constexpr hal::UartConfig kSettingsPort{
    .index = 2, .baud = 115'200, .tx = {hal::Port::A, 2}, .rx = {hal::Port::A, 3}, .af = 7};

// At 420 000 baud a byte arrives every 24 us, so this port's interrupt is the more urgent one.
inline constexpr hal::UartConfig kReceiverUart{.index = 1,
                                               .baud = 420'000,
                                               .tx = {hal::Port::A, 9},
                                               .rx = {hal::Port::A, 10},
                                               .af = 7,
                                               .priority = 3};

inline constexpr hal::SpiConfig kImuSpi{.index = 2,
                                        .sck = {hal::Port::B, 13},
                                        .miso = {hal::Port::B, 14},
                                        .mosi = {hal::Port::B, 15},
                                        .af = 5};
inline constexpr hal::Pin kImuCs{hal::Port::B, 12};
inline constexpr hal::Pin kImuInt{hal::Port::C, 7};
using ImuDriver = devices::Icm42688;

// How the IMU module sits on the breadboard. Check it when the module is first wired up
// (docs/firmware/4-the-nucleo.md, "Wiring"): flat on the desk the accelerometer must read
// (0, 0, -1) g, and rolling right must give a positive roll rate.
inline constexpr fw::AxisMap kImuAxes = fw::kChipFlatXForward;
static_assert(fw::is_rotation(kImuAxes));

// Motors 1 to 4 are TIM3's channels 1 to 4, on these pins (motors.cpp).
inline constexpr std::array<hal::Pin, 4> kMotorPins{
    hal::Pin{hal::Port::A, 6}, hal::Pin{hal::Port::A, 7}, hal::Pin{hal::Port::B, 0},
    hal::Pin{hal::Port::B, 1}};
inline constexpr std::uint8_t kMotorPinsAf = 2;
inline constexpr hal::MotorProtocol kMotorProtocol = hal::MotorProtocol::Dshot600;

// The Nucleo can't measure a battery.
inline constexpr bool kHasBattery = false;

// Runs the chip at 100 MHz from the PLL, fed by the 8 MHz clock the ST-Link gives the HSE pin
// (or the internal 16 MHz oscillator if that clock isn't there). Called first thing in main().
void init() noexcept;

// True if the PLL runs from the ST-Link's clock rather than the internal oscillator.
[[nodiscard]] bool clock_from_hse() noexcept;

// The settings link's LOADER asks for a restart into a loader that takes the next program down
// the settings link's own cable. The Nucleo has none: the ST-Link writes its programs, whatever
// the chip is doing. So LOADER is refused here, and this is never called.
inline constexpr bool kHasLoader = false;
inline void restart_into_loader() noexcept {}

} // namespace board
