#include "devices/icm42688.hpp"

#include "hal/time.hpp"

#include <array>

namespace devices {

namespace {

// Bank 0 registers.
constexpr std::uint8_t kDeviceConfig = 0x11; // bit 0: soft reset
constexpr std::uint8_t kIntConfig = 0x14;
constexpr std::uint8_t kTempData1 = 0x1D; // temperature, then accel X/Y/Z, then gyro X/Y/Z
constexpr std::uint8_t kIntfConfig0 = 0x4C;
constexpr std::uint8_t kPwrMgmt0 = 0x4E;
constexpr std::uint8_t kGyroConfig0 = 0x4F;
constexpr std::uint8_t kAccelConfig0 = 0x50;
constexpr std::uint8_t kIntConfig1 = 0x64;
constexpr std::uint8_t kIntSource0 = 0x65;
constexpr std::uint8_t kWhoAmIReg = 0x75;
constexpr std::uint8_t kBankSel = 0x76;

// The chip takes up to 24 MHz. Jumper leads on a breadboard don't: the bus picks its nearest speed
// at or below this (6.25 MHz on the Nucleo, and on the Lucid, whose traces could take more).
constexpr std::uint32_t kSpiHz = 8'000'000;

} // namespace

bool Icm42688::init() {
    spi_.set_max_hz(kSpiHz);
    (void)spi_.write_reg(kBankSel, 0);
    (void)spi_.write_reg(kDeviceConfig, 0x01); // soft reset
    hal::delay_ms(2);                          // it needs 1 ms

    who_am_i_ = spi_.read_reg(kWhoAmIReg);
    if (who_am_i_ != kWhoAmI) {
        return false;
    }

    // SPI only: turn the chip's I2C interface off (bits 1:0 = 11), keeping the data big-endian
    // (bits 5:4, set after reset), so noise on the lines can't be taken for an I2C start.
    (void)spi_.write_reg(kIntfConfig0, 0x33);

    // INT1: push-pull, active high, a short pulse per sample (not latched until read).
    (void)spi_.write_reg(kIntConfig, 0b011);
    // INT_ASYNC_RESET (bit 4) must be cleared for INT1 to work as the datasheet describes.
    (void)spi_.write_reg(kIntConfig1, 0x00);
    // "Data ready" drives INT1.
    (void)spi_.write_reg(kIntSource0, 0x08);
    // Full scale in bits 7:5 (000 = +-2000 deg/s, +-16 g), output rate in bits 3:0 (0110 = 1 kHz).
    (void)spi_.write_reg(kGyroConfig0, 0x06);
    (void)spi_.write_reg(kAccelConfig0, 0x06);
    // Gyro and accelerometer on, low-noise mode. Then 200 us without register writes, and the gyro
    // takes 30 ms to give good data.
    (void)spi_.write_reg(kPwrMgmt0, 0x0F);
    hal::delay_ms(50);

    // Read two settings back: a wiring fault often passes WHO_AM_I and fails here. Both were
    // written with values unlike their reset values, so they show the writes arrived
    // (GYRO_CONFIG0 wouldn't: it holds 0x06 from reset).
    return spi_.read_reg(kIntSource0) == 0x08 && spi_.read_reg(kPwrMgmt0) == 0x0F;
}

bool Icm42688::read(fw::ImuRaw& raw) {
    // 14 bytes: temperature, accel X, Y, Z, gyro X, Y, Z; each 16 bits, high byte first.
    std::array<std::uint8_t, 14> b{};
    if (!spi_.read_regs(kTempData1, b)) {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        raw.accel[i] = fw::be_i16(b[2 + (2 * i)], b[3 + (2 * i)]);
        raw.gyro[i] = fw::be_i16(b[8 + (2 * i)], b[9 + (2 * i)]);
    }
    return true;
}

} // namespace devices
