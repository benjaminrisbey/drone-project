#include "devices/mpu6000.hpp"

#include "hal/time.hpp"

#include <array>

namespace devices {

namespace {

constexpr std::uint8_t kSmplrtDiv = 0x19;
constexpr std::uint8_t kConfig = 0x1A;
constexpr std::uint8_t kGyroConfig = 0x1B;
constexpr std::uint8_t kAccelConfig = 0x1C;
constexpr std::uint8_t kIntPinCfg = 0x37;
constexpr std::uint8_t kIntEnable = 0x38;
constexpr std::uint8_t kAccelXoutH = 0x3B; // accel X/Y/Z, temperature, gyro X/Y/Z
constexpr std::uint8_t kSignalPathReset = 0x68;
constexpr std::uint8_t kUserCtrl = 0x6A;
constexpr std::uint8_t kPwrMgmt1 = 0x6B;
constexpr std::uint8_t kPwrMgmt2 = 0x6C;
constexpr std::uint8_t kWhoAmIReg = 0x75;

constexpr std::uint32_t kSetupHz = 1'000'000;
constexpr std::uint32_t kReadHz = 20'000'000;

} // namespace

bool Mpu6000::init() {
    spi_.set_max_hz(kSetupHz);
    (void)spi_.write_reg(kPwrMgmt1, 0x80); // reset
    hal::delay_ms(100);
    (void)spi_.write_reg(kSignalPathReset, 0x07); // reset the gyro, accel and temperature paths
    hal::delay_ms(100);

    who_am_i_ = spi_.read_reg(kWhoAmIReg);
    if (who_am_i_ != kWhoAmI) {
        return false;
    }

    // The reset leaves the chip asleep. Wake it, clocked from the X gyro's oscillator, which is
    // steadier than its internal one.
    (void)spi_.write_reg(kPwrMgmt1, 0x01);
    hal::delay_ms(15);
    // SPI only: turn the I2C interface off so the chip can't mistake SPI traffic for I2C.
    (void)spi_.write_reg(kUserCtrl, 0x10);
    (void)spi_.write_reg(kPwrMgmt2, 0x00); // every axis on
    // Digital low-pass setting 1 (188 Hz) makes the gyro sample at 1 kHz; divider 0 keeps 1 kHz.
    (void)spi_.write_reg(kConfig, 0x01);
    (void)spi_.write_reg(kSmplrtDiv, 0x00);
    // The ranges the header says the counts are in: bits 4:3 of each register.
    constexpr unsigned kRangeShift = 3;
    constexpr auto kGyroBits = static_cast<std::uint8_t>(kGyroRange.select << kRangeShift);
    constexpr auto kAccelBits = static_cast<std::uint8_t>(kAccelRange.select << kRangeShift);
    (void)spi_.write_reg(kGyroConfig, kGyroBits);
    (void)spi_.write_reg(kAccelConfig, kAccelBits);
    // INT: active high, push-pull, a 50 us pulse, cleared by any read.
    (void)spi_.write_reg(kIntPinCfg, 0x10);
    (void)spi_.write_reg(kIntEnable, 0x01); // data ready
    hal::delay_ms(15);

    const bool ok =
        spi_.read_reg(kGyroConfig) == kGyroBits && spi_.read_reg(kAccelConfig) == kAccelBits;
    spi_.set_max_hz(kReadHz);
    return ok;
}

bool Mpu6000::read(fw::ImuRaw& raw) {
    // 14 bytes: accel X, Y, Z, temperature, gyro X, Y, Z; each 16 bits, high byte first.
    std::array<std::uint8_t, 14> b{};
    // As the ICM-42688's: bytes that are all alike are a loose data line, not a reading.
    if (!spi_.read_regs(kAccelXoutH, b) || !fw::imu_bytes_plausible(b)) {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        raw.accel[i] = fw::be_i16(b[2 * i], b[(2 * i) + 1]);
        raw.gyro[i] = fw::be_i16(b[8 + (2 * i)], b[9 + (2 * i)]);
    }
    return true;
}

} // namespace devices
