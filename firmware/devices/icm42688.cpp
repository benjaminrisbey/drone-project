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
constexpr std::uint8_t kIntfConfig1 = 0x4D;
constexpr std::uint8_t kPwrMgmt0 = 0x4E;

// INTF_CONFIG1's top two bits switch the chip's "adaptive full-scale range" (AFSR), which the
// datasheet doesn't describe. It is on after reset. It moves the gyro between two internal ranges
// at about 100 deg/s, and at each move the gyro's output stops changing for a millisecond or two.
// ArduPilot found it caused crashes (its pull request 25332); it and Betaflight
// (accgyro_spi_icm426xx.c) both write 01 to turn it off.
constexpr std::uint8_t kAfsrMask = 0xC0;
constexpr std::uint8_t kAfsrOff = 0x40;

// The anti-alias filters, in banks 1 and 2, before the chip brings its samples down to the rate
// it gives them out at. From reset they are set higher, so more of the motors' noise gets
// through. Betaflight sets both to 258 Hz on this chip (accgyro_spi_icm426xx.c), with the
// datasheet's numbers for that (its table in 5.3): DELT 6, DELTSQR 36, BITSHIFT 10.
constexpr std::uint8_t kGyroConfigStatic3 = 0x0C;  // bank 1: GYRO_AAF_DELT
constexpr std::uint8_t kGyroConfigStatic4 = 0x0D;  // bank 1: GYRO_AAF_DELTSQR, low 8 bits
constexpr std::uint8_t kGyroConfigStatic5 = 0x0E;  // bank 1: GYRO_AAF_BITSHIFT, DELTSQR's top 4
constexpr std::uint8_t kAccelConfigStatic2 = 0x03; // bank 2: ACCEL_AAF_DELT, above ACCEL_AAF_DIS
constexpr std::uint8_t kAccelConfigStatic3 = 0x04; // bank 2: ACCEL_AAF_DELTSQR, low 8 bits
constexpr std::uint8_t kAccelConfigStatic4 = 0x05; // bank 2: ACCEL_AAF_BITSHIFT, DELTSQR's top 4
constexpr std::uint8_t kAafDelt = 6;
constexpr std::uint16_t kAafDeltSqr = 36;
constexpr std::uint8_t kAafBitshift = 10;
constexpr std::uint8_t kAafDeltSqrLow = kAafDeltSqr & 0xFFU;
constexpr std::uint8_t kAafShiftAndDeltSqrHigh =
    static_cast<std::uint8_t>((kAafBitshift << 4U) | (kAafDeltSqr >> 8U));

// What the anti-alias registers are to hold: bank, register, value.
struct BankedRegister {
    std::uint8_t bank{};
    std::uint8_t reg{};
    std::uint8_t value{};
};
constexpr std::array<BankedRegister, 6> kAntiAlias{{
    {1, kGyroConfigStatic3, kAafDelt},
    {1, kGyroConfigStatic4, kAafDeltSqrLow},
    {1, kGyroConfigStatic5, kAafShiftAndDeltSqrHigh},
    {2, kAccelConfigStatic2, static_cast<std::uint8_t>(kAafDelt << 1U)}, // and AAF_DIS 0: on
    {2, kAccelConfigStatic3, kAafDeltSqrLow},
    {2, kAccelConfigStatic4, kAafShiftAndDeltSqrHigh},
}};
constexpr std::uint8_t kGyroConfig0 = 0x4F;
constexpr std::uint8_t kAccelConfig0 = 0x50;
// Both of those: the range in bits 7:5, and the output rate in bits 3:0. 0011 is 8 kHz, what
// Betaflight reads this chip at (its odrLUT); from reset it is 0110, 1 kHz.
constexpr unsigned kRangeShift = 5;
constexpr std::uint8_t kRate8kHz = 0x03;
static_assert(Icm42688::kSampleHz == 8000, "kRate8kHz is the register's value for 8 kHz");
// The chip's last filter before its output, the gyro's in bits 3:0 and the accelerometer's in
// bits 7:4. 15 is "low latency": the samples as the anti-alias filter left them, with the least
// delay, which is what Betaflight asks for. From reset it is 1, a filter at a quarter of the
// output rate.
constexpr std::uint8_t kGyroAccelConfig0 = 0x52;
constexpr std::uint8_t kOutputFiltersLowLatency = 0xFF;
// INT_CONFIG1. Bit 4 (INT_ASYNC_RESET) must be cleared for INT1 to work as the datasheet
// describes. At 4 kHz and above the datasheet also wants bit 6 set, the pulse 8 us long, not
// 100, and bit 5, the pin not held off for 100 us after each: a sample is only 125 us.
constexpr std::uint8_t kIntConfig1 = 0x64;
constexpr std::uint8_t kIntPulse8UsNoHoldOff = 0x60;
constexpr std::uint8_t kIntSource0 = 0x65;
constexpr std::uint8_t kWhoAmIReg = 0x75;
constexpr std::uint8_t kBankSel = 0x76;

// The chip takes up to 24 MHz. The bus picks its nearest speed at or below this (6.25 MHz on the
// Lucid, whose traces could take more).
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
    // AFSR off, the register's other bits kept. While the sensors are still off, as Betaflight
    // does it.
    const std::uint8_t intf_config1 = spi_.read_reg(kIntfConfig1);
    (void)spi_.write_reg(kIntfConfig1,
                         static_cast<std::uint8_t>((intf_config1 & ~kAfsrMask) | kAfsrOff));

    // The anti-alias filters, also while the sensors are off, and read straight back, so that a
    // write that didn't arrive fails init(). Bank 0 again after, where everything else is.
    for (const BankedRegister& r : kAntiAlias) {
        (void)spi_.write_reg(kBankSel, r.bank);
        (void)spi_.write_reg(r.reg, r.value);
    }
    bool anti_alias_set = true;
    for (const BankedRegister& r : kAntiAlias) {
        (void)spi_.write_reg(kBankSel, r.bank);
        anti_alias_set = anti_alias_set && spi_.read_reg(r.reg) == r.value;
    }
    (void)spi_.write_reg(kBankSel, 0);

    // INT1: push-pull, active high, a short pulse per sample (not latched until read).
    (void)spi_.write_reg(kIntConfig, 0b011);
    (void)spi_.write_reg(kIntConfig1, kIntPulse8UsNoHoldOff);
    // "Data ready" drives INT1.
    (void)spi_.write_reg(kIntSource0, 0x08);
    // The ranges the header says the counts are in, and kSampleHz samples a second, with the
    // least delay.
    const auto gyro_config0 =
        static_cast<std::uint8_t>((kGyroRange.select << kRangeShift) | kRate8kHz);
    const auto accel_config0 =
        static_cast<std::uint8_t>((kAccelRange.select << kRangeShift) | kRate8kHz);
    (void)spi_.write_reg(kGyroConfig0, gyro_config0);
    (void)spi_.write_reg(kAccelConfig0, accel_config0);
    (void)spi_.write_reg(kGyroAccelConfig0, kOutputFiltersLowLatency);
    // Gyro and accelerometer on, low-noise mode. Then 200 us without register writes, and the gyro
    // takes 30 ms to give good data.
    (void)spi_.write_reg(kPwrMgmt0, 0x0F);
    hal::delay_ms(50);

    // Read settings back: a wiring fault often passes WHO_AM_I and fails here. Each was written
    // with a value unlike its reset value, so it shows the write arrived. The rate is among
    // them: the control loop takes a sample to be 1 / kSampleHz long, and a chip left at its
    // 1 kHz would be flown eight times too slowly. AFSR is checked too: left on, the gyro stalls
    // in flight.
    return anti_alias_set && spi_.read_reg(kIntSource0) == 0x08 &&
           spi_.read_reg(kIntConfig1) == kIntPulse8UsNoHoldOff &&
           spi_.read_reg(kGyroConfig0) == gyro_config0 &&
           spi_.read_reg(kAccelConfig0) == accel_config0 &&
           spi_.read_reg(kGyroAccelConfig0) == kOutputFiltersLowLatency &&
           spi_.read_reg(kPwrMgmt0) == 0x0F &&
           (spi_.read_reg(kIntfConfig1) & kAfsrMask) == kAfsrOff;
}

bool Icm42688::read(fw::ImuRaw& raw) {
    // 14 bytes: temperature, accel X, Y, Z, gyro X, Y, Z; each 16 bits, high byte first.
    std::array<std::uint8_t, 14> b{};
    // The bus timing out fails it, and so do bytes that are all alike: a data line that has come
    // loose reads as "lying still" otherwise (fw::imu_bytes_plausible).
    if (!spi_.read_regs(kTempData1, b) || !fw::imu_bytes_plausible(b)) {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        raw.accel[i] = fw::be_i16(b[2 + (2 * i)], b[3 + (2 * i)]);
        raw.gyro[i] = fw::be_i16(b[8 + (2 * i)], b[9 + (2 * i)]);
    }
    return true;
}

} // namespace devices
