// TDK InvenSense MPU-6000 over SPI: the IMU on some Lucid H7s. NEVER RUN ON A CHIP: it was
// written for our Lucid, which turned out to have ICM-42688-Ps instead
// (docs/firmware/5-lucid-h7.md, "Step 3"). Register numbers are from its register map
// (RM-MPU-6000A).
//
// Its registers may only be written at 1 MHz or less; the sensor and interrupt registers can be
// read at up to 20 MHz, so the driver speeds the bus up once the chip is set up.
#pragma once

#include "devices/imu.hpp"
#include "hal/spi.hpp"

namespace devices {

class Mpu6000 final : public Imu {
public:
    explicit Mpu6000(hal::SpiDevice& spi) noexcept : spi_{spi} {}

    bool init() override;
    bool read(fw::ImuRaw& raw) override;
    [[nodiscard]] std::string_view name() const override {
        return "MPU-6000";
    }
    [[nodiscard]] std::uint8_t who_am_i() const override {
        return who_am_i_;
    }

    static constexpr std::uint8_t kWhoAmI = 0x68;
    // See the top of the file. To be changed by whoever first runs it on a Lucid that has the
    // chip, once the self-test's IMU lines pass there.
    static constexpr bool kHasRunOnAChip = false;
    // Samples a second, as init() sets the chip up.
    static constexpr std::uint32_t kSampleHz = 1000;
    // The ranges init() sets (GYRO_CONFIG and ACCEL_CONFIG, bits 4:3).
    static constexpr ImuRange kGyroRange{.select = 0b11, .counts_per_unit = 16.4F}; // +-2000 deg/s
    static constexpr ImuRange kAccelRange{.select = 0b11, .counts_per_unit = 2048.0F}; // +-16 g

private:
    hal::SpiDevice& spi_;
    std::uint8_t who_am_i_{};
};

} // namespace devices
