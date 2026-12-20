// TDK InvenSense ICM-42688-P over SPI: the breadboard's IMU module, and both IMUs on our Lucid
// H7, where it has run (docs/firmware/5-lucid-h7.md, "Step 3"). Register numbers and bit layouts
// are from its datasheet (DS-000347), bank 0.
#pragma once

#include "devices/imu.hpp"
#include "hal/spi.hpp"

namespace devices {

class Icm42688 final : public Imu {
public:
    explicit Icm42688(hal::SpiDevice& spi) noexcept : spi_{spi} {}

    bool init() override;
    bool read(fw::ImuRaw& raw) override;
    [[nodiscard]] std::string_view name() const override {
        return "ICM-42688-P";
    }
    [[nodiscard]] std::uint8_t who_am_i() const override {
        return who_am_i_;
    }

    static constexpr std::uint8_t kWhoAmI = 0x47;
    // On our Lucid H7 and on the breadboard (docs/firmware/5-lucid-h7.md, "Step 3").
    static constexpr bool kHasRunOnAChip = true;
    // Samples a second, gyro and accelerometer both, as init() sets the chip up: Betaflight's
    // rate for it. The data-ready pin pulses once for each.
    static constexpr std::uint32_t kSampleHz = 8000;
    // The ranges init() sets (GYRO_CONFIG0 and ACCEL_CONFIG0, bits 7:5).
    static constexpr ImuRange kGyroRange{.select = 0b000, .counts_per_unit = 16.4F}; // +-2000 deg/s
    static constexpr ImuRange kAccelRange{.select = 0b000, .counts_per_unit = 2048.0F}; // +-16 g

private:
    hal::SpiDevice& spi_;
    std::uint8_t who_am_i_{};
};

} // namespace devices
