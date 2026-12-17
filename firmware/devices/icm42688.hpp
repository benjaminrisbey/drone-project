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

private:
    hal::SpiDevice& spi_;
    std::uint8_t who_am_i_{};
};

} // namespace devices
