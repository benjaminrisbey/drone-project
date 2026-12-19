// What didn't start, kept so that it can be told: each part of the board the firmware starts
// says whether that worked, and the settings link passes the answers on (STARTUP,
// docs/firmware/3-settings-link.md). Without this a part that failed to start shows only as what
// then doesn't work.
#pragma once

#include "fw/settings_store.hpp"

#include <cstdint>

namespace fw {

// The parts, numbered as STARTUP's bits are: a part's bit is 1 if it didn't start.
enum class StartUpPart : std::uint8_t {
    Motors = 0,       // the motor outputs: nothing reaches the ESC
    SettingsPort = 1, // the port the settings link is on
    ReceiverPort = 2, // the receiver's serial port
    Battery = 3,      // the battery's voltage can't be measured
    ImuBus = 4,       // the IMU's SPI bus
    Imu = 5,          // the IMU didn't answer as the chip it should be
    ImuInterrupt = 6, // the IMU's data-ready pin can't call the firmware
};
inline constexpr std::uint8_t kStartUpParts = 7;

class StartUp {
public:
    // Notes how a part's start went. Returns `ok`, so that it can go round the call that starts
    // the part.
    constexpr bool note(StartUpPart part, bool ok) noexcept {
        if (!ok) {
            failed_ = static_cast<std::uint16_t>(failed_ | bit(part));
        }
        return ok;
    }

    [[nodiscard]] constexpr bool failed(StartUpPart part) const noexcept {
        return (failed_ & bit(part)) != 0;
    }
    // Every part that failed, a bit each.
    [[nodiscard]] constexpr std::uint16_t failed() const noexcept {
        return failed_;
    }

    // True if the quad mustn't arm, whatever else is right: with no motor outputs it would
    // count itself armed and flying while nothing turned. The other parts stop it in their own
    // way: no receiver port is no radio link, and no IMU is a sensor fault.
    [[nodiscard]] constexpr bool blocks_arming() const noexcept {
        return failed(StartUpPart::Motors);
    }

    // What became of the settings kept in flash.
    SettingsLoad saved_settings{SettingsLoad::Nothing};

private:
    [[nodiscard]] static constexpr std::uint16_t bit(StartUpPart part) noexcept {
        return static_cast<std::uint16_t>(1U << static_cast<unsigned>(part));
    }

    std::uint16_t failed_{};
};

} // namespace fw
