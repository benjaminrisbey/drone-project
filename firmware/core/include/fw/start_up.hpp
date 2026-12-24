// What didn't start, kept so that it can be told: each part of the board the firmware starts
// says whether that worked, and the settings link passes the answers on (STARTUP,
// docs/firmware/3-settings-link.md). Without this a part that failed to start shows only as what
// then doesn't work.
//
// And why the chip restarted, which the chip itself notes. A crash leaves the fault handler's
// record (fw/fault_report.hpp), but a watchdog restart, which is what a loop that has stopped
// going round ends in, would otherwise leave no trace at all.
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
    Clock = 7,        // the chip isn't running at the speed, or from the crystal, the board says
};
inline constexpr std::uint8_t kStartUpParts = 8;

// Why the chip restarted, numbered as STARTUP sends it.
enum class ResetCause : std::uint8_t {
    Unknown = 0,  // the chip named no cause: so it is when its own loader started the program
    PowerOn = 1,  // power was applied
    ResetPin = 2, // its reset pin was pulled, by a button or a debugger
    Software = 3, // the program asked: after a crash, or on its way to the loader
    Watchdog = 4, // no control step ran for the watchdog's time, and it restarted the chip
    BrownOut = 5, // the supply fell too low to run on, without going off
};

// What the chip notes about its last reset, a flag for each cause. More than one can be set:
// every reset pulls the reset pin, and power coming on is a brown-out ending too.
struct ResetFlags {
    bool power_on{};
    bool brown_out{};
    bool pin{};
    bool software{};
    bool watchdog{};
};

// The one cause to tell of: the flag that says the most. A watchdog or the program asking also
// sets the pin's; power coming on also sets the brown-out's and the pin's.
[[nodiscard]] constexpr ResetCause reset_cause(const ResetFlags& flags) noexcept {
    if (flags.watchdog) {
        return ResetCause::Watchdog;
    }
    if (flags.software) {
        return ResetCause::Software;
    }
    if (flags.power_on) {
        return ResetCause::PowerOn;
    }
    if (flags.brown_out) {
        return ResetCause::BrownOut;
    }
    return flags.pin ? ResetCause::ResetPin : ResetCause::Unknown;
}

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

    // True if the quad mustn't arm, whatever else is right:
    //   - with no motor outputs it would count itself armed and flying while nothing turned;
    //   - on a slower clock than the board's a control step takes longer than the time between
    //     two, and nothing is timed as it was tested;
    //   - with its saved settings lost (settings_lost) it would fly on the defaults where the
    //     pilot's tune, rates and accelerometer offsets should be.
    // The other parts stop it in their own way: no receiver port is no radio link, and no IMU
    // is a sensor fault.
    [[nodiscard]] constexpr bool blocks_arming() const noexcept {
        return failed(StartUpPart::Motors) || failed(StartUpPart::Clock) || settings_lost();
    }

    // What became of the settings kept in flash, as this run started.
    SettingsLoad saved_settings{SettingsLoad::Nothing};
    // A save has worked in this run: what is in flash now is what the pilot chose to keep.
    constexpr void note_saved() noexcept {
        saved_since_ = true;
    }
    // The saved settings were found damaged (a save cut short by the power going, say), and none
    // have been saved since: the firmware is on its defaults without the pilot having chosen
    // them. Nothing saved yet isn't this (a new board flies on the defaults), and nor is a
    // record from another firmware's list, which the pilot changed the firmware to get.
    [[nodiscard]] constexpr bool settings_lost() const noexcept {
        return saved_settings == SettingsLoad::Damaged && !saved_since_;
    }
    // Why the chip restarted into this run.
    ResetCause restarted_by{ResetCause::Unknown};

private:
    [[nodiscard]] static constexpr std::uint16_t bit(StartUpPart part) noexcept {
        return static_cast<std::uint16_t>(1U << static_cast<unsigned>(part));
    }

    std::uint16_t failed_{};
    bool saved_since_{};
};

} // namespace fw
