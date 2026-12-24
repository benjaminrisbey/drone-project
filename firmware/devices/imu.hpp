// What the firmware needs from an IMU chip, whichever it is: the ICM-42688 on the breadboard
// and on our Lucid, or the MPU6000 on other Lucids. Each driver checks the chip is there, sets it
// up for +-2000 deg/s and +-16 g with its data-ready pin pulsing once a sample, and reads one
// sample in a single burst. Each says how many samples a second it set the chip up for, as
// kSampleHz, a whole number of thousands: the control loop runs a step a sample, and takes its
// rate from there. Each also says what its counts are worth, as kGyroRange and kAccelRange: the
// firmware turns counts into units with the driver's own numbers.
//
// And each says, as kHasRunOnAChip, whether it has ever been run on the chip it is for. A board
// checks that as it compiles, so a driver that was only ever written can't be picked for a board
// that flies without someone bench-testing it first and saying so there.
#pragma once

#include <fw/imu_convert.hpp>

#include <string_view>

namespace devices {

// A range the gyro or the accelerometer is set to: the bits that choose it in the chip's
// register, and the counts the chip then gives for one unit (a degree a second, or a g). One
// thing, so that the register can't be changed and the scale left behind.
struct ImuRange {
    std::uint8_t select{};
    float counts_per_unit{};
};

class Imu {
public:
    Imu(const Imu&) = delete;
    Imu& operator=(const Imu&) = delete;
    Imu(Imu&&) = delete;
    Imu& operator=(Imu&&) = delete;

    // Resets the chip, checks its identity and sets it up. Returns false if it doesn't answer
    // with the identity it should (unplugged, miswired, or a different chip).
    virtual bool init() = 0;

    // Reads the latest sample. Returns false if the bus failed, or if what came back can't be
    // a reading (fw::imu_bytes_plausible): the firmware then counts a sensor fault.
    virtual bool read(fw::ImuRaw& raw) = 0;

    [[nodiscard]] virtual std::string_view name() const = 0;

    // What the identity register read at init, for the debugger when init fails.
    [[nodiscard]] virtual std::uint8_t who_am_i() const = 0;

protected:
    // Not virtual, and not public: drivers are never deleted through an Imu*, and a virtual
    // destructor would pull operator delete, and with it the heap, into the firmware.
    Imu() = default;
    ~Imu() = default;
};

} // namespace devices
