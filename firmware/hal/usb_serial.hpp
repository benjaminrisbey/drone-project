// The board's USB socket as a serial port to the computer it is plugged into: the settings link
// of a board whose socket goes to the chip itself, with no serial-to-USB chip between.
//
// To the firmware it is a serial port like hal::Uart, and like it never makes the caller wait:
// received bytes are queued by the interrupt handler until read, and written bytes are queued and
// sent by the interrupt handler. Two things differ, both because the computer sets the pace:
//   - Nothing received is lost. When the queue is full the port tells the computer to wait, which
//     USB lets a device do.
//   - Bytes are sent when the computer asks for them, and it asks only while a program has the
//     port open. Until then they wait in the queue, and once that is full write() drops the rest.
//     With no computer there at all, write() drops them at once.
//
// To the computer it is a "CDC ACM" device, which Linux, macOS and Windows 10 or later give a
// serial port without a driver to install (proto/usb_serial.hpp). The speed a program sets on that
// port means nothing here.
//
// A chip has one such socket, so every UsbSerial is the same port.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace hal {

struct UsbSerialConfig {
    // Who the device says it is. The texts must outlive the port. Its serial number is the
    // chip's own.
    std::uint16_t vendor{};
    std::uint16_t product{};
    std::string_view maker;
    std::string_view name;
    // The interrupt's priority: a lower number interrupts a higher one. The least urgent thing
    // the firmware does, by default: a computer that is kept waiting waits.
    std::uint8_t priority{7};
};

// How the port stands, and what it has counted since init().
struct UsbSerialStatus {
    bool configured{};      // a computer has found the device and set it up
    bool gave_up{};         // the driver switched its interrupt off: it came too often to be real
    bool suspended{};       // the bus has gone quiet: unplugged, or the computer is asleep
    bool dtr{};             // a program holds the port open (on Linux and macOS)
    std::uint8_t address{}; // the address the computer gave it: 0 until it has
    std::uint32_t baud{};   // the speed a program last set, for what it's worth
    std::uint32_t resets{};
    std::uint32_t requests{}; // on the control endpoint
    std::uint32_t refused{};  // of those, how many were refused
    std::uint32_t received{}; // bytes
    std::uint32_t sent{};     // bytes the computer has taken
    std::uint32_t dropped{};  // bytes write() had no room for, or no computer to send to
};

class UsbSerial {
public:
    // Starts the port and puts the device on the bus. Needs hal::time_init() first. Returns false
    // if the chip's USB supply, clock or core didn't come up; the board then has no port, and
    // carries on without one.
    bool init(const UsbSerialConfig& cfg) noexcept;

    // Queues bytes to send and returns how many fitted (the rest are dropped and counted).
    std::size_t write(std::span<const std::uint8_t> bytes) noexcept;

    // How many bytes write() would take now: for a caller that would sooner wait than lose any.
    [[nodiscard]] std::size_t room() const noexcept;

    // Takes the next received byte, if there is one.
    bool read(std::uint8_t& byte) noexcept;

    [[nodiscard]] UsbSerialStatus status() const noexcept;

    // Leaves the bus, as unplugging would: the computer sees the device go. Before a restart
    // into another program, so that the computer doesn't take the two for one device.
    void disconnect() noexcept;
};

} // namespace hal
