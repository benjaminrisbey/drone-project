// A USB serial port's answers to the computer it is plugged into: who it is, what it can do, and
// the few settings a serial port has. This is the part of a USB device that is the same on every
// chip, as plain C++, so the unit tests can ask it everything a computer does.
//
// A USB device never speaks first. The computer sends eight bytes, a "setup packet", to the
// device's control endpoint (endpoint 0, the one every device has), and the device answers in one
// of four ways: it sends data back, it takes some data, it just says "done", or it refuses (a
// "stall"). UsbSerialControl decides which, and the chip's driver does the sending and taking.
//
// What it answers makes the device a serial port without a driver of its own on Linux, macOS and
// Windows 10 or later. The kind is "CDC ACM" (USB's Communications Device Class, Abstract Control
// Model: what a modem on a cable was), laid out the usual way: two interfaces, one with an
// endpoint that could report the modem's lines and never does, and one with the two endpoints the
// port's bytes go through. The speed and the DTR and RTS lines a program sets are kept and
// handed back, and change nothing: there is no real serial line behind this port.
//
// The rules are in the USB 2.0 specification, chapter 9 ("USB Device Framework"), and in the
// class's own two documents: "Class Definitions for Communications Devices" 1.2 and its "PSTN
// Devices" 1.2, section 6.3.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace proto {

// The largest packet at full speed, 12 Mbit/s: the control endpoint and both data endpoints use
// it.
inline constexpr std::size_t kUsbPacketSize = 64;

// The port's endpoints. An endpoint is one direction of one stream; its address is its number,
// with bit 7 set if the device sends on it.
inline constexpr std::uint8_t kUsbSerialOut = 0x01;    // bytes from the computer
inline constexpr std::uint8_t kUsbSerialIn = 0x81;     // bytes to the computer
inline constexpr std::uint8_t kUsbSerialNotify = 0x82; // "a line changed": there, and never used
inline constexpr std::size_t kUsbSerialNotifySize = 8;

// The longest maker's name, product name or serial number the device can give, in characters.
inline constexpr std::size_t kUsbTextMax = 31;

// A setup packet: the eight bytes that begin every request (USB 2.0, table 9-2).
struct UsbSetup {
    std::uint8_t type{}; // bit 7: the device answers with data. Bits 6-5: whose request (0 every
                         // device's, 1 the class's). Bits 4-0: about what (0 the device, 1 an
                         // interface, 2 an endpoint)
    std::uint8_t request{};
    std::uint16_t value{};
    std::uint16_t index{};
    std::uint16_t length{}; // how many bytes of data follow, or the most the computer will take

    [[nodiscard]] constexpr bool to_computer() const noexcept {
        return (type & 0x80U) != 0;
    }
};

// Reads a setup packet's bytes as they arrive: each number low byte first.
[[nodiscard]] UsbSetup usb_setup(std::span<const std::uint8_t, 8> bytes) noexcept;

// What the device says it is. The texts are plain ASCII, cut at kUsbTextMax characters, and must
// outlive the UsbSerialControl that holds them.
struct UsbIdentity {
    std::uint16_t vendor{};
    std::uint16_t product{};
    std::string_view maker;
    std::string_view name;
    std::string_view serial;
};

// The serial line's settings, as the class sends them (PSTN 1.2, table 17).
struct UsbLineCoding {
    std::uint32_t baud{115'200};
    std::uint8_t stop_bits{}; // 0: one stop bit
    std::uint8_t parity{};    // 0: none
    std::uint8_t data_bits{8};
};

class UsbSerialControl {
public:
    explicit UsbSerialControl(const UsbIdentity& identity) noexcept;

    // What the chip's driver is to do about a request.
    enum class Reply : std::uint8_t {
        Refuse,  // stall the control endpoint: the request isn't one this device has
        Send,    // send `data`, then take the computer's empty packet that ends the request
        Receive, // take `length` bytes, give them to on_data(), then send an empty packet
        Done,    // nothing to exchange: send an empty packet
    };
    // What the request changed, for the driver to do to the chip before it answers.
    enum class Effect : std::uint8_t {
        None,
        Address,       // the device has a new address(): put it in the chip's address register
        Configuration, // configured() changed, or was set again: open or close the endpoints
        Halt,          // stall `endpoint` until told otherwise
        Resume,        // stop stalling `endpoint`, and start its packets from DATA0 again
    };
    struct Answer {
        Reply reply{Reply::Refuse};
        // Send: the bytes, already cut to what the computer asked for. They are this object's,
        // and stay as they are until the next on_setup().
        std::span<const std::uint8_t> data;
        std::size_t length{}; // Receive: how many bytes
        Effect effect{Effect::None};
        std::uint8_t endpoint{}; // Halt and Resume: which endpoint, by its address
        std::uint8_t also{};     // Resume: a second endpoint to do the same to, or 0 for none
    };

    // The computer reset the bus: no address, not configured, as if just plugged in.
    void on_reset() noexcept;

    // A setup packet arrived. One that arrives before the last was finished replaces it.
    [[nodiscard]] Answer on_setup(const UsbSetup& setup) noexcept;

    // The bytes of a request answered with Receive. Returns false to refuse them (the driver
    // stalls instead of sending the empty packet).
    [[nodiscard]] bool on_data(std::span<const std::uint8_t> data) noexcept;

    // The address the computer gave: 0 until it has.
    [[nodiscard]] std::uint8_t address() const noexcept {
        return address_;
    }
    // True once the computer has chosen the device's one configuration: only then do the data
    // endpoints exist.
    [[nodiscard]] bool configured() const noexcept {
        return configured_;
    }
    [[nodiscard]] bool halted(std::uint8_t endpoint) const noexcept;
    // "Data terminal ready": set by a program that has the port open, on Linux and macOS. On
    // Windows a program must ask for it, and many don't.
    [[nodiscard]] bool dtr() const noexcept {
        return dtr_;
    }
    [[nodiscard]] bool rts() const noexcept {
        return rts_;
    }
    [[nodiscard]] const UsbLineCoding& line_coding() const noexcept {
        return line_coding_;
    }

    // The whole of what the device says about itself, for the tests and the self-test.
    [[nodiscard]] std::span<const std::uint8_t> device_descriptor() const noexcept {
        return device_;
    }
    [[nodiscard]] static std::span<const std::uint8_t> configuration_descriptor() noexcept;

private:
    [[nodiscard]] Answer about_device(const UsbSetup& setup) noexcept;
    [[nodiscard]] Answer about_interface(const UsbSetup& setup) noexcept;
    [[nodiscard]] Answer about_endpoint(const UsbSetup& setup) noexcept;
    [[nodiscard]] Answer descriptor(const UsbSetup& setup) noexcept;
    [[nodiscard]] Answer serial_port(const UsbSetup& setup) noexcept;
    [[nodiscard]] Answer text(std::string_view value, const UsbSetup& setup) noexcept;

    UsbIdentity identity_;
    std::array<std::uint8_t, 18> device_{};
    // Where an answer made up on the spot is kept while it is sent: a text, or a few bytes.
    std::array<std::uint8_t, 2 + (2 * kUsbTextMax)> scratch_{};

    std::uint8_t address_{};
    bool configured_{false};
    std::array<bool, 3> halted_{}; // the three endpoints, in the order they are declared above
    bool dtr_{false};
    bool rts_{false};
    bool expecting_line_coding_{false};
    UsbLineCoding line_coding_{};
};

// After the last packet of a Send, whether one more, empty, packet must follow: when what was
// sent is less than the computer said it would take and ended on a full packet, the computer
// can't otherwise tell that it has it all (USB 2.0, 8.5.3.2).
[[nodiscard]] constexpr bool usb_needs_empty_packet(std::size_t sent, std::size_t asked) noexcept {
    return sent > 0 && sent < asked && (sent % kUsbPacketSize) == 0;
}

} // namespace proto
