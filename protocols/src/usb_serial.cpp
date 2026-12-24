#include "proto/usb_serial.hpp"

#include <algorithm>

namespace proto {

namespace {

using Answer = UsbSerialControl::Answer;
using Reply = UsbSerialControl::Reply;
using Effect = UsbSerialControl::Effect;

// The requests every device has (USB 2.0, table 9-4).
constexpr std::uint8_t kGetStatus = 0;
constexpr std::uint8_t kClearFeature = 1;
constexpr std::uint8_t kSetFeature = 3;
constexpr std::uint8_t kSetAddress = 5;
constexpr std::uint8_t kGetDescriptor = 6;
constexpr std::uint8_t kGetConfiguration = 8;
constexpr std::uint8_t kSetConfiguration = 9;
constexpr std::uint8_t kGetInterface = 10;
constexpr std::uint8_t kSetInterface = 11;

// The serial port's own (PSTN 1.2, table 13).
constexpr std::uint8_t kSetLineCoding = 0x20;
constexpr std::uint8_t kGetLineCoding = 0x21;
constexpr std::uint8_t kSetControlLineState = 0x22;
constexpr std::uint8_t kSendBreak = 0x23;

// What kind of thing a descriptor describes (USB 2.0, table 9-5; 0x24 is the class's).
constexpr std::uint8_t kDevice = 1;
constexpr std::uint8_t kConfiguration = 2;
constexpr std::uint8_t kString = 3;
constexpr std::uint8_t kInterface = 4;
constexpr std::uint8_t kEndpoint = 5;
constexpr std::uint8_t kClassInterface = 0x24;

constexpr std::uint8_t kClassCommunications = 0x02;
constexpr std::uint8_t kClassData = 0x0A;
constexpr std::uint8_t kBulk = 2;      // an endpoint for a stream of bytes, sent again if lost
constexpr std::uint8_t kInterrupt = 3; // one the computer asks every so often

// The one feature an endpoint has (table 9-6), and the one language the texts are in.
constexpr std::uint16_t kEndpointHalt = 0;
constexpr std::uint16_t kEnglishUs = 0x0409;

constexpr std::size_t kLineCodingSize = 7;

// Which of the three endpoints, or -1 for one this device doesn't have.
constexpr int slot(std::uint8_t endpoint) noexcept {
    switch (endpoint) {
    case kUsbSerialOut:
        return 0;
    case kUsbSerialIn:
        return 1;
    case kUsbSerialNotify:
        return 2;
    default:
        return -1;
    }
}

// The device's one configuration: everything about it but its name, in one piece, each part
// starting with its own length and kind (USB 2.0, 9.6.3 to 9.6.6; CDC 1.2, 5.2.3; PSTN 1.2, 5.3).
constexpr std::array<std::uint8_t, 67> kConfigurationDescriptor{
    // The configuration: 67 bytes in all, 2 interfaces, number 1, no name, powered from the
    // cable, up to 500 mA (in units of 2 mA).
    9,
    kConfiguration,
    67,
    0,
    2,
    1,
    0,
    0x80,
    250,

    // Interface 0, the "communications" one: 1 endpoint, class 2, subclass 2 (abstract control
    // model), protocol 0 (none). ST's example says 1 here, "a modem's AT commands", which this
    // doesn't speak: Linux's ModemManager takes a port that says so for a modem to try.
    9,
    kInterface,
    0,
    0,
    1,
    kClassCommunications,
    0x02,
    0x00,
    0,
    // The class's own notes on it. A header: version 1.10 of the class.
    5,
    kClassInterface,
    0x00,
    0x10,
    0x01,
    // Call management: the device does none; interface 1 carries the data.
    5,
    kClassInterface,
    0x01,
    0x00,
    1,
    // Abstract control: it takes the line's speed and the DTR and RTS lines, and nothing else.
    4,
    kClassInterface,
    0x02,
    0x02,
    // Union: interface 0 is in charge, interface 1 goes with it.
    5,
    kClassInterface,
    0x06,
    0,
    1,
    // Its endpoint, for the modem's lines: asked every 16 ms, 8 bytes at most. Never sends.
    7,
    kEndpoint,
    kUsbSerialNotify,
    kInterrupt,
    kUsbSerialNotifySize,
    0,
    16,

    // Interface 1, the data: 2 endpoints, class 10.
    9,
    kInterface,
    1,
    0,
    2,
    kClassData,
    0,
    0,
    0,
    7,
    kEndpoint,
    kUsbSerialOut,
    kBulk,
    kUsbPacketSize,
    0,
    0,
    7,
    kEndpoint,
    kUsbSerialIn,
    kBulk,
    kUsbPacketSize,
    0,
    0,
};

Answer refuse() noexcept {
    return {};
}

// "Done": send the empty packet. With what the driver is to do to the chip first, if anything.
Answer accept(Effect effect = Effect::None, std::uint8_t endpoint = 0) noexcept {
    Answer answer;
    answer.reply = Reply::Done;
    answer.effect = effect;
    answer.endpoint = endpoint;
    return answer;
}

// With nothing asked for there is no data, whichever way the request points (USB 2.0, 9.3.1).
Answer send(std::span<const std::uint8_t> data, const UsbSetup& setup) noexcept {
    if (setup.length == 0) {
        return accept();
    }
    if (!setup.to_computer()) {
        return refuse();
    }
    Answer answer;
    answer.reply = Reply::Send;
    answer.data = data.first(std::min<std::size_t>(data.size(), setup.length));
    return answer;
}

Answer receive(std::size_t length) noexcept {
    Answer answer;
    answer.reply = Reply::Receive;
    answer.length = length;
    return answer;
}

// A request that carries no data: one that says it does is not the request it claims to be.
Answer done(const UsbSetup& setup) noexcept {
    return setup.length == 0 ? accept() : refuse();
}

constexpr std::uint8_t low(std::uint16_t value) noexcept {
    return static_cast<std::uint8_t>(value);
}
constexpr std::uint8_t high(std::uint16_t value) noexcept {
    return static_cast<std::uint8_t>(value >> 8U);
}

} // namespace

UsbSetup usb_setup(std::span<const std::uint8_t, 8> bytes) noexcept {
    const auto u16 = [&bytes](std::size_t at) {
        return static_cast<std::uint16_t>(bytes[at] | (bytes[at + 1] << 8U));
    };
    return {
        .type = bytes[0], .request = bytes[1], .value = u16(2), .index = u16(4), .length = u16(6)};
}

UsbSerialControl::UsbSerialControl(const UsbIdentity& identity) noexcept
    : identity_{identity},
      // The device (USB 2.0, 9.6.1): USB 2.00, class 2 and subclass 2 (a communications device,
      // as its first interface says again: Windows loads its serial-port driver by these two),
      // 64-byte packets on the control endpoint, who made it and what it is, version 1.00 of
      // it, the numbers of its three texts (0 for one it hasn't got), and 1 configuration.
      device_{18,
              kDevice,
              0x00,
              0x02,
              kClassCommunications,
              0x02,
              0,
              kUsbPacketSize,
              low(identity.vendor),
              high(identity.vendor),
              low(identity.product),
              high(identity.product),
              0x00,
              0x01,
              static_cast<std::uint8_t>(identity.maker.empty() ? 0 : 1),
              static_cast<std::uint8_t>(identity.name.empty() ? 0 : 2),
              static_cast<std::uint8_t>(identity.serial.empty() ? 0 : 3),
              1} {}

std::span<const std::uint8_t> UsbSerialControl::configuration_descriptor() noexcept {
    return kConfigurationDescriptor;
}

void UsbSerialControl::on_reset() noexcept {
    address_ = 0;
    configured_ = false;
    halted_ = {};
    dtr_ = false;
    rts_ = false;
    expecting_line_coding_ = false;
    line_coding_ = {};
}

bool UsbSerialControl::halted(std::uint8_t endpoint) const noexcept {
    const int which = slot(endpoint);
    return which >= 0 && halted_[static_cast<std::size_t>(which)];
}

UsbSerialControl::Answer UsbSerialControl::on_setup(const UsbSetup& setup) noexcept {
    expecting_line_coding_ = false;
    const std::uint8_t whose = (setup.type >> 5U) & 0x3U;
    const std::uint8_t about = setup.type & 0x1FU;
    if (whose == 0) {
        switch (about) {
        case 0:
            return about_device(setup);
        case 1:
            return about_interface(setup);
        case 2:
            return about_endpoint(setup);
        default:
            return refuse();
        }
    }
    if (whose == 1 && about == 1) {
        return serial_port(setup);
    }
    return refuse(); // a vendor's own requests: this device has none
}

UsbSerialControl::Answer UsbSerialControl::about_device(const UsbSetup& setup) noexcept {
    switch (setup.request) {
    case kGetStatus:
        // Two bytes of flags: not self-powered, and it can't wake the computer.
        scratch_[0] = 0;
        scratch_[1] = 0;
        return send(std::span{scratch_}.first(2), setup);
    case kSetAddress:
        if (setup.value > 127 || setup.index != 0 || setup.length != 0) {
            return refuse();
        }
        address_ = low(setup.value);
        return accept(Effect::Address);
    case kGetDescriptor:
        return descriptor(setup);
    case kGetConfiguration:
        scratch_[0] = configured_ ? 1 : 0;
        return send(std::span{scratch_}.first(1), setup);
    case kSetConfiguration: {
        const std::uint8_t which = low(setup.value);
        if (which > 1 || setup.length != 0) {
            return refuse();
        }
        // Choosing it again starts the endpoints afresh, as choosing it the first time does.
        configured_ = which == 1;
        halted_ = {};
        if (!configured_) {
            dtr_ = false;
            rts_ = false;
        }
        return accept(Effect::Configuration);
    }
    default:
        // Setting a descriptor, and the device's two features (waking the computer, and the
        // test modes): it has none of them.
        return refuse();
    }
}

UsbSerialControl::Answer UsbSerialControl::about_interface(const UsbSetup& setup) noexcept {
    if (!configured_ || low(setup.index) > 1) {
        return refuse();
    }
    switch (setup.request) {
    case kGetStatus:
        scratch_[0] = 0;
        scratch_[1] = 0;
        return send(std::span{scratch_}.first(2), setup);
    case kGetInterface:
        scratch_[0] = 0; // each interface has the one setting
        return send(std::span{scratch_}.first(1), setup);
    case kSetInterface: {
        if (setup.value != 0 || setup.length != 0) {
            return refuse();
        }
        // Choosing an interface's one setting again starts its endpoints afresh, as choosing
        // the configuration does for them all (USB 2.0, 9.1.1.5): no longer halted, and their
        // packets from DATA0. The computer starts its end from DATA0 too, so a device that said
        // yes and left its endpoints as they were would be a packet out of step with it.
        if (low(setup.index) == 0) {
            halted_[static_cast<std::size_t>(slot(kUsbSerialNotify))] = false;
            return accept(Effect::Resume, kUsbSerialNotify);
        }
        halted_[static_cast<std::size_t>(slot(kUsbSerialOut))] = false;
        halted_[static_cast<std::size_t>(slot(kUsbSerialIn))] = false;
        Answer answer = accept(Effect::Resume, kUsbSerialOut);
        answer.also = kUsbSerialIn;
        return answer;
    }
    default:
        return refuse();
    }
}

UsbSerialControl::Answer UsbSerialControl::about_endpoint(const UsbSetup& setup) noexcept {
    const std::uint8_t endpoint = low(setup.index);
    const bool control = (endpoint & 0x7FU) == 0;
    const int which = slot(endpoint);
    if (!control && (which < 0 || !configured_)) {
        return refuse();
    }
    switch (setup.request) {
    case kGetStatus:
        scratch_[0] = halted(endpoint) ? 1 : 0;
        scratch_[1] = 0;
        return send(std::span{scratch_}.first(2), setup);
    case kSetFeature:
        if (control || setup.value != kEndpointHalt || setup.length != 0) {
            return refuse();
        }
        halted_[static_cast<std::size_t>(which)] = true;
        return accept(Effect::Halt, endpoint);
    case kClearFeature:
        if (setup.value != kEndpointHalt || setup.length != 0) {
            return refuse();
        }
        if (control) {
            return accept(); // the control endpoint is never left halted
        }
        // Even if it wasn't halted: this also starts its packets from DATA0 again.
        halted_[static_cast<std::size_t>(which)] = false;
        return accept(Effect::Resume, endpoint);
    default:
        return refuse();
    }
}

UsbSerialControl::Answer UsbSerialControl::descriptor(const UsbSetup& setup) noexcept {
    const std::uint8_t which = low(setup.value);
    switch (high(setup.value)) {
    case kDevice:
        return which == 0 ? send(device_, setup) : refuse();
    case kConfiguration:
        return which == 0 ? send(kConfigurationDescriptor, setup) : refuse();
    case kString:
        switch (which) {
        case 0:
            // Not a text: the list of languages the texts come in. One.
            scratch_[0] = 4;
            scratch_[1] = kString;
            scratch_[2] = low(kEnglishUs);
            scratch_[3] = high(kEnglishUs);
            return send(std::span{scratch_}.first(4), setup);
        case 1:
            return text(identity_.maker, setup);
        case 2:
            return text(identity_.name, setup);
        case 3:
            return text(identity_.serial, setup);
        default:
            return refuse();
        }
    default:
        // Among them the "device qualifier", how the device would be at high speed: refusing it
        // is how a full-speed device says it has no high speed (USB 2.0, 9.6.2).
        return refuse();
    }
}

// A text is sent as 16-bit characters, low byte first, after its length in bytes and its kind.
UsbSerialControl::Answer UsbSerialControl::text(std::string_view value,
                                                const UsbSetup& setup) noexcept {
    if (value.empty()) {
        return refuse();
    }
    const std::size_t count = std::min(value.size(), kUsbTextMax);
    scratch_[0] = static_cast<std::uint8_t>(2 + (2 * count));
    scratch_[1] = kString;
    for (std::size_t i = 0; i < count; ++i) {
        const char c = value[i];
        scratch_[2 + (2 * i)] = (c >= ' ' && c <= '~') ? static_cast<std::uint8_t>(c) : '?';
        scratch_[3 + (2 * i)] = 0;
    }
    return send(std::span{scratch_}.first(2 + (2 * count)), setup);
}

UsbSerialControl::Answer UsbSerialControl::serial_port(const UsbSetup& setup) noexcept {
    // The class's requests go to the communications interface, number 0.
    if (!configured_ || low(setup.index) != 0) {
        return refuse();
    }
    switch (setup.request) {
    case kSetLineCoding:
        if (setup.to_computer() || setup.length != kLineCodingSize) {
            return refuse();
        }
        expecting_line_coding_ = true;
        return receive(kLineCodingSize);
    case kGetLineCoding:
        scratch_[0] = static_cast<std::uint8_t>(line_coding_.baud);
        scratch_[1] = static_cast<std::uint8_t>(line_coding_.baud >> 8U);
        scratch_[2] = static_cast<std::uint8_t>(line_coding_.baud >> 16U);
        scratch_[3] = static_cast<std::uint8_t>(line_coding_.baud >> 24U);
        scratch_[4] = line_coding_.stop_bits;
        scratch_[5] = line_coding_.parity;
        scratch_[6] = line_coding_.data_bits;
        return send(std::span{scratch_}.first(kLineCodingSize), setup);
    case kSetControlLineState:
        if (setup.length != 0) {
            return refuse();
        }
        dtr_ = (setup.value & 0x1U) != 0;
        rts_ = (setup.value & 0x2U) != 0;
        return accept();
    case kSendBreak:
        return done(setup); // there is no line to hold low
    default:
        return refuse();
    }
}

bool UsbSerialControl::on_data(std::span<const std::uint8_t> data) noexcept {
    const bool expected = expecting_line_coding_;
    expecting_line_coding_ = false;
    if (!expected || data.size() != kLineCodingSize) {
        return false;
    }
    line_coding_.baud =
        static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8U) |
        (static_cast<std::uint32_t>(data[2]) << 16U) | (static_cast<std::uint32_t>(data[3]) << 24U);
    line_coding_.stop_bits = data[4];
    line_coding_.parity = data[5];
    line_coding_.data_bits = data[6];
    return true;
}

} // namespace proto
