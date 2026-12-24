// A USB serial port's answers to the computer's requests (proto/usb_serial.hpp), asked what a
// computer asks as it finds a device and a program opens the port.

#include <proto/usb_serial.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace {

using proto::UsbSerialControl;
using Reply = UsbSerialControl::Reply;
using Effect = UsbSerialControl::Effect;

constexpr proto::UsbIdentity kIdentity{.vendor = 0x1209,
                                       .product = 0x0001,
                                       .maker = "drone-project",
                                       .name = "TBS-LUCID-H7",
                                       .serial = "0123456789ABCDEF01234567"};

// Request types: bit 7 "the device answers with data", bits 6-5 whose, bits 4-0 about what.
constexpr std::uint8_t kToDevice = 0x00;
constexpr std::uint8_t kFromDevice = 0x80;
constexpr std::uint8_t kToInterface = 0x01;
constexpr std::uint8_t kFromInterface = 0x81;
constexpr std::uint8_t kToEndpoint = 0x02;
constexpr std::uint8_t kFromEndpoint = 0x82;
constexpr std::uint8_t kClassToInterface = 0x21;
constexpr std::uint8_t kClassFromInterface = 0xA1;

proto::UsbSetup get_descriptor(std::uint8_t kind, std::uint8_t index, std::uint16_t length) {
    return {.type = kFromDevice,
            .request = 6,
            .value = static_cast<std::uint16_t>((kind << 8U) | index),
            .index = 0,
            .length = length};
}

std::vector<std::uint8_t> bytes(const UsbSerialControl::Answer& answer) {
    return {answer.data.begin(), answer.data.end()};
}

// A device the computer has given address 5 and configured, as it is when a program opens it.
UsbSerialControl configured() {
    UsbSerialControl usb{kIdentity};
    usb.on_reset();
    REQUIRE(usb.on_setup({.type = kToDevice, .request = 5, .value = 5}).reply == Reply::Done);
    REQUIRE(usb.on_setup({.type = kToDevice, .request = 9, .value = 1}).reply == Reply::Done);
    return usb;
}

// A text descriptor's characters.
std::string text_of(const UsbSerialControl::Answer& answer) {
    REQUIRE(answer.reply == Reply::Send);
    REQUIRE(answer.data.size() >= 2);
    REQUIRE(answer.data[0] == answer.data.size());
    REQUIRE(answer.data[1] == 3);
    std::string out;
    for (std::size_t i = 2; i + 1 < answer.data.size(); i += 2) {
        REQUIRE(answer.data[i + 1] == 0);
        out.push_back(static_cast<char>(answer.data[i]));
    }
    return out;
}

} // namespace

TEST_CASE("A setup packet's numbers are read low byte first") {
    const std::array<std::uint8_t, 8> raw{0x80, 0x06, 0x00, 0x01, 0x34, 0x12, 0x40, 0x00};
    const proto::UsbSetup setup = proto::usb_setup(raw);
    CHECK(setup.type == 0x80);
    CHECK(setup.request == 6);
    CHECK(setup.value == 0x0100);
    CHECK(setup.index == 0x1234);
    CHECK(setup.length == 64);
    CHECK(setup.to_computer());
}

TEST_CASE("The device descriptor says who it is") {
    UsbSerialControl usb{kIdentity};
    const auto answer = usb.on_setup(get_descriptor(1, 0, 64));
    REQUIRE(answer.reply == Reply::Send);
    CHECK(answer.effect == Effect::None);
    // Class 2 and subclass 2 in the device itself: Windows loads its serial-port driver for
    // those two, and for nothing less.
    CHECK(bytes(answer) == std::vector<std::uint8_t>{18, 1, 0x00, 0x02, 0x02, 0x02, 0, 64, 0x09,
                                                     0x12, 0x01, 0x00, 0x00, 0x01, 1, 2, 3, 1});
}

TEST_CASE("A descriptor is cut to the length the computer asked for") {
    UsbSerialControl usb{kIdentity};
    // Linux and Windows both begin by asking for the first 8 bytes: enough to learn the control
    // endpoint's packet size.
    const auto first = usb.on_setup(get_descriptor(1, 0, 8));
    REQUIRE(first.reply == Reply::Send);
    CHECK(bytes(first) == std::vector<std::uint8_t>{18, 1, 0x00, 0x02, 0x02, 0x02, 0, 64});

    const auto head = usb.on_setup(get_descriptor(2, 0, 9));
    REQUIRE(head.reply == Reply::Send);
    CHECK(head.data.size() == 9);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("The configuration descriptor's parts add up") {
    UsbSerialControl usb{kIdentity};
    const auto answer = usb.on_setup(get_descriptor(2, 0, 255));
    REQUIRE(answer.reply == Reply::Send);
    const auto all = bytes(answer);
    REQUIRE(all.size() == 67);
    CHECK(all == std::vector<std::uint8_t>(UsbSerialControl::configuration_descriptor().begin(),
                                           UsbSerialControl::configuration_descriptor().end()));

    // Its own total length, and how many interfaces it has.
    CHECK(all[2] + (all[3] << 8) == 67);
    CHECK(all[4] == 2);
    CHECK((all[7] & 0x80) != 0); // this bit must be set

    // Walk it part by part: each starts with its length and its kind.
    std::size_t at = 0;
    int interfaces = 0;
    std::vector<std::uint8_t> endpoints;
    std::vector<std::uint8_t> class_notes;
    std::vector<std::vector<std::uint8_t>> kinds; // each interface's class, subclass, protocol
    while (at < all.size()) {
        const std::size_t length = all[at];
        REQUIRE(length >= 2);
        REQUIRE(at + length <= all.size());
        const std::uint8_t kind = all[at + 1];
        if (kind == 4) {
            REQUIRE(length == 9);
            CHECK(all[at + 2] == interfaces); // numbered from 0, in order
            kinds.push_back({all[at + 5], all[at + 6], all[at + 7]});
            ++interfaces;
        } else if (kind == 5) {
            REQUIRE(length == 7);
            endpoints.push_back(all[at + 2]);
            CHECK(all[at + 4] + (all[at + 5] << 8) <= 64);
        } else if (kind == 0x24) {
            class_notes.push_back(all[at + 2]);
        }
        at += length;
    }
    CHECK(at == all.size());
    CHECK(interfaces == 2);
    CHECK(endpoints == std::vector<std::uint8_t>{proto::kUsbSerialNotify, proto::kUsbSerialOut,
                                                 proto::kUsbSerialIn});
    // Header, call management, abstract control, union: Linux's driver needs the union to find
    // the data interface, and the header first.
    CHECK(class_notes == std::vector<std::uint8_t>{0x00, 0x01, 0x02, 0x06});
    // A communications interface of the "abstract control" kind with no protocol, which is what
    // Linux's, Windows's and macOS's serial drivers take; not 1, "AT commands", which would
    // have a modem manager try it for a modem. Then a data interface.
    REQUIRE(kinds.size() == 2);
    CHECK(kinds[0] == std::vector<std::uint8_t>{0x02, 0x02, 0x00});
    CHECK(kinds[1] == std::vector<std::uint8_t>{0x0A, 0x00, 0x00});
}

TEST_CASE("The texts: the language list, then the maker, the name and the serial number") {
    UsbSerialControl usb{kIdentity};
    const auto languages = usb.on_setup(get_descriptor(3, 0, 255));
    REQUIRE(languages.reply == Reply::Send);
    CHECK(bytes(languages) == std::vector<std::uint8_t>{4, 3, 0x09, 0x04});

    CHECK(text_of(usb.on_setup(get_descriptor(3, 1, 255))) == "drone-project");
    CHECK(text_of(usb.on_setup(get_descriptor(3, 2, 255))) == "TBS-LUCID-H7");
    CHECK(text_of(usb.on_setup(get_descriptor(3, 3, 255))) == "0123456789ABCDEF01234567");
    CHECK(usb.on_setup(get_descriptor(3, 4, 255)).reply == Reply::Refuse);
    // Windows asks for text 0xEE, looking for a Microsoft extension.
    CHECK(usb.on_setup(get_descriptor(3, 0xEE, 255)).reply == Reply::Refuse);
}

TEST_CASE("A text too long is cut, and one with odd characters has them replaced") {
    const proto::UsbIdentity identity{.vendor = 1,
                                      .product = 2,
                                      .maker = "0123456789012345678901234567890123456789",
                                      .name = "caf\xC3\xA9\t",
                                      .serial = ""};
    UsbSerialControl usb{identity};
    const std::string maker = text_of(usb.on_setup(get_descriptor(3, 1, 255)));
    CHECK(maker.size() == proto::kUsbTextMax);
    CHECK(maker == std::string{"0123456789012345678901234567890"});
    CHECK(text_of(usb.on_setup(get_descriptor(3, 2, 255))) == "caf???");

    // No serial number: the device descriptor says so with a 0, and asking for it is refused.
    CHECK(usb.device_descriptor()[16] == 0);
    CHECK(usb.on_setup(get_descriptor(3, 3, 255)).reply == Reply::Refuse);
}

TEST_CASE("Descriptors the device doesn't have are refused") {
    UsbSerialControl usb{kIdentity};
    CHECK(usb.on_setup(get_descriptor(6, 0, 10)).reply == Reply::Refuse);    // device qualifier
    CHECK(usb.on_setup(get_descriptor(15, 0, 5)).reply == Reply::Refuse);    // BOS
    CHECK(usb.on_setup(get_descriptor(1, 1, 18)).reply == Reply::Refuse);    // a second device
    CHECK(usb.on_setup(get_descriptor(2, 1, 67)).reply == Reply::Refuse);    // a second config
    CHECK(usb.on_setup(get_descriptor(0x22, 0, 64)).reply == Reply::Refuse); // a HID report
}

TEST_CASE("The address is taken, and a reset forgets it") {
    UsbSerialControl usb{kIdentity};
    CHECK(usb.address() == 0);
    const auto answer = usb.on_setup({.type = kToDevice, .request = 5, .value = 23});
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.effect == Effect::Address);
    CHECK(usb.address() == 23);

    // 127 is the highest there is.
    CHECK(usb.on_setup({.type = kToDevice, .request = 5, .value = 128}).reply == Reply::Refuse);
    CHECK(usb.address() == 23);

    usb.on_reset();
    CHECK(usb.address() == 0);
}

TEST_CASE("Configuration 1 is the only one, and 0 undoes it") {
    UsbSerialControl usb{kIdentity};
    const proto::UsbSetup ask{.type = kFromDevice, .request = 8, .length = 1};
    CHECK_FALSE(usb.configured());
    CHECK(bytes(usb.on_setup(ask)) == std::vector<std::uint8_t>{0});

    auto answer = usb.on_setup({.type = kToDevice, .request = 9, .value = 1});
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.effect == Effect::Configuration);
    CHECK(usb.configured());
    CHECK(bytes(usb.on_setup(ask)) == std::vector<std::uint8_t>{1});

    CHECK(usb.on_setup({.type = kToDevice, .request = 9, .value = 2}).reply == Reply::Refuse);
    CHECK(usb.configured());

    answer = usb.on_setup({.type = kToDevice, .request = 9, .value = 0});
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.effect == Effect::Configuration);
    CHECK_FALSE(usb.configured());

    // And a reset undoes it too.
    (void)usb.on_setup({.type = kToDevice, .request = 9, .value = 1});
    usb.on_reset();
    CHECK_FALSE(usb.configured());
}

TEST_CASE("The device's status: powered from the cable, and it can't wake the computer") {
    UsbSerialControl usb{kIdentity};
    const auto answer = usb.on_setup({.type = kFromDevice, .request = 0, .length = 2});
    REQUIRE(answer.reply == Reply::Send);
    CHECK(bytes(answer) == std::vector<std::uint8_t>{0, 0});
    // Being told it may wake the computer is refused: it can't.
    CHECK(usb.on_setup({.type = kToDevice, .request = 3, .value = 1}).reply == Reply::Refuse);
    CHECK(usb.on_setup({.type = kToDevice, .request = 1, .value = 1}).reply == Reply::Refuse);
}

TEST_CASE("A program opening the port: the line's settings, then DTR and RTS") {
    UsbSerialControl usb = configured();
    CHECK(usb.line_coding().baud == 115'200);
    CHECK_FALSE(usb.dtr());

    // What Linux sends when a program asks for 420 000 baud, 8 bits, no parity, 1 stop bit.
    const auto set = usb.on_setup({.type = kClassToInterface, .request = 0x20, .length = 7});
    REQUIRE(set.reply == Reply::Receive);
    CHECK(set.length == 7);
    const std::array<std::uint8_t, 7> coding{0xA0, 0x68, 0x06, 0x00, 0, 0, 8};
    CHECK(usb.on_data(coding));
    CHECK(usb.line_coding().baud == 420'000);
    CHECK(usb.line_coding().data_bits == 8);

    const auto get = usb.on_setup({.type = kClassFromInterface, .request = 0x21, .length = 7});
    REQUIRE(get.reply == Reply::Send);
    CHECK(bytes(get) == std::vector<std::uint8_t>(coding.begin(), coding.end()));

    const auto lines = usb.on_setup({.type = kClassToInterface, .request = 0x22, .value = 3});
    CHECK(lines.reply == Reply::Done);
    CHECK(usb.dtr());
    CHECK(usb.rts());

    // The program closes the port.
    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x22, .value = 0}).reply ==
          Reply::Done);
    CHECK_FALSE(usb.dtr());
    CHECK_FALSE(usb.rts());

    // A break has nothing to act on, and is accepted.
    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x23, .value = 100}).reply ==
          Reply::Done);
}

TEST_CASE("Line settings of the wrong size, or that nobody asked to send, are refused") {
    UsbSerialControl usb = configured();
    const std::array<std::uint8_t, 7> coding{0x80, 0x25, 0, 0, 0, 0, 8}; // 9600 baud
    CHECK_FALSE(usb.on_data(coding));                                    // no request before it

    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x20, .length = 6}).reply ==
          Reply::Refuse);
    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x20, .length = 8}).reply ==
          Reply::Refuse);

    REQUIRE(usb.on_setup({.type = kClassToInterface, .request = 0x20, .length = 7}).reply ==
            Reply::Receive);
    CHECK_FALSE(usb.on_data(std::span{coding}.first(6)));
    CHECK(usb.line_coding().baud == 115'200);
    // The refusal ended that request: the same bytes can't be handed in late.
    CHECK_FALSE(usb.on_data(coding));

    // A new setup packet before the data replaces the request it was for.
    REQUIRE(usb.on_setup({.type = kClassToInterface, .request = 0x20, .length = 7}).reply ==
            Reply::Receive);
    CHECK(usb.on_setup({.type = kFromDevice, .request = 0, .length = 2}).reply == Reply::Send);
    CHECK_FALSE(usb.on_data(coding));
    CHECK(usb.line_coding().baud == 115'200);
}

TEST_CASE("The port's requests are refused until the device is configured") {
    UsbSerialControl usb{kIdentity};
    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x22, .value = 3}).reply ==
          Reply::Refuse);
    CHECK_FALSE(usb.dtr());
    CHECK(usb.on_setup({.type = kClassFromInterface, .request = 0x21, .length = 7}).reply ==
          Reply::Refuse);
    CHECK(usb.on_setup({.type = kFromInterface, .request = 0, .length = 2}).reply == Reply::Refuse);
    CHECK(usb.on_setup(
                 {.type = kFromEndpoint, .request = 0, .index = proto::kUsbSerialIn, .length = 2})
              .reply == Reply::Refuse);
}

TEST_CASE("The port's requests belong to interface 0, and requests it hasn't are refused") {
    UsbSerialControl usb = configured();
    CHECK(
        usb.on_setup({.type = kClassToInterface, .request = 0x22, .value = 3, .index = 1}).reply ==
        Reply::Refuse);
    CHECK_FALSE(usb.dtr());
    // "Send encapsulated command", a modem's: not this device's.
    CHECK(usb.on_setup({.type = kClassToInterface, .request = 0x00, .length = 4}).reply ==
          Reply::Refuse);
    // A vendor's own request.
    CHECK(usb.on_setup({.type = 0xC0, .request = 1, .length = 16}).reply == Reply::Refuse);
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("Interfaces: each has the one setting") {
    UsbSerialControl usb = configured();
    for (const std::uint16_t interface : {std::uint16_t{0}, std::uint16_t{1}}) {
        const auto status =
            usb.on_setup({.type = kFromInterface, .request = 0, .index = interface, .length = 2});
        REQUIRE(status.reply == Reply::Send);
        CHECK(bytes(status) == std::vector<std::uint8_t>{0, 0});
        const auto setting =
            usb.on_setup({.type = kFromInterface, .request = 10, .index = interface, .length = 1});
        REQUIRE(setting.reply == Reply::Send);
        CHECK(bytes(setting) == std::vector<std::uint8_t>{0});
        CHECK(usb.on_setup({.type = kToInterface, .request = 11, .value = 0, .index = interface})
                  .reply == Reply::Done);
        CHECK(usb.on_setup({.type = kToInterface, .request = 11, .value = 1, .index = interface})
                  .reply == Reply::Refuse);
    }
    CHECK(usb.on_setup({.type = kFromInterface, .request = 0, .index = 2, .length = 2}).reply ==
          Reply::Refuse);
}

// Configured, with all three endpoints halted.
UsbSerialControl all_halted() {
    UsbSerialControl usb = configured();
    for (const std::uint8_t endpoint :
         {proto::kUsbSerialOut, proto::kUsbSerialIn, proto::kUsbSerialNotify}) {
        REQUIRE(usb.on_setup({.type = kToEndpoint, .request = 3, .value = 0, .index = endpoint})
                    .effect == Effect::Halt);
    }
    return usb;
}

// The computer starts its own end of an interface's endpoints from DATA0 when it chooses the
// interface's setting, so the device must too: its endpoints, and not the other interface's.
TEST_CASE("Choosing the data interface's setting again starts both of its endpoints afresh") {
    UsbSerialControl usb = all_halted();
    const auto answer = usb.on_setup({.type = kToInterface, .request = 11, .value = 0, .index = 1});
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.effect == Effect::Resume);
    CHECK(answer.endpoint == proto::kUsbSerialOut);
    CHECK(answer.also == proto::kUsbSerialIn);
    CHECK_FALSE(usb.halted(proto::kUsbSerialOut));
    CHECK_FALSE(usb.halted(proto::kUsbSerialIn));
    CHECK(usb.halted(proto::kUsbSerialNotify));
}

TEST_CASE("Choosing the communications interface's setting again starts its one endpoint afresh") {
    UsbSerialControl usb = all_halted();
    const auto answer = usb.on_setup({.type = kToInterface, .request = 11, .value = 0, .index = 0});
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.effect == Effect::Resume);
    CHECK(answer.endpoint == proto::kUsbSerialNotify);
    CHECK(answer.also == 0);
    CHECK_FALSE(usb.halted(proto::kUsbSerialNotify));
    CHECK(usb.halted(proto::kUsbSerialOut));
    CHECK(usb.halted(proto::kUsbSerialIn));
}

TEST_CASE("A setting an interface doesn't have, or a request with data, changes nothing") {
    UsbSerialControl usb = configured();
    REQUIRE(usb.on_setup({.type = kToEndpoint, .request = 3, .value = 0, .index = 0x81}).effect ==
            Effect::Halt);
    const auto other = usb.on_setup({.type = kToInterface, .request = 11, .value = 1, .index = 1});
    CHECK(other.reply == Reply::Refuse);
    CHECK(other.effect == Effect::None);
    const auto with_data =
        usb.on_setup({.type = kToInterface, .request = 11, .value = 0, .index = 1, .length = 1});
    CHECK(with_data.reply == Reply::Refuse);
    CHECK(with_data.effect == Effect::None);
    CHECK(usb.halted(proto::kUsbSerialIn));
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("An endpoint can be halted and resumed") {
    UsbSerialControl usb = configured();
    const auto status_of = [&usb](std::uint8_t endpoint) {
        return bytes(
            usb.on_setup({.type = kFromEndpoint, .request = 0, .index = endpoint, .length = 2}));
    };
    for (const std::uint8_t endpoint :
         {proto::kUsbSerialOut, proto::kUsbSerialIn, proto::kUsbSerialNotify}) {
        CHECK(status_of(endpoint) == std::vector<std::uint8_t>{0, 0});
        CHECK_FALSE(usb.halted(endpoint));

        const auto halt = usb.on_setup({.type = kToEndpoint, .request = 3, .index = endpoint});
        CHECK(halt.reply == Reply::Done);
        CHECK(halt.effect == Effect::Halt);
        CHECK(halt.endpoint == endpoint);
        CHECK(usb.halted(endpoint));
        CHECK(status_of(endpoint) == std::vector<std::uint8_t>{1, 0});

        const auto resume = usb.on_setup({.type = kToEndpoint, .request = 1, .index = endpoint});
        CHECK(resume.reply == Reply::Done);
        CHECK(resume.effect == Effect::Resume);
        CHECK(resume.endpoint == endpoint);
        CHECK_FALSE(usb.halted(endpoint));
    }

    // Resuming one that wasn't halted still has its effect: its packets start from DATA0 again.
    const auto again =
        usb.on_setup({.type = kToEndpoint, .request = 1, .index = proto::kUsbSerialIn});
    CHECK(again.reply == Reply::Done);
    CHECK(again.effect == Effect::Resume);

    // An endpoint the device hasn't got.
    CHECK(usb.on_setup({.type = kToEndpoint, .request = 3, .index = 0x83}).reply == Reply::Refuse);
    CHECK(usb.on_setup({.type = kToEndpoint, .request = 3, .index = 0x02}).reply == Reply::Refuse);
    CHECK_FALSE(usb.halted(0x83));
}

TEST_CASE("The control endpoint is never left halted") {
    UsbSerialControl usb{kIdentity};
    const auto status =
        usb.on_setup({.type = kFromEndpoint, .request = 0, .index = 0, .length = 2});
    REQUIRE(status.reply == Reply::Send);
    CHECK(bytes(status) == std::vector<std::uint8_t>{0, 0});
    CHECK(usb.on_setup({.type = kToEndpoint, .request = 3, .index = 0}).reply == Reply::Refuse);
    const auto clear = usb.on_setup({.type = kToEndpoint, .request = 1, .index = 0x80});
    CHECK(clear.reply == Reply::Done);
    CHECK(clear.effect == Effect::None);
}

TEST_CASE("Choosing the configuration again clears the halts") {
    UsbSerialControl usb = configured();
    (void)usb.on_setup({.type = kToEndpoint, .request = 3, .index = proto::kUsbSerialIn});
    REQUIRE(usb.halted(proto::kUsbSerialIn));
    (void)usb.on_setup({.type = kToDevice, .request = 9, .value = 1});
    CHECK_FALSE(usb.halted(proto::kUsbSerialIn));
}

TEST_CASE("A request with nothing asked for has no data, whichever way it points") {
    UsbSerialControl usb{kIdentity};
    const auto answer = usb.on_setup(get_descriptor(1, 0, 0));
    CHECK(answer.reply == Reply::Done);
    CHECK(answer.data.empty());
}

TEST_CASE("A request whose direction or size doesn't fit is refused, and changes nothing") {
    UsbSerialControl usb = configured();
    // "Get descriptor" pointing at the device, with data to follow.
    CHECK(usb.on_setup({.type = kToDevice, .request = 6, .value = 0x0100, .length = 18}).reply ==
          Reply::Refuse);
    // Requests that carry no data, claiming some.
    CHECK(usb.on_setup({.type = kToDevice, .request = 5, .value = 9, .length = 1}).reply ==
          Reply::Refuse);
    CHECK(usb.address() == 5);
    CHECK(usb.on_setup({.type = kToDevice, .request = 9, .value = 0, .length = 1}).reply ==
          Reply::Refuse);
    CHECK(usb.configured());
    CHECK(
        usb.on_setup({.type = kClassToInterface, .request = 0x22, .value = 3, .length = 2}).reply ==
        Reply::Refuse);
    CHECK_FALSE(usb.dtr());
    CHECK(
        usb.on_setup({.type = kToEndpoint, .request = 3, .index = proto::kUsbSerialIn, .length = 1})
            .reply == Reply::Refuse);
    CHECK_FALSE(usb.halted(proto::kUsbSerialIn));
    // "Set line coding" pointing the wrong way.
    CHECK(usb.on_setup({.type = kClassFromInterface, .request = 0x20, .length = 7}).reply ==
          Reply::Refuse);
}

TEST_CASE("When an empty packet must follow what was sent") {
    // The computer asks for up to 255 bytes of the configuration, 67 long: 64 and then 3, and the
    // short packet ends it.
    CHECK_FALSE(proto::usb_needs_empty_packet(67, 255));
    // Exactly what was asked for needs nothing after it.
    CHECK_FALSE(proto::usb_needs_empty_packet(64, 64));
    CHECK_FALSE(proto::usb_needs_empty_packet(18, 18));
    // Less than asked for, ending on a full packet: the computer is still waiting.
    CHECK(proto::usb_needs_empty_packet(64, 255));
    CHECK(proto::usb_needs_empty_packet(128, 200));
    CHECK_FALSE(proto::usb_needs_empty_packet(0, 255));
}

// Catch2's checks count as branches for clang-tidy's complexity measure, and this has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("Every answer fits what the computer said it would take") {
    UsbSerialControl usb = configured();
    for (std::uint16_t length = 0; length < 80; ++length) {
        for (const std::uint8_t kind : {std::uint8_t{1}, std::uint8_t{2}, std::uint8_t{3}}) {
            for (std::uint8_t index = 0; index < 4; ++index) {
                const auto answer = usb.on_setup(get_descriptor(kind, index, length));
                if (answer.reply == Reply::Send) {
                    CHECK(answer.data.size() <= length);
                    CHECK_FALSE(answer.data.empty());
                }
            }
        }
    }
}
