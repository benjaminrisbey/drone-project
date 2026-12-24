// The H743's USB socket as a serial port (hal/usb_serial.hpp): the chip's side of USB. What the
// device says about itself, and what it answers the computer's requests with, is in
// proto/usb_serial.hpp; this moves the packets.
//
// The chip has two USB cores, both Synopsys's "OTG" design (RM0433, chapter 57). The socket's
// pins, PA11 and PA12, belong to the second, which ST calls OTG_FS in the manual and USB2_OTG_FS
// in its header: full speed, 12 Mbit/s, through a transceiver inside the chip. This runs it as a
// device only, with interrupts and no DMA, the way ST's own driver does (stm32h7xx_ll_usb.c and
// stm32h7xx_hal_pcd.c, v1.11.7), whose steps this follows. Where it does something ST's driver
// doesn't, the comment there says what asks for it: the manual, or the chip's errata sheet
// (ES0392).
//
// What USB needs that nothing else on the board does:
//   - A 48 MHz clock, within a quarter of a percent. The chip's own 48 MHz oscillator (HSI48)
//     isn't that good alone, so a part of the chip made for this, the clock recovery system
//     (CRS, chapter 9), trims it against the computer's own clock: the computer marks every
//     millisecond on the bus, and the CRS counts the oscillator between two marks. This is for
//     revision V of the chip, the Lucid's: on revision Y the CRS can't follow USB at all
//     (ES0392, 2.2.3), and USB's clock would have to come from a PLL.
//   - The 3.3 V the transceiver runs from, which the chip won't use until told to check it is
//     there (PWR_CR3's USB33DEN, section 6.8.3).
//
// How packets move. The core has one queue for everything that arrives (the "receive FIFO") and
// one for each endpoint that sends. Each packet that arrives leaves an entry in the receive
// queue saying which endpoint it was for and how long it is, followed by its bytes; reading the
// entry takes it out, so it is read exactly once. To send, the driver says how many bytes, lets
// the endpoint go, and writes the bytes into that endpoint's queue. Both ways the bytes go
// through a register four at a time, low byte first.
//
// After init(), everything here that touches the USB controller's registers, or state the
// interrupt changes, runs in the USB interrupt or with interrupts off. Two things the loop's side
// (read, write, room) does without that: the two queues, which are made for one side to fill
// and the other to empty, and a first look at `listening`, which listen() looks at again, with
// interrupts off, before it does anything.

#include "hal/usb_serial.hpp"

#include "hal/gpio.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"

#include <proto/ring_buffer.hpp>
#include <proto/usb_serial.hpp>

#include <algorithm>
#include <array>
#include <optional>
#include <stm32h7xx.h>

namespace {

using proto::kUsbPacketSize;
using proto::UsbSerialControl;

// Endpoint numbers: the control endpoint every device has, the one the port's bytes go through
// (both ways: it is two endpoints with one number), and the one for the modem's lines.
constexpr std::size_t kControl = 0;
constexpr std::size_t kData = proto::kUsbSerialIn & 0x7FU;
constexpr std::size_t kNotify = proto::kUsbSerialNotify & 0x7FU;
static_assert(kData == proto::kUsbSerialOut);

// The core's memory for its queues, shared out in 32-bit words: first the receive queue, then
// each sending endpoint's (RM0433, 57.11.3). ST's examples give a serial port these.
constexpr std::uint32_t kReceiveWords = 128;
constexpr std::uint32_t kControlWords = 64;
constexpr std::uint32_t kDataWords = 64;
constexpr std::uint32_t kNotifyWords = 16;
// One packet, in words: what a sending endpoint's queue must have free before a packet starts.
constexpr std::uint32_t kPacketWords = kUsbPacketSize / 4;

// What an entry in the receive queue says arrived (GRXSTSP's PKTSTS, section 57.14.6).
constexpr std::uint32_t kOutData = 2;
constexpr std::uint32_t kSetupData = 6;

// "Every sending queue", for a flush.
constexpr std::uint32_t kAllQueues = 0x10;

// Endpoint kinds, as DIEPCTL's and DOEPCTL's EPTYP has them.
constexpr std::uint32_t kBulk = 2;
constexpr std::uint32_t kInterrupt = 3;

// Version 3.10a of Synopsys's core, as its GSNPSID register gives it: the one version ST's
// driver treats differently (see on_out_endpoints()). The Lucid's chip has 3.30a (0x4F54330A).
constexpr std::uint32_t kCore310a = 0x4F54'310AU;

// Which signal the CRS takes its millisecond marks from: this bus's. ST's manual and ST's driver
// disagree on the number. The manual's table 87 has this bus as source 0 and source 3 as
// "reserved"; the driver (stm32h7xx_hal_rcc_ex.c, HAL_RCCEx_CRSConfig) writes 0 on revision Y
// only, and 3 on every later one. The driver is right for the Lucid's chip, revision V: with 3
// the CRS reports a mark every millisecond and trims the oscillator by them, which the board's
// self-test reads from its flags.
constexpr std::uint32_t kMarksFromThisBus = CRS_CFGR_SYNCSRC_1 | CRS_CFGR_SYNCSRC_0;

constexpr std::uintptr_t kBase = USB2_OTG_FS_PERIPH_BASE;

USB_OTG_GlobalTypeDef* core() noexcept {
    return reinterpret_cast<USB_OTG_GlobalTypeDef*>(kBase);
}
USB_OTG_DeviceTypeDef* device() noexcept {
    return reinterpret_cast<USB_OTG_DeviceTypeDef*>(kBase + USB_OTG_DEVICE_BASE);
}
USB_OTG_INEndpointTypeDef* in_endpoint(std::size_t number) noexcept {
    return reinterpret_cast<USB_OTG_INEndpointTypeDef*>(kBase + USB_OTG_IN_ENDPOINT_BASE +
                                                        (number * USB_OTG_EP_REG_SIZE));
}
USB_OTG_OUTEndpointTypeDef* out_endpoint(std::size_t number) noexcept {
    return reinterpret_cast<USB_OTG_OUTEndpointTypeDef*>(kBase + USB_OTG_OUT_ENDPOINT_BASE +
                                                         (number * USB_OTG_EP_REG_SIZE));
}
// The register that can stop the core's clocks.
volatile std::uint32_t& clock_gates() noexcept {
    return *reinterpret_cast<volatile std::uint32_t*>(kBase + USB_OTG_PCGCCTL_BASE);
}
// The register through which a queue is read or written. Reads all come from the one receive
// queue, whichever of these is read.
volatile std::uint32_t& queue(std::size_t endpoint) noexcept {
    return *reinterpret_cast<volatile std::uint32_t*>(kBase + USB_OTG_FIFO_BASE +
                                                      (endpoint * USB_OTG_FIFO_SIZE));
}

// Where a request on the control endpoint has got to.
enum class Stage : std::uint8_t {
    Idle,
    Sending,   // the device's answer is going out, a packet at a time
    Receiving, // the request's data is coming in
    Ending,    // the empty packet that ends it, either way
};

struct Port {
    bool started{false};
    std::uint32_t core_version{};
    std::optional<UsbSerialControl> control;
    std::array<char, 24> serial{};

    // The control endpoint.
    Stage stage{Stage::Idle};
    std::array<std::uint8_t, 8> setup{};
    std::span<const std::uint8_t> answer;             // Sending: all of it,
    std::size_t answered{};                           // how much has gone,
    bool empty_packet_due{false};                     // and whether an empty packet must follow
    std::array<std::uint8_t, kUsbPacketSize> taken{}; // Receiving: the data so far,
    std::size_t taken_size{};                         // how much of it there is,
    std::size_t expected{};                           // and how much there will be

    // The port's bytes.
    proto::RingBuffer<std::uint8_t, 512> rx;
    proto::RingBuffer<std::uint8_t, 512> tx;
    bool sending{false};            // a packet is in the endpoint's queue, not yet taken
    std::size_t sending_size{};     // its size
    bool sent_full_packet{false};   // the last one was full, so the computer expects more
    volatile bool listening{false}; // the endpoint will take the computer's next packet

    volatile bool suspended{false};
    std::uint32_t counted_ms{}; // the millisecond the count below is of,
    std::uint32_t interrupts{}; // and how many interrupts it has had
    volatile bool gave_up{false};
    volatile std::uint32_t resets{};
    volatile std::uint32_t requests{};
    volatile std::uint32_t refused{};
    volatile std::uint32_t received{};
    volatile std::uint32_t sent{};
    volatile std::uint32_t dropped{};
};
Port g;

// Waits until (reg & mask) == want, for at most `timeout_us`. Returns false on the timeout.
bool wait_until(const volatile std::uint32_t& reg, std::uint32_t mask, std::uint32_t want,
                std::uint32_t timeout_us) noexcept {
    const std::uint32_t start = hal::micros();
    while ((reg & mask) != want) {
        if (hal::micros() - start > timeout_us) {
            return false;
        }
    }
    return true;
}

// Empties a sending queue (or all of them), or the receive queue. The bit clears itself when it
// is done, a few clock cycles later.
void flush_sending(std::uint32_t which) noexcept {
    (void)wait_until(core()->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL, USB_OTG_GRSTCTL_AHBIDL, 1000);
    core()->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (which << USB_OTG_GRSTCTL_TXFNUM_Pos);
    (void)wait_until(core()->GRSTCTL, USB_OTG_GRSTCTL_TXFFLSH, 0, 1000);
}
void flush_receive() noexcept {
    (void)wait_until(core()->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL, USB_OTG_GRSTCTL_AHBIDL, 1000);
    core()->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
    (void)wait_until(core()->GRSTCTL, USB_OTG_GRSTCTL_RXFFLSH, 0, 1000);
}

// Takes `size` bytes out of the receive queue: all of them, whatever `out` has room for, because
// what is left in the queue would be taken for the next entry.
void take_bytes(std::size_t size, std::span<std::uint8_t> out) noexcept {
    std::uint32_t word = 0;
    for (std::size_t i = 0; i < size; ++i) {
        if ((i % 4) == 0) {
            word = queue(0);
        }
        if (i < out.size()) {
            out[i] = static_cast<std::uint8_t>(word >> (8U * (i % 4)));
        }
    }
}

// Sends one packet on a sending endpoint: says how long it is, lets the endpoint go, and puts
// the bytes in its queue. The queue has room, because the packet before this has gone: callers
// send the next only when told the last was taken.
void send_packet(std::size_t number, std::span<const std::uint8_t> data) noexcept {
    USB_OTG_INEndpointTypeDef* endpoint = in_endpoint(number);
    endpoint->DIEPTSIZ =
        (1U << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | static_cast<std::uint32_t>(data.size());
    if (data.empty()) {
        // An empty packet. Let go in one step, as below, this chip can send a packet of
        // something else in its place (ES0392, 2.25.7, every revision). The cure the sheet
        // gives: hold the endpoint at "not now", wait 20 of the bus clock's cycles, enable it,
        // wait 15 more, and only then let it answer. That is a tenth of a microsecond at this
        // chip's speeds; delay_us(2) is at least one whole one.
        endpoint->DIEPCTL |= USB_OTG_DIEPCTL_SNAK;
        hal::delay_us(2);
        endpoint->DIEPCTL |= USB_OTG_DIEPCTL_EPENA;
        hal::delay_us(2);
        endpoint->DIEPCTL |= USB_OTG_DIEPCTL_CNAK;
        return;
    }
    endpoint->DIEPCTL |= USB_OTG_DIEPCTL_CNAK | USB_OTG_DIEPCTL_EPENA;
    for (std::size_t i = 0; i < data.size(); i += 4) {
        std::uint32_t word = 0;
        for (std::size_t j = 0; j < 4 && i + j < data.size(); ++j) {
            word |= static_cast<std::uint32_t>(data[i + j]) << (8U * j);
        }
        queue(number) = word;
    }
}

// Stops a sending endpoint that still holds a packet nobody took, and empties its queue.
void abandon_sending(std::size_t number) noexcept {
    USB_OTG_INEndpointTypeDef* endpoint = in_endpoint(number);
    if ((endpoint->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0) {
        endpoint->DIEPCTL |= USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_EPDIS;
        (void)wait_until(endpoint->DIEPCTL, USB_OTG_DIEPCTL_EPENA, 0, 1000);
    }
    flush_sending(static_cast<std::uint32_t>(number));
    endpoint->DIEPINT = 0xFFFF'FFFFU; // writing 1s clears what it had to report
}

// ---- The control endpoint -----------------------------------------------------------------

// Makes the control endpoint ready for setup packets, up to three in a row, and for one packet
// of data. It takes setup packets whether or not it is let go; data only if `data_too`.
void expect_on_control(bool data_too) noexcept {
    USB_OTG_OUTEndpointTypeDef* endpoint = out_endpoint(kControl);
    if ((endpoint->DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0) {
        endpoint->DOEPTSIZ = (3U << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                             (1U << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | kUsbPacketSize;
    }
    if (data_too) {
        endpoint->DOEPCTL |= USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA;
    }
}

// Refuses the request: both directions answer "stall" until the next setup packet, at which the
// core lifts it by itself.
void stall_control() noexcept {
    in_endpoint(kControl)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
    out_endpoint(kControl)->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
    g.stage = Stage::Idle;
    expect_on_control(false);
}

void send_next_of_answer() noexcept {
    const std::size_t size = std::min(g.answer.size() - g.answered, kUsbPacketSize);
    send_packet(kControl, g.answer.subspan(g.answered, size));
    g.answered += size;
}

// ---- The port's endpoints ------------------------------------------------------------------

// Sends the next packet of queued bytes, if the endpoint is free and there are any.
void send_queued() noexcept {
    if (!g.control->configured() || g.sending || g.control->halted(proto::kUsbSerialIn)) {
        return;
    }
    if ((in_endpoint(kData)->DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV) < kPacketWords) {
        return;
    }
    std::array<std::uint8_t, kUsbPacketSize> packet{};
    std::size_t size = 0;
    while (size < packet.size() && g.tx.pop(packet[size])) {
        ++size;
    }
    // The computer's read ends at a packet that isn't full. So after a full one with nothing
    // more to send, an empty one says "that was all".
    if (size == 0 && !g.sent_full_packet) {
        return;
    }
    g.sent_full_packet = size == packet.size();
    g.sending = true;
    g.sending_size = size;
    send_packet(kData, std::span{packet}.first(size));
}

// Lets the computer send its next packet, if there is room for a whole one. If there isn't, the
// endpoint answers "not now" and the computer tries again: nothing is lost.
void listen() noexcept {
    if (!g.control->configured() || g.listening || g.control->halted(proto::kUsbSerialOut)) {
        return;
    }
    if (g.rx.capacity() - g.rx.size() < kUsbPacketSize) {
        return;
    }
    USB_OTG_OUTEndpointTypeDef* endpoint = out_endpoint(kData);
    endpoint->DOEPTSIZ = (1U << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | kUsbPacketSize;
    endpoint->DOEPCTL |= USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA;
    g.listening = true;
}

// Takes the port's endpoints away: at a bus reset, and when the computer unconfigures the device.
void close_port() noexcept {
    device()->DAINTMSK &= ~((1U << kData) | (1U << (16U + kData)));
    abandon_sending(kData);
    abandon_sending(kNotify);
    in_endpoint(kData)->DIEPCTL = 0;
    in_endpoint(kNotify)->DIEPCTL = 0;

    USB_OTG_OUTEndpointTypeDef* out = out_endpoint(kData);
    if ((out->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0) {
        out->DOEPCTL |= USB_OTG_DOEPCTL_SNAK | USB_OTG_DOEPCTL_EPDIS;
    }
    out->DOEPCTL = 0;
    out->DOEPINT = 0xFFFF'FFFFU;

    g.sending = false;
    g.sent_full_packet = false;
    g.listening = false;
}

// Gives the port its endpoints: the computer has configured the device. Each starts with packet
// DATA0, answering "not now" until it has something to send or room to receive.
void open_port() noexcept {
    // What was queued for a computer that has gone is not for this one.
    std::uint8_t stale = 0;
    while (g.tx.pop(stale)) {
    }

    in_endpoint(kData)->DIEPCTL =
        USB_OTG_DIEPCTL_USBAEP | (kBulk << USB_OTG_DIEPCTL_EPTYP_Pos) |
        (static_cast<std::uint32_t>(kData) << USB_OTG_DIEPCTL_TXFNUM_Pos) |
        USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_SNAK | kUsbPacketSize;
    in_endpoint(kNotify)->DIEPCTL =
        USB_OTG_DIEPCTL_USBAEP | (kInterrupt << USB_OTG_DIEPCTL_EPTYP_Pos) |
        (static_cast<std::uint32_t>(kNotify) << USB_OTG_DIEPCTL_TXFNUM_Pos) |
        USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_SNAK | proto::kUsbSerialNotifySize;
    out_endpoint(kData)->DOEPCTL = USB_OTG_DOEPCTL_USBAEP | (kBulk << USB_OTG_DOEPCTL_EPTYP_Pos) |
                                   USB_OTG_DOEPCTL_SD0PID_SEVNFRM | USB_OTG_DOEPCTL_SNAK |
                                   kUsbPacketSize;
    device()->DAINTMSK |= (1U << kData) | (1U << (16U + kData));
    listen();
}

// Stalls one of the port's endpoints, or lifts the stall and starts it from DATA0 again.
void set_halt(std::uint8_t address, bool halt) noexcept {
    const std::size_t number = address & 0x7FU;
    if ((address & 0x80U) != 0) {
        USB_OTG_INEndpointTypeDef* endpoint = in_endpoint(number);
        if (halt) {
            endpoint->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
        } else {
            endpoint->DIEPCTL &= ~USB_OTG_DIEPCTL_STALL;
            endpoint->DIEPCTL |= USB_OTG_DIEPCTL_SD0PID_SEVNFRM;
            send_queued();
        }
    } else {
        USB_OTG_OUTEndpointTypeDef* endpoint = out_endpoint(number);
        if (halt) {
            endpoint->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
        } else {
            endpoint->DOEPCTL &= ~USB_OTG_DOEPCTL_STALL;
            endpoint->DOEPCTL |= USB_OTG_DOEPCTL_SD0PID_SEVNFRM;
            listen();
        }
    }
}

// ---- What the interrupt is told ------------------------------------------------------------

// The computer reset the bus: it does so to every device it finds, before anything else. The
// device goes back to address 0, with only its control endpoint.
void on_bus_reset() noexcept {
    g.resets = g.resets + 1;
    g.suspended = false;
    close_port();
    g.control->on_reset();
    g.stage = Stage::Idle;

    device()->DCTL &= ~USB_OTG_DCTL_RWUSIG;
    flush_sending(kAllQueues);
    for (const std::size_t number : {kControl, kData, kNotify}) {
        in_endpoint(number)->DIEPINT = 0xFFFF'FFFFU;
        in_endpoint(number)->DIEPCTL &= ~USB_OTG_DIEPCTL_STALL;
        out_endpoint(number)->DOEPINT = 0xFFFF'FFFFU;
        out_endpoint(number)->DOEPCTL &= ~USB_OTG_DOEPCTL_STALL;
        out_endpoint(number)->DOEPCTL |= USB_OTG_DOEPCTL_SNAK;
    }
    // Interrupts from the control endpoint, both ways: "a transfer finished", and "a setup
    // packet has arrived".
    device()->DAINTMSK = (1U << kControl) | (1U << (16U + kControl));
    device()->DOEPMSK = USB_OTG_DOEPMSK_XFRCM | USB_OTG_DOEPMSK_STUPM;
    device()->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;
    device()->DCFG &= ~USB_OTG_DCFG_DAD;
    expect_on_control(false);
}

// The reset is over and the core knows the bus's speed: the control endpoint's packets are 64
// bytes (0 in this field), and it may answer again.
void on_speed_known() noexcept {
    in_endpoint(kControl)->DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ;
    device()->DCTL |= USB_OTG_DCTL_CGINAK;
}

// One entry of the receive queue.
void on_received() noexcept {
    const std::uint32_t entry = core()->GRXSTSP; // reading it takes it out
    const std::size_t endpoint = entry & USB_OTG_GRXSTSP_EPNUM;
    const std::size_t size = (entry & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
    switch ((entry & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos) {
    case kSetupData:
        take_bytes(size, g.setup);
        break;
    case kOutData: {
        std::array<std::uint8_t, kUsbPacketSize> packet{};
        take_bytes(size, packet);
        const auto bytes = std::span{packet}.first(std::min(size, packet.size()));
        if (endpoint == kControl) {
            if (g.stage == Stage::Receiving) {
                const std::size_t room = g.taken.size() - g.taken_size;
                const std::size_t count = std::min(bytes.size(), room);
                std::copy_n(bytes.begin(), count, g.taken.begin() + g.taken_size);
                g.taken_size += count;
            }
        } else if (endpoint == kData) {
            // There is room: listen() made sure of it before letting the packet in.
            (void)g.rx.push(bytes);
            g.received = g.received + static_cast<std::uint32_t>(bytes.size());
        }
        break;
    }
    default:
        // "That packet is complete" and "that setup is complete": no bytes. Taking the entry is
        // what makes the endpoint's own interrupt come.
        break;
    }
}

// A setup packet: the start of a request, and the end of whatever request was going on.
void on_setup() noexcept {
    g.requests = g.requests + 1;
    g.suspended = false;
    if (g.stage == Stage::Sending || g.stage == Stage::Ending) {
        abandon_sending(kControl);
    }
    const proto::UsbSetup setup = proto::usb_setup(g.setup);
    const UsbSerialControl::Answer answer = g.control->on_setup(setup);

    switch (answer.effect) {
    case UsbSerialControl::Effect::Address:
        // Now, before the request has ended: the core starts using it at the right moment.
        device()->DCFG = (device()->DCFG & ~USB_OTG_DCFG_DAD) |
                         (static_cast<std::uint32_t>(g.control->address()) << USB_OTG_DCFG_DAD_Pos);
        break;
    case UsbSerialControl::Effect::Configuration:
        close_port();
        if (g.control->configured()) {
            open_port();
        }
        break;
    case UsbSerialControl::Effect::Halt:
        set_halt(answer.endpoint, true);
        break;
    case UsbSerialControl::Effect::Resume:
        set_halt(answer.endpoint, false);
        if (answer.also != 0) {
            set_halt(answer.also, false);
        }
        break;
    case UsbSerialControl::Effect::None:
        break;
    }

    switch (answer.reply) {
    case UsbSerialControl::Reply::Send:
        g.stage = Stage::Sending;
        g.answer = answer.data;
        g.answered = 0;
        g.empty_packet_due = proto::usb_needs_empty_packet(answer.data.size(), setup.length);
        // The computer ends the request with an empty packet of its own, and may do so early.
        expect_on_control(true);
        send_next_of_answer();
        break;
    case UsbSerialControl::Reply::Receive:
        g.stage = Stage::Receiving;
        g.taken_size = 0;
        g.expected = std::min(answer.length, g.taken.size());
        expect_on_control(true);
        break;
    case UsbSerialControl::Reply::Done:
        g.stage = Stage::Ending;
        expect_on_control(false);
        send_packet(kControl, {});
        break;
    case UsbSerialControl::Reply::Refuse:
        g.refused = g.refused + 1;
        stall_control();
        break;
    }
}

// The control endpoint took a packet from the computer that wasn't a setup packet.
void on_control_received() noexcept {
    switch (g.stage) {
    case Stage::Receiving:
        if (g.taken_size < g.expected) {
            expect_on_control(true); // more to come
        } else if (g.control->on_data(std::span{g.taken}.first(g.taken_size))) {
            g.stage = Stage::Ending;
            send_packet(kControl, {});
        } else {
            g.refused = g.refused + 1;
            stall_control();
        }
        break;
    case Stage::Sending:
        // The computer's empty packet: it has what it wanted, all of the answer or not.
        if (g.answered < g.answer.size() || g.empty_packet_due) {
            abandon_sending(kControl);
        }
        g.stage = Stage::Idle;
        expect_on_control(false);
        break;
    case Stage::Ending:
    case Stage::Idle:
        break;
    }
}

// The computer took the packet the control endpoint had for it.
void on_control_sent() noexcept {
    switch (g.stage) {
    case Stage::Sending:
        if (g.answered < g.answer.size()) {
            send_next_of_answer();
        } else if (g.empty_packet_due) {
            g.empty_packet_due = false;
            send_packet(kControl, {});
        }
        // Then the computer's empty packet ends it: on_control_received().
        break;
    case Stage::Ending:
        g.stage = Stage::Idle;
        break;
    case Stage::Receiving:
    case Stage::Idle:
        break;
    }
}

void on_out_endpoints() noexcept {
    const std::uint32_t which = (device()->DAINT & device()->DAINTMSK) >> 16U;
    if ((which & (1U << kControl)) != 0) {
        USB_OTG_OUTEndpointTypeDef* endpoint = out_endpoint(kControl);
        const std::uint32_t flags = endpoint->DOEPINT;
        if ((flags & USB_OTG_DOEPINT_XFRC) != 0) {
            endpoint->DOEPINT = USB_OTG_DOEPINT_XFRC;
            // Version 3.10a of the core says "a transfer finished" for a setup packet too, and
            // marks it as one. ST's driver passes those by on that version, and on any other
            // takes every "finished" as a packet's (PCD_EP_OutXfrComplete_int). So does this.
            if (g.core_version == kCore310a && (flags & USB_OTG_DOEPINT_STPKTRX) != 0) {
                endpoint->DOEPINT = USB_OTG_DOEPINT_STPKTRX;
            } else {
                on_control_received();
            }
        }
        if ((flags & USB_OTG_DOEPINT_STUP) != 0) {
            endpoint->DOEPINT = USB_OTG_DOEPINT_STUP;
            if ((endpoint->DOEPINT & USB_OTG_DOEPINT_STPKTRX) != 0) {
                endpoint->DOEPINT = USB_OTG_DOEPINT_STPKTRX;
            }
            on_setup();
        }
        // The rest of what it had to say needs nothing done ("that was the packet that ends a
        // request", "a packet was turned away").
        endpoint->DOEPINT =
            flags & ~(USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_STUP | USB_OTG_DOEPINT_STPKTRX);
    }
    if ((which & (1U << kData)) != 0) {
        USB_OTG_OUTEndpointTypeDef* endpoint = out_endpoint(kData);
        const std::uint32_t flags = endpoint->DOEPINT;
        endpoint->DOEPINT = flags;
        if ((flags & USB_OTG_DOEPINT_XFRC) != 0) {
            g.listening = false;
            listen();
        }
    }
}

void on_in_endpoints() noexcept {
    const std::uint32_t which = device()->DAINT & device()->DAINTMSK;
    if ((which & (1U << kControl)) != 0) {
        USB_OTG_INEndpointTypeDef* endpoint = in_endpoint(kControl);
        const std::uint32_t flags = endpoint->DIEPINT;
        endpoint->DIEPINT = flags;
        if ((flags & USB_OTG_DIEPINT_XFRC) != 0) {
            on_control_sent();
        }
    }
    if ((which & (1U << kData)) != 0) {
        USB_OTG_INEndpointTypeDef* endpoint = in_endpoint(kData);
        const std::uint32_t flags = endpoint->DIEPINT;
        endpoint->DIEPINT = flags;
        if ((flags & USB_OTG_DIEPINT_XFRC) != 0 && g.sending) {
            g.sent = g.sent + static_cast<std::uint32_t>(g.sending_size);
            g.sending = false;
            send_queued();
        }
    }
}

// More interrupts in one millisecond than the bus can give cause for. Full speed carries at most
// 19 full packets a millisecond, and a packet is two or three interrupts.
constexpr std::uint32_t kMostInAMillisecond = 400;

void on_interrupt() noexcept {
    USB_OTG_GlobalTypeDef* usb = core();

    // An interrupt that keeps coming, for something this doesn't know to clear, would leave the
    // main loop no time at all, and the main loop flies the quad. Sooner no USB.
    const std::uint32_t now = hal::millis();
    if (now != g.counted_ms) {
        g.counted_ms = now;
        g.interrupts = 0;
    }
    if (++g.interrupts > kMostInAMillisecond) {
        usb->GINTMSK = 0;
        NVIC_DisableIRQ(OTG_FS_IRQn);
        g.gave_up = true;
        return;
    }

    const std::uint32_t pending = usb->GINTSTS & usb->GINTMSK;
    // Each of these is cleared by writing its bit.
    if ((pending & USB_OTG_GINTSTS_USBRST) != 0) {
        on_bus_reset();
        usb->GINTSTS = USB_OTG_GINTSTS_USBRST;
    }
    if ((pending & USB_OTG_GINTSTS_ENUMDNE) != 0) {
        on_speed_known();
        usb->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
    }
    if ((pending & USB_OTG_GINTSTS_USBSUSP) != 0) {
        g.suspended = (device()->DSTS & USB_OTG_DSTS_SUSPSTS) != 0; // if it is still quiet
        usb->GINTSTS = USB_OTG_GINTSTS_USBSUSP;
    }
    if ((pending & USB_OTG_GINTSTS_WKUINT) != 0) {
        g.suspended = false;
        usb->GINTSTS = USB_OTG_GINTSTS_WKUINT;
    }
    // The receive queue first, a few entries at most: taking an entry is what tells the
    // endpoints below that something finished. This bit is cleared by emptying the queue.
    for (int i = 0; i < 8 && (usb->GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0; ++i) {
        on_received();
    }
    // What was sent before what arrived: a request's last packet out is acknowledged before the
    // packet that ends the request, or the next request, comes in.
    if ((usb->GINTSTS & USB_OTG_GINTSTS_IEPINT) != 0) {
        on_in_endpoints();
    }
    if ((usb->GINTSTS & USB_OTG_GINTSTS_OEPINT) != 0) {
        on_out_endpoints();
    }
}

// The chip's unique number, 96 bits of it, as 24 characters: the device's serial number, which
// lets a computer tell two boards apart and give each the same port name every time.
std::string_view serial_number() noexcept {
    constexpr std::string_view kDigits = "0123456789ABCDEF";
    const auto* id = reinterpret_cast<const std::uint8_t*>(UID_BASE);
    for (std::size_t i = 0; i < 12; ++i) {
        g.serial[2 * i] = kDigits[id[i] >> 4U];
        g.serial[(2 * i) + 1] = kDigits[id[i] & 0xFU];
    }
    return {g.serial.data(), g.serial.size()};
}

} // namespace

extern "C" void OTG_FS_IRQHandler() {
    if (g.started) {
        on_interrupt();
    }
}

namespace hal {

bool UsbSerial::init(const UsbSerialConfig& cfg) noexcept {
    NVIC_DisableIRQ(OTG_FS_IRQn);
    g.started = false;
    g.control.emplace(proto::UsbIdentity{.vendor = cfg.vendor,
                                         .product = cfg.product,
                                         .maker = cfg.maker,
                                         .name = cfg.name,
                                         .serial = serial_number()});

    // The transceiver's 3.3 V: have the chip check it, and wait until it says it is there. On
    // the Lucid the check was off at every start of ours, even straight after the chip's loader
    // had used USB, so this line is what switches it on (docs/firmware/5-lucid-h7.md, step 9).
    PWR->CR3 |= PWR_CR3_USB33DEN;
    if (!wait_until(PWR->CR3, PWR_CR3_USB33RDY, PWR_CR3_USB33RDY, 100'000)) {
        return false;
    }

    // The 48 MHz oscillator, which must be running before USB is given it for a clock, and the
    // CRS to trim it against the marks the computer puts on this bus. The CRS's other settings
    // are right as the chip starts: they are for a mark every millisecond (RM0433, 9.4.6). Until
    // a computer is there the oscillator runs untrimmed, which is close enough to be found by
    // one; when the bus goes quiet the CRS leaves the trim where it was.
    RCC->CR |= RCC_CR_HSI48ON;
    if (!wait_until(RCC->CR, RCC_CR_HSI48RDY, RCC_CR_HSI48RDY, 100'000)) {
        return false;
    }
    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    (void)RCC->APB1HENR;    // the clock needs a moment before the CRS is usable
    CRS->CR &= ~CRS_CR_CEN; // its settings can only be changed while it is stopped
    CRS->CFGR = (CRS->CFGR & ~CRS_CFGR_SYNCSRC) | kMarksFromThisBus;
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
    // USB's clock: 3 is HSI48 (0, the reset value, is none).
    RCC->D2CCIP2R |= RCC_D2CCIP2R_USBSEL_1 | RCC_D2CCIP2R_USBSEL_0;

    // The socket's two data lines, D- and D+: the only pins this core has for them, at the
    // pins' fastest setting, as ST's examples have them.
    gpio_alternate(Pin{Port::A, 11}, 10);
    gpio_alternate(Pin{Port::A, 12}, 10);
    GPIOA->OSPEEDR |= GPIO_OSPEEDR_OSPEED11 | GPIO_OSPEEDR_OSPEED12;

    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
    (void)RCC->AHB1ENR;
    // ST's examples clear this for a program that puts the processor to sleep between
    // interrupts, or USB stops when it does. This firmware never sleeps; the line is here for
    // the day it does.
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;
    // The core as it is after power-on, whatever state it was left in.
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
    // Then nothing, for a while. The core's own 48 MHz clock reaches it some of its cycles
    // after it is switched through, and a reset of the core asked for before then never
    // finishes. The optimised build of this got there within a tenth of a microsecond, and on
    // the Lucid USB then failed to start two times in three, with GRSTCTL's "being reset" bit
    // stuck on; a build without optimisation was slow enough never to see it. ST's driver is
    // slow enough too, and says nothing of it.
    delay_ms(1);

    // The core. Choose the transceiver inside the chip, then reset the core, which the choice
    // needs to take effect; then switch the transceiver on. After the reset the manual asks for
    // three of USB's clock cycles and for the core to say it is idle again (57.14.5).
    USB_OTG_GlobalTypeDef* usb = core();
    if (!wait_until(usb->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL, USB_OTG_GRSTCTL_AHBIDL, 100'000)) {
        return false;
    }
    usb->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
    delay_us(10); // ST's driver pauses here too
    usb->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    if (!wait_until(usb->GRSTCTL, USB_OTG_GRSTCTL_CSRST, 0, 100'000)) {
        return false;
    }
    delay_us(2);
    if (!wait_until(usb->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL, USB_OTG_GRSTCTL_AHBIDL, 100'000)) {
        return false;
    }
    g.core_version = usb->GSNPSID;
    usb->GCCFG |= USB_OTG_GCCFG_PWRDWN; // despite its name, 1 is "on"

    // A device, always: the core can also be the computer's side, and would otherwise decide by
    // a pin this board doesn't wire. The manual gives the change 25 ms to take effect (57.14.4).
    // And how long the core allows between a packet and its answer, in USB's clock cycles: 6,
    // which is ST's driver's number for full speed with the chip's bus clock at 32 MHz or more
    // (USB_SetTurnaroundTime). The manual's one table row, 9, is for the high-speed core.
    usb->GUSBCFG = (usb->GUSBCFG & ~(USB_OTG_GUSBCFG_FHMOD | USB_OTG_GUSBCFG_TRDT)) |
                   USB_OTG_GUSBCFG_FDMOD | (6U << USB_OTG_GUSBCFG_TRDT_Pos);
    delay_ms(25);
    if (!wait_until(usb->GINTSTS, USB_OTG_GINTSTS_CMOD, 0, 200'000)) {
        return false;
    }

    // Off the bus while the rest is set up.
    device()->DCTL |= USB_OTG_DCTL_SDIS;
    // The core would wait for the cable's 5 V on PA9 before joining the bus. The board doesn't
    // wire that (PA9 is a serial port's pin), so: don't look, and take it as there.
    usb->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
    usb->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL;
    clock_gates() = 0;                   // every clock of the core running
    device()->DCFG |= USB_OTG_DCFG_DSPD; // full speed, through the chip's own transceiver

    // The queues, each starting where the one before ends: 272 words in all, of the 952 the
    // core has (its GHWCFG3 says so; the manual says 1024). The endpoints this doesn't use get
    // none.
    for (volatile std::uint32_t& unused : usb->DIEPTXF) {
        unused = 0;
    }
    usb->GRXFSIZ = kReceiveWords;
    usb->DIEPTXF0_HNPTXFSIZ = (kControlWords << 16U) | kReceiveWords;
    usb->DIEPTXF[kData - 1] = (kDataWords << 16U) | (kReceiveWords + kControlWords);
    usb->DIEPTXF[kNotify - 1] =
        (kNotifyWords << 16U) | (kReceiveWords + kControlWords + kDataWords);
    flush_sending(kAllQueues);
    flush_receive();

    // No endpoint interrupts until a bus reset sets them up; of the core's own, these: a bus
    // reset and its end, something in the receive queue, an endpoint with something to say, and
    // the bus going quiet and waking.
    device()->DIEPMSK = 0;
    device()->DOEPMSK = 0;
    device()->DAINTMSK = 0;
    usb->GINTSTS = 0xFFFF'FFFFU;
    usb->GINTMSK = USB_OTG_GINTMSK_USBRST | USB_OTG_GINTMSK_ENUMDNEM | USB_OTG_GINTMSK_RXFLVLM |
                   USB_OTG_GINTMSK_OEPINT | USB_OTG_GINTMSK_IEPINT | USB_OTG_GINTMSK_USBSUSPM |
                   USB_OTG_GINTMSK_WUIM;
    usb->GAHBCFG |= USB_OTG_GAHBCFG_GINT;

    g.stage = Stage::Idle;
    g.sending = false;
    g.sent_full_packet = false;
    g.listening = false;
    g.suspended = false;
    g.interrupts = 0;
    g.gave_up = false;
    g.started = true;
    NVIC_SetPriority(OTG_FS_IRQn, cfg.priority);
    NVIC_EnableIRQ(OTG_FS_IRQn);

    // Onto the bus: this is the moment the computer sees a device plugged in.
    device()->DCTL &= ~USB_OTG_DCTL_SDIS;
    return true;
}

namespace {

// Whether the port can carry bytes, asked from the loop. The interrupt changes configured(), so
// it is read with interrupts off, like everything else the two sides share.
bool ready() noexcept {
    if (!g.started) {
        return false;
    }
    const CriticalSection lock;
    return g.control->configured();
}

} // namespace

std::size_t UsbSerial::write(std::span<const std::uint8_t> bytes) noexcept {
    if (!ready()) {
        g.dropped = g.dropped + static_cast<std::uint32_t>(bytes.size());
        return 0;
    }
    const std::size_t queued = g.tx.push(bytes);
    g.dropped = g.dropped + static_cast<std::uint32_t>(bytes.size() - queued);
    if (queued > 0) {
        const CriticalSection lock;
        send_queued();
    }
    return queued;
}

std::size_t UsbSerial::room() const noexcept {
    if (!ready()) {
        return 0;
    }
    return g.tx.capacity() - g.tx.size();
}

bool UsbSerial::read(std::uint8_t& byte) noexcept {
    if (!g.rx.pop(byte)) {
        return false;
    }
    // If the endpoint stopped listening for want of room, there may be room now.
    if (g.started && !g.listening) {
        const CriticalSection lock;
        listen();
    }
    return true;
}

UsbSerialStatus UsbSerial::status() const noexcept {
    if (!g.started) {
        return {};
    }
    const CriticalSection lock;
    return {.configured = g.control->configured(),
            .gave_up = g.gave_up,
            .suspended = g.suspended,
            .dtr = g.control->dtr(),
            .address = g.control->address(),
            .baud = g.control->line_coding().baud,
            .resets = g.resets,
            .requests = g.requests,
            .refused = g.refused,
            .received = g.received,
            .sent = g.sent,
            .dropped = g.dropped};
}

void UsbSerial::disconnect() noexcept {
    if (!g.started) {
        return;
    }
    NVIC_DisableIRQ(OTG_FS_IRQn);
    g.started = false;
    device()->DCTL |= USB_OTG_DCTL_SDIS;
}

} // namespace hal
