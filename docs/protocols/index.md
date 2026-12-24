# How the protocols work

Besides its IMU, the flight controller has three links: the radio receiver, the ESC that turns
the motors, and the settings page. Each has its own format on the wire, and `protocols/` turns
those bytes into numbers and numbers into bytes. It has no hardware code in it, so the same
files run in the unit tests on the PC and in the firmware. The firmware's own code only moves
the bytes, with its serial ports, timers and DMA.

The code is in
[`protocols/`](https://github.com/benjaminrisbey/drone-project/tree/main/protocols), with its
headers in `include/proto/`.

## The links

```mermaid
flowchart LR
    radio["Radio"] -->|"ExpressLRS, 2.4 GHz"| receiver["Receiver"]
    receiver <-->|"CRSF, 420 000 baud"| fc["Flight controller"]
    fc -->|"DShot600, a wire for each motor"| esc["ESC"]
    fc -->|"Blackbox, a file a flight"| card["microSD card"]
    esc --> motors["4 motors"]
    page["Settings page"] <-->|"MSP, over USB"| fc
```

| Protocol | Between | Carries | Whose it is |
|---|---|---|---|
| [CRSF](1-crsf.md) | Receiver ↔ flight controller | The radio's 16 channels and how good the link is; back to the radio, the battery | TBS's, from their Crossfire radios. ExpressLRS uses it too |
| [DShot](2-dshot.md) | Flight controller → ESC | Each motor's throttle, every step | Every FPV ESC reads it |
| [MSP](3-msp.md) | Settings page ↔ flight controller | Settings, live readings, the fault report, the motor test and the flight logs | The packets Betaflight and INAV use, with messages of our own |
| [Blackbox](4-blackbox.md) | Flight controller → microSD card | The flight log: every control step from arming to disarming | Betaflight's, which Blackbox Explorer opens |

The receiver and the ESC fix CRSF and DShot, so our code follows them to the bit. MSP is the one
we partly define: the packets are the ones Betaflight uses, and the messages in them are ours,
listed on [The settings link](../firmware/3-settings-link.md).

## What's in it

| Header | What it holds |
|---|---|
| `crsf.hpp` | `CrsfParser`, which finds the receiver's frames in its bytes, and the functions that unpack their channels and link statistics, and pack the battery telemetry |
| `dshot.hpp` | `dshot_throttle()` and `dshot_frame()`, which make a motor's frame, and the timer counts and pulse widths that send it |
| `msp.hpp` | `msp_encode()`, which writes a packet, and `MspParser`, which finds packets in bytes |
| `blackbox.hpp` | `BlackboxHeader`, which writes a flight log's header lines, and `BlackboxEncoder`, which writes its frames |
| `crc.hpp` | The checksums: CRC-8/DVB-S2, which CRSF and MSP share, and CRC-32, which guards the settings in flash |
| `bytes.hpp` | `ByteWriter` and `ByteReader`: numbers into and out of a message's data, and text into it. The settings' record in flash uses them too |
| `ring_buffer.hpp` | `RingBuffer`, the queue between a serial port's interrupt handler and the loop |
| `usb_serial.hpp` | `UsbSerialControl`: what a USB serial port answers the computer it's plugged into (who it is, what it can do, its settings), for the Lucid's USB socket. The chip's driver does the sending |

## Reading a stream of bytes

A serial port hands over bytes, not frames. Listening can start halfway through a frame, a byte
can be lost, and noise can look like anything. So both parsers work the same way:

- **One byte at a time.** `push(byte)` returns true when the byte completes a good frame, so a
  frame can arrive in any number of pieces. CRSF's takes the time too, `push(byte, now_us)`, to
  notice a frame that lost a byte ([why](1-crsf.md#worth-knowing)).
- **They find the start themselves.** Bytes before a frame's start are skipped, and so is a
  frame with a wrong checksum or a size that can't be right.
- **The frame points into the parser.** `frame()` and `packet()` hold the last good one only
  until the next `push`: use it, or copy it, first.
- **They count what fails its checksum:** `crc_errors()` for CRSF, and `errors()` for MSP,
  which counts sizes over 128 as well.

The receiver's driver, `firmware/devices/crsf_receiver.cpp`, is the whole pattern:

```cpp
std::uint8_t byte = 0;
std::uint32_t arrived_us = 0;
while (uart_.read(byte, arrived_us)) {
    // Timed as it arrived, not as it is read here: the parser drops a frame whose bytes pause.
    if (!parser_.push(byte, arrived_us)) {
        continue;
    }
    const proto::CrsfFrame& frame = parser_.frame();
    // Use frame.type and frame.payload here, before the next push.
}
```

## Worth knowing

- **It runs on the microcontroller:** no heap, no exceptions, and every buffer a fixed size. A
  frame too big for its buffer is dropped, never written past the end.
- **`RingBuffer` is for one writer and one reader,** such as a serial port's interrupt handler
  and the loop. Neither side waits or turns interrupts off. Two writers, such as two interrupt
  handlers, would break it.
- **`ByteWriter` and `ByteReader` never go past the end of their buffer.** Once something
  doesn't fit, or the data runs out, `ok()` turns false and stays false, so one check after the
  last field covers the whole message.

## How far it's been checked

- **CRSF:** the unit tests, and the Lucid's
  [self-test](../firmware/5-lucid-h7.md#step-2-the-self-test-over-usb), where the receiver's
  port hears bytes it sends itself at 420 000 baud. And with the real receiver, on the bench
  before the Lucid, on 9 December 2026: an RP3 on ExpressLRS 3.6.4 (LBT), bound to the Boxer. The link was up while
  the radio was on and down when it was switched off, the sticks gave about 990 to 2011 µs on
  channels 1 to 4, and the ARM and mode switches moved channels 5 and 6 (the mode switch's three
  positions: 1000, 1503, 2000).
- **DShot:** the unit tests, and the self-test, which reads a frame back from the pins slowed
  down, then times thousands of frames at full speed. And on the Lucid H7, a powered ESC has
  armed on the firmware's "stop" frames ([how](../firmware/5-lucid-h7.md#with-a-battery)).
- **MSP:** the unit tests, the settings page's tests on the same example packets, and the
  settings page talking to the Lucid H7 over its own USB socket.
- **Blackbox:** the unit tests; a simulated flight decoded by Betaflight's `blackbox_decode`
  (`scripts/check-flight-log.sh`); and logs from the Lucid H7 on the bench, downloaded over USB
  and decoded the same way, every frame read
  ([how](../firmware/5-lucid-h7.md#the-flight-log-runaway-and-beacon)).

## Changing it

- **Keep to the rules for code that runs on the microcontroller** in
  [CONTRIBUTING](https://github.com/benjaminrisbey/drone-project/blob/main/CONTRIBUTING.md#code-style).
- **No hardware code here.** Registers, interrupts and DMA go in `firmware/`. What they send or
  receive is worked out here, where a unit test can check it.
- **Test against bytes worked out by hand,** or taken from the specification, not only against
  what our own code writes: a mistake made on both sides passes a round trip. The DShot tests
  show their working in comments.
- **A change to MSP changes the settings page too.** Start on
  [The settings link](../firmware/3-settings-link.md), and change both sides together, as
  [the settings page's own page](../configurator/index.md#changing-it) says.
- **If your change makes a page here wrong,** fix the page in the same pull request.

The tests are in `protocols/tests/`, a file for each header (`bytes.hpp` and `ring_buffer.hpp`
share one). After
[building](https://github.com/benjaminrisbey/drone-project#building-and-testing), run them from
the repository's top folder, all of them or one file's:

```bash
build/host-debug/tests/protocols_tests
build/host-debug/tests/protocols_tests -# "[#test_crsf]"
```

`-#` tags each test with the name of its file. `ctest --preset host-debug` runs them with every
other test, as CI does.

## The pages

- **[CRSF, to and from the receiver](1-crsf.md):** the frames, the channels, when the link
  counts as lost, and the battery telemetry.
- **[DShot, to the ESC](2-dshot.md):** a frame, its pulses, four motors at once, and why an
  armed motor never gets a 0.
- **[MSP, with the settings page](3-msp.md):** writing and reading the packets.
- **[Blackbox, onto the card](4-blackbox.md):** Betaflight's log format, as ours writes it.
