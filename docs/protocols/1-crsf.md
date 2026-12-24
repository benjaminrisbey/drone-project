# CRSF, to and from the receiver

The receiver, a RadioMaster RP3 running ExpressLRS, hears the radio and passes on what it says
over a serial port. The format is CRSF, from TBS's Crossfire radios, which ExpressLRS uses too.
The flight controller listens, and sends back only the battery ([telemetry](#telemetry)).

- **The wire:** a serial port at 420 000 baud, 8 data bits, no parity and 1 stop bit, at 3.3 V.
  The receiver's TX goes to the flight controller's RX, and the flight controller's TX to the
  receiver's RX for the telemetry. On the Lucid H7 that's USART6
  ([pins](../firmware/5-lucid-h7.md#the-pins)).
- **How often:** channels come at about the radio's packet rate, which is set in its
  ExpressLRS menu.

## A frame

| Part | Bytes | Value |
|---|---|---|
| Address | 1 | `0xC8`: the flight controller |
| Length | 1 | How many bytes follow: the type, the payload and the CRC |
| Type | 1 | What's in the payload |
| Payload | length − 2 | The frame's fields |
| CRC | 1 | CRC-8/DVB-S2 (polynomial `0xD5`, starting at 0) over the type and the payload |

A whole frame is at most 64 bytes, so the length is 2 to 62. We read two types and skip the
others:

| Type | What | Payload |
|---|---|---|
| `0x16` | RC channels | 22 bytes: the 16 channels |
| `0x14` | Link statistics | 10 bytes: the signal, and how much of it gets through |

## The channels

Each channel is 11 bits, and the 16 are packed straight after each other into the 22 bytes,
least significant bit first. Channel 1 is the 8 bits of byte 0 with the low 3 bits of byte 1
on top, channel 2 starts at bit 3 of byte 1, and so on. `crsf_unpack_channels()` takes them
apart.

| On the radio | Value | `crsf_to_us()` |
|---|---|---|
| −100 % | 172 | 988 µs |
| Centre | 992 | 1500 µs |
| +100 % | 1811 | 2011 µs |

`crsf_to_us()` turns a value into the length of the servo pulse it stands for,
1500 + (value − 992) × 5/8, the fraction dropped (towards 1500). The radio and Betaflight show channels within a microsecond of that
(their top is 2012 µs, not 2011). From there on, the firmware works in microseconds.

A channels frame with the sticks centred, the throttle down, ARM and MODE at −100 % and the other
channels centred:

```text
C8 18 16 E0 03 1F 2B C0 C7 0A 56 80 0F 7C E0 03 1F F8 C0 07 3E F0 81 0F 7C B2
```

`C8` is the address, `18` says 24 bytes follow, and `16` is RC channels. Then come the 22 bytes
of channels and the CRC, `B2`. Channel 1 is `E0` with the low 3 bits of `03` on top: `0x3E0`,
which is 992.

## Which channel is what

The radio sends the sticks in the order ExpressLRS expects, AETR, then the switches, with ARM
on channel 5 where ExpressLRS wants it. The firmware reads them like this (`ChannelMap` and
`rc_from_channels()`, in `firmware/core/include/fw/rc_mapping.hpp`):

| Channel | What | The firmware reads it as |
|---|---|---|
| 1 | Roll | −1 at 1000 µs to +1 at 2000 µs |
| 2 | Pitch | The same |
| 3 | Throttle | 0 at 1000 µs to 1 at 2000 µs |
| 4 | Yaw | Like roll |
| 5 | ARM | On above 1500 µs |
| 6 | MODE | Angle mode at 1200 µs and below (the switch down), acro above: as Betaflight is set up on our Lucid H7 (`aux 1 1 1 900 1200`). Above 1750 µs also sets a return-to-home flag, which nothing uses yet. A radio that doesn't send it flies angle mode |

Channels 7 to 16 aren't used for flying, and a reading past 1000 or 2000 µs is held there. Roll,
pitch and yaw go on as they are, with no deadband, as Betaflight takes them by default: their
feel is [the rates](../flight-controller/3-settings.md#the-rates), in the flight controller, the
same in the simulator as on the quad. Their signs are on
[Frames, units and signs](../flight-controller/1-conventions.md#sticks).

## Link statistics

The receiver sends these by itself. `crsf_unpack_link_stats()` keeps four of their fields:

| Byte | What | Kept as |
|---|---|---|
| 0, 1 | The signal's strength at antennas 1 and 2 | `uplink_rssi_dbm_neg`: the one in use, as a positive number (70 means −70 dBm) |
| 2 | Link quality: how many of the radio's packets arrive, in % | `uplink_quality` |
| 3 | Signal-to-noise ratio in dB, signed | `uplink_snr_db` |
| 4 | Which antenna is in use | Picks byte 0 or 1 |
| 5 | The RF mode, a number for the packet rate | `rf_mode` |
| 6 to 9 | The radio's transmit power, and how well the radio hears the receiver | Not kept |

The receiver's driver keeps the newest (`CrsfReceiver::link_stats()`), but nothing uses them
yet: the settings page doesn't show link quality.

## When the link counts as lost

When the radio is switched off or out of range, an ExpressLRS receiver stops sending channels:
silence is what a lost link looks like. So the link counts as lost once no good channels frame
has arrived for 250 ms (`fw::LinkWatchdog`, in `firmware/core/`), and the flight controller's
[failsafe](../flight-controller/4-arming-and-failsafe.md#failsafe) takes over. Link statistics
don't keep the link up, and nor do frames with a bad CRC. Until the first channels frame the
link counts as lost, and there are no channels, which the firmware reads as throttle down, ARM
off and angle mode.

## Telemetry

The flight controller sends frames back on the serial port's other wire, and the receiver
passes them on to the radio. Ours sends one, the battery sensor frame (type `0x08`), as
Betaflight does (`telemetry/crsf.c`). After the address `0xC8`, the length (10) and the type, its
payload is, all big-endian:

| Bytes | What | Ours |
|---|---|---|
| 0, 1 | The pack's voltage, in tenths of a volt | The voltage smoothed as Betaflight's is, at 1/3 Hz |
| 2, 3 | The current, in tenths of an amp | 0: the current sensor's scale hasn't been checked |
| 4 to 6 | The mAh drawn | 0, for the same reason |
| 7 | What is left, in % | From the voltage, between 3.3 and 4.3 V a cell |

`crsf_pack_battery()` writes it, and `fw::BatteryGauge` works out the numbers. What is left
goes by the pack's cells, which the board says: `kBatteryCells` in its `board.hpp`, 6 on the
Lucid. On USB alone the pin reads a volt or two, which counts as no pack: 0 %.

A board that says 0 cells has them counted, as Betaflight does by default: the voltage over
4.3 V plus one, once the voltage has settled after the pack goes in. That is only right for a
pack that goes in nearly full. A 6-cell pack plugged in at 21.4 V or less, one already flown,
counts as 5 cells: Bat% then reads 98 where 26 is right, and still 66 with the pack empty. The
other way round, a smaller pack than the board says reads 0 %.

The firmware sends it at most ten times a second, and only just after a frame of channels has
come in, so none goes out while the link is down. EdgeTX shows it as the sensors **RxBt** (the
voltage), **Curr**, **Capa** and **Bat%**, once Telemetry → Discover new has found them. A
low-battery alarm is then set on the radio: our quad has no beeper. Set it on **RxBt**, the
voltage, which is measured and doesn't depend on how many cells anything thinks the pack has:
21.0 V is 3.5 V a cell on 6 cells.

## Not done yet

**More telemetry.** Betaflight also sends the attitude and the flight mode (`ACRO`, `ANGL`,
`!FS!`; disarmed, with `*` after it when ready to arm and `!` when arming is blocked). Ours
sends only the battery.

## Worth knowing

- **The parser finds a frame by its first byte, `0xC8`.** A length below 2 or above 62 means it
  wasn't a frame after all, and the parser starts again from the length byte, in case that's
  the next `0xC8`. After a bad CRC it gives up only that `0xC8`, and looks for the next one in
  the bytes that followed it, so a real frame that began inside the dropped one is still read.
- **That is what keeps it in step at 1000 Hz.** `0xC8` turns up inside frames too. A parser
  that begins at one of those, and gives up every byte the bad CRC covered, can begin at the
  same wrong place in the next frame, and the next. With the sticks held still every frame is
  the same, and at 1000 Hz no pause sets them apart, so no frame was read again until a stick
  moved. Of 200 000 sets of positions tried, with the four sticks anywhere and the switches at
  an end or the middle, 142 held the parser out of step that way (1 in 1400); with all 16
  channels anywhere, 1 in 100; with the sticks centred, none. The unit tests have six such
  sets.
- **A frame whose bytes pause is dropped.** The receiver sends a frame's bytes back to back, so
  a pause of more than 0.5 ms in the middle of one (`kCrsfMaxPauseUs`) means a byte was lost,
  and the parser starts again with the byte after the pause. Counting bytes alone, it would
  finish the frame with the next frame's `0xC8` as its CRC. That passes one time in 256, with
  every channel after the lost byte read 8 bits out: the unit tests have a frame that reads
  full roll, full throttle and ARM off that way. Betaflight checks for the same thing (a
  frame must be whole within 1.75 ms of its first byte). Ours works up to ExpressLRS's
  500 Hz; at 1000 Hz the pause between frames is shorter than 0.5 ms, so a lost byte isn't
  caught there, and the one time in 256 can happen. Each byte is timed by
  the serial port's interrupt as it arrives (`hal::Uart::read`), not when the loop collects
  it: a slow pass of the loop would otherwise look like a pause, and a queue of bytes
  collected in one go would hide one.
- **A frame of a type we don't read still has its CRC checked,** and is then skipped.
- **A channels frame shorter than 22 bytes is ignored,** even with a good CRC: its channels
  aren't used, and it doesn't keep the link up.
- **The serial port's queue holds about 12 ms of bytes at 420 000 baud,** so the loop has to
  collect them at least that often. It collects them every time round.
- **Frames with a bad CRC are counted** (`crc_errors()`), once each: a false start met while
  looking for the next frame after one isn't counted again. So far only the self-test prints
  the count.
