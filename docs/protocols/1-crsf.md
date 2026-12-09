# CRSF, from the receiver

The receiver, a RadioMaster RP3 running ExpressLRS, hears the radio and passes on what it says
over a serial port. The format is CRSF, from TBS's Crossfire radios, which ExpressLRS uses too.
The flight controller only listens.

- **The wire:** a serial port at 420 000 baud, 8 data bits, no parity and 1 stop bit, at 3.3 V.
  The receiver's TX goes to the flight controller's RX. On the Nucleo that's USART1
  ([wiring](../firmware/4-the-nucleo.md#wiring)).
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
| 6 | MODE | Acro below 1250 µs, angle mode above. Above 1750 µs also sets a return-to-home flag, which nothing uses yet |

Channels 7 to 16 aren't used for flying, and a reading past 1000 or 2000 µs is held there. Roll,
pitch and yaw then get the simulator's deadband and expo
([the caller's jobs](../flight-controller/2-using-it.md#the-callers-jobs)), so the quad feels
the same on the bench as in the simulator. Their signs are on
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
link counts as lost, and every channel reads 1500 µs.

## Not done yet

**Telemetry to the radio.** CRSF lets the flight controller send frames back on the serial
port's other wire, such as the battery's voltage, the attitude and the flight mode, and the
receiver passes them on to the radio's screen. Ours sends nothing yet.

## Worth knowing

- **The parser finds a frame by its first byte, `0xC8`.** A length below 2 or above 62 means it
  wasn't a frame after all, and the parser starts again from the length byte, in case that's
  the next `0xC8`. After a bad CRC it carries on from the byte after the dropped frame. It
  doesn't look back, so a real frame that began inside the dropped one is lost too.
- **A frame of a type we don't read still has its CRC checked,** and is then skipped.
- **A channels frame shorter than 22 bytes is ignored,** even with a good CRC: its channels
  aren't used, and it doesn't keep the link up.
- **The serial port's queue holds about 12 ms of bytes at 420 000 baud,** so the loop has to
  collect them at least that often. It collects them every time round.
- **Frames with a bad CRC are counted** (`crc_errors()`). So far only the self-test prints the
  count.
