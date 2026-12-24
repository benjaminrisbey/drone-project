# MSP, with the settings page

MSP, the MultiWii Serial Protocol, is how Betaflight talks to its app. We use its version 2
packets for [the settings link](../firmware/3-settings-link.md), with messages of our own. That
page has the packet's parts, the rules and the messages. This one is about the code that writes
and reads the packets: `msp.hpp`, and the settings page's copy of it.

## A packet, byte by byte

SET, asking for setting 3 to be 60, as it is in the example packets both sides test against
(`firmware/tests/settings_link/packets.txt`):

```text
24 58 3C 00 11 50 06 00 03 00 00 00 70 42 B6
```

| Bytes | Value | What |
|---|---|---|
| `24 58` | `$X` | A version 2 packet starts |
| `3C` | `<` | A request |
| `00` | 0 | The flag, always 0 |
| `11 50` | `0x5011` | The message: SET |
| `06 00` | 6 | Six bytes of data follow |
| `03 00` | 3 | Setting 3, a `u16` |
| `00 00 70 42` | 60.0 | The value, an `f32` |
| `B6` | | The checksum: CRC-8/DVB-S2 from the flag to the end of the data |

Numbers go least significant byte first, so `0x5011` is sent as `11 50`.

## Writing one

The firmware answers every request in `SettingsLink::handle()`, in `firmware/core/`. It writes
the reply's fields with a `ByteWriter`, then wraps them in a packet: a reply if everything fitted
and went well, a refusal with no data if not. The reply to the SET above, cut down:

```cpp
std::array<std::uint8_t, proto::kMspMaxData> data{};
proto::ByteWriter reply{data};
reply.u16(3);     // which setting
reply.f32(60.0F); // the value kept
const bool ok = reply.ok();
const std::size_t size =
    proto::msp_encode(ok ? proto::MspDirection::Reply : proto::MspDirection::Refusal, 0x5011,
                      ok ? reply.written() : std::span<const std::uint8_t>{}, out);
```

`msp_encode()` returns the packet's size. It returns 0, and writes nothing, if the data is over
128 bytes or `out` is too small: `kMspMaxPacket`, 137 bytes, holds the largest packet.

## Reading them

`MspParser` takes the bytes one at a time, as [both parsers](index.md#reading-a-stream-of-bytes)
do, and works through a packet's parts in order:

1. **`$`.** Anything before it is skipped.
2. **`X`, then the direction:** `<`, `>` or `!`. After any other byte it waits for a `$` again,
   which that byte may be.
3. **The flag, the message and the size,** 5 bytes. A size over 128 drops the packet.
4. **The data,** worked into the checksum as it arrives.
5. **The checksum.** If it's right, `push()` returns true, and `packet()` holds the direction,
   the message and the data. If it's wrong, the packet is dropped.

A size over 128 or a wrong checksum adds one to `errors()`; junk between packets doesn't. The
parser doesn't look back: after a dropped packet it waits for the next `$`, so a packet that
started inside the dropped one is lost too. A request that's lost gets no answer, and the
settings page asks again ([the rules](../firmware/3-settings-link.md#rules)).

## The settings page's side

`configurator/src/link/msp.ts` does the same in TypeScript, with `encodePacket()` and
`PacketReader`. What differs:

- **`encodePacket()` throws** for data over 128 bytes, where `msp_encode()` returns 0.
- **`PacketReader` looks back.** It takes bytes in whatever pieces the serial port hands over
  and returns the packets they complete, and after a broken packet it tries again from the
  byte after that packet's `$`.
- **`PacketReader` counts nothing:** there's no `errors()`.
- **Each request starts a new `PacketReader`** (`link.ts`), so half a packet left over from an
  earlier answer can't swallow this one's.

Both sides check the same example packets, and a script runs one against the other: see
[Testing both sides](../firmware/3-settings-link.md#testing-both-sides).

## Worth knowing

- **Version 1 packets get no answer.** Version 1 starts `$M`, with a 1-byte message number and
  an XOR checksum. Our message numbers, from `0x5000`, need version 2's two bytes, and its CRC
  catches mistakes an XOR misses. Neither side reads version 1, so a tool that only speaks it
  hears nothing back.
- **The flag byte is never checked.** We always send 0, but neither side's reader looks at it,
  so a packet with another flag is read like any other.
- **The checksum leaves out the direction,** so a request and a reply with the same message and
  data end in the same byte: compare `set request` and `set reply` in `packets.txt`.
- **At most 128 bytes of data,** on both sides (`kMspMaxData`, and `MAX_DATA_BYTES` in
  `msp.ts`). The longest message so far is LOG_READ's reply, 124 bytes: where in the log it is
  from, then 120 bytes of the log. LIVE with 16 channels is 83.
