import { describe, expect, it } from 'vitest'
import {
  crc8,
  encodePacket,
  MAX_DATA_BYTES,
  NO_DATA,
  PacketReader,
  type Packet,
} from '../../src/link/msp.ts'
import { examplePacket, packetNames } from '../helpers/packets.ts'

const HELLO_REQUEST: Packet = { direction: '<', message: 0x5000, data: NO_DATA }

function ascii(text: string): Uint8Array {
  return Uint8Array.from(text, (character) => character.charCodeAt(0))
}

function joined(...parts: Uint8Array[]): Uint8Array {
  return Uint8Array.from(parts.flatMap((part) => [...part]))
}

describe('crc8', () => {
  it('gives the published check value for CRC-8/DVB-S2', () => {
    expect(crc8(ascii('123456789'))).toBe(0xbc)
  })

  it('is 0 for no bytes', () => {
    expect(crc8(NO_DATA)).toBe(0)
  })
})

describe('encodePacket', () => {
  it('makes the bytes on the wiki page for asking who is there', () => {
    expect(encodePacket(HELLO_REQUEST)).toEqual(examplePacket('hello request'))
  })

  it('carries up to 128 bytes of data and no more', () => {
    const full = new Uint8Array(MAX_DATA_BYTES).fill(7)
    expect(encodePacket({ ...HELLO_REQUEST, data: full })).toHaveLength(137)

    const tooMuch = new Uint8Array(MAX_DATA_BYTES + 1)
    expect(() => encodePacket({ ...HELLO_REQUEST, data: tooMuch })).toThrow(
      RangeError,
    )
  })
})

describe('PacketReader', () => {
  it.each(packetNames)(
    'reads the example packet "%s", which encodes back to the same bytes',
    (name) => {
      const bytes = examplePacket(name)
      const packets = new PacketReader().read(bytes)

      expect(packets).toHaveLength(1)
      expect(encodePacket(packets[0]!)).toEqual(bytes)
    },
  )

  it('reads the direction, message number and data', () => {
    const [packet] = new PacketReader().read(examplePacket('set refusal'))
    expect(packet).toEqual({ direction: '!', message: 0x5011, data: NO_DATA })

    const [reply] = new PacketReader().read(examplePacket('set reply'))
    expect(reply?.direction).toBe('>')
    expect([...reply!.data]).toEqual([0x03, 0x00, 0x00, 0x00, 0x70, 0x42])
  })

  it('reads a packet that arrives one byte at a time', () => {
    const reader = new PacketReader()
    const bytes = examplePacket('live reply')
    const packets = [...bytes].flatMap((byte) =>
      reader.read(Uint8Array.of(byte)),
    )

    expect(packets).toHaveLength(1)
    expect(packets[0]?.data).toHaveLength(57)
  })

  it('reads several packets that arrive together', () => {
    const together = joined(
      examplePacket('hello reply'),
      examplePacket('set reply'),
      examplePacket('save reply'),
    )
    const packets = new PacketReader().read(together)
    expect(packets.map((packet) => packet.message)).toEqual([
      0x5000, 0x5011, 0x5012,
    ])
  })

  it('reads a packet whose end arrives with the start of the next', () => {
    const reader = new PacketReader()
    const first = examplePacket('hello reply')
    const second = examplePacket('set reply')

    expect(reader.read(first.subarray(0, 10))).toEqual([])
    const packets = reader.read(
      joined(first.subarray(10), second.subarray(0, 4)),
    )
    expect(packets.map((packet) => packet.message)).toEqual([0x5000])
    expect(reader.read(second.subarray(4))).toHaveLength(1)
  })

  it('skips noise before and between packets', () => {
    const noisy = joined(
      ascii('boot ok\r\n'),
      examplePacket('hello reply'),
      Uint8Array.of(0x00, 0xff, 0x24, 0x24, 0x58),
      examplePacket('set reply'),
    )
    const packets = new PacketReader().read(noisy)
    expect(packets.map((packet) => packet.message)).toEqual([0x5000, 0x5011])
  })

  it('drops a packet with a wrong checksum and still reads the next', () => {
    const damaged = examplePacket('hello reply').slice()
    damaged[12] = damaged[12]! ^ 0x01
    const packets = new PacketReader().read(
      joined(damaged, examplePacket('set reply')),
    )
    expect(packets.map((packet) => packet.message)).toEqual([0x5011])
  })

  it('drops a packet that claims more than 128 bytes of data', () => {
    // A header for message 0x5000 with a size of 129.
    const tooLong = Uint8Array.of(0x24, 0x58, 0x3e, 0, 0x00, 0x50, 129, 0)
    const packets = new PacketReader().read(
      joined(tooLong, examplePacket('set reply')),
    )
    expect(packets.map((packet) => packet.message)).toEqual([0x5011])
  })

  it('drops a packet whose direction is none of the three', () => {
    const odd = examplePacket('hello request').slice()
    odd[2] = 0x3f // "?"
    expect(new PacketReader().read(odd)).toEqual([])
  })

  it('drops a packet that starts $M, as the older MSP version does', () => {
    const older = examplePacket('hello request').slice()
    older[1] = 0x4d // "M"
    expect(new PacketReader().read(older)).toEqual([])
  })

  it('waits for the rest of a packet', () => {
    const reader = new PacketReader()
    const bytes = examplePacket('setting reply')

    expect(reader.read(bytes.subarray(0, 8))).toEqual([])
    expect(reader.read(bytes.subarray(8, -1))).toEqual([])
    expect(reader.read(bytes.subarray(-1))).toHaveLength(1)
  })
})
