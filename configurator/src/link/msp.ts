// MSP version 2 packets, as laid out on the wiki's "The settings link" page.

export type Direction = '<' | '>' | '!'

export interface Packet {
  /** '<' a request, '>' its reply, '!' a refusal. */
  direction: Direction
  /** The message's number. */
  message: number
  data: Uint8Array
}

/** The most data one packet may carry. */
export const MAX_DATA_BYTES = 128

/** For a message that carries nothing. */
export const NO_DATA: Uint8Array = new Uint8Array(0)

const DOLLAR = 0x24
const LETTER_X = 0x58
/** The start, direction, flag, message and size come before the data. */
const HEADER_BYTES = 8
/** The checksum covers everything after the direction. */
const CHECKSUM_FROM = 3

/** CRC-8/DVB-S2: polynomial 0xD5, starting at 0. */
export function crc8(bytes: Uint8Array): number {
  let crc = 0
  for (const byte of bytes) {
    crc ^= byte
    for (let bit = 0; bit < 8; bit++) {
      const shifted = (crc << 1) & 0xff
      crc = crc & 0x80 ? shifted ^ 0xd5 : shifted
    }
  }
  return crc
}

/** The packet as the bytes that go down the wire. */
export function encodePacket(packet: Packet): Uint8Array {
  const { direction, message, data } = packet
  if (data.length > MAX_DATA_BYTES) {
    throw new RangeError(`a packet carries at most ${MAX_DATA_BYTES} bytes`)
  }
  const bytes = new Uint8Array(HEADER_BYTES + data.length + 1)
  const view = new DataView(bytes.buffer)
  view.setUint8(0, DOLLAR)
  view.setUint8(1, LETTER_X)
  view.setUint8(2, direction.charCodeAt(0))
  view.setUint8(3, 0) // the flag
  view.setUint16(4, message, true)
  view.setUint16(6, data.length, true)
  bytes.set(data, HEADER_BYTES)
  view.setUint8(bytes.length - 1, crc8(bytes.subarray(CHECKSUM_FROM, -1)))
  return bytes
}

/**
 * Finds the packets in bytes that arrive in pieces. Anything that isn't part of a good packet
 * is skipped: noise, a wrong checksum, or a size over the limit.
 */
export class PacketReader {
  /** Bytes that have arrived and aren't a whole packet yet. */
  private waiting: Uint8Array = NO_DATA

  /** Takes the next bytes to arrive and returns the packets they complete. */
  read(bytes: Uint8Array): Packet[] {
    this.waiting = joined(this.waiting, bytes)
    const packets: Packet[] = []
    while (this.waiting.length > 0) {
      const found = packetAtStart(this.waiting)
      if (found === 'incomplete') break
      if (found === 'not a packet') {
        // Look again from the next byte.
        this.waiting = this.waiting.subarray(1)
        continue
      }
      packets.push(found)
      this.waiting = this.waiting.subarray(HEADER_BYTES + found.data.length + 1)
    }
    return packets
  }
}

/** The packet these bytes begin with, if they do begin with one and all of it has arrived. */
function packetAtStart(
  bytes: Uint8Array,
): Packet | 'incomplete' | 'not a packet' {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength)
  if (view.getUint8(0) !== DOLLAR) return 'not a packet'
  if (bytes.length < HEADER_BYTES) return 'incomplete'

  const direction = String.fromCharCode(view.getUint8(2))
  const size = view.getUint16(6, true)
  if (
    view.getUint8(1) !== LETTER_X ||
    !isDirection(direction) ||
    size > MAX_DATA_BYTES
  ) {
    return 'not a packet'
  }
  const end = HEADER_BYTES + size
  if (bytes.length < end + 1) return 'incomplete'
  if (crc8(bytes.subarray(CHECKSUM_FROM, end)) !== view.getUint8(end)) {
    return 'not a packet'
  }
  return {
    direction,
    message: view.getUint16(4, true),
    data: bytes.slice(HEADER_BYTES, end),
  }
}

function isDirection(text: string): text is Direction {
  return text === '<' || text === '>' || text === '!'
}

function joined(first: Uint8Array, second: Uint8Array): Uint8Array {
  const both = new Uint8Array(first.length + second.length)
  both.set(first)
  both.set(second, first.length)
  return both
}
