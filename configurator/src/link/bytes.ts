// Reading and writing the fields inside a packet's data. Numbers are little-endian.

/** Reads fields one after another. Reading past the end throws a RangeError. */
export class ByteReader {
  private readonly view: DataView
  private offset = 0

  constructor(bytes: Uint8Array) {
    this.view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength)
  }

  u8(): number {
    return this.view.getUint8(this.skip(1))
  }

  u16(): number {
    return this.view.getUint16(this.skip(2), true)
  }

  i16(): number {
    return this.view.getInt16(this.skip(2), true)
  }

  u32(): number {
    return this.view.getUint32(this.skip(4), true)
  }

  f32(): number {
    return this.view.getFloat32(this.skip(4), true)
  }

  /** A length byte, then that many ASCII characters. */
  text(): string {
    const length = this.u8()
    let text = ''
    for (let i = 0; i < length; i++) text += String.fromCharCode(this.u8())
    return text
  }

  /** Moves past a field and returns where it started. */
  private skip(size: number): number {
    const start = this.offset
    this.offset += size
    return start
  }
}

/** Builds a packet's data field by field. */
export class ByteWriter {
  private readonly bytes: number[] = []

  u8(value: number): this {
    this.bytes.push(value & 0xff)
    return this
  }

  u16(value: number): this {
    return this.u8(value).u8(value >> 8)
  }

  /** A negative number goes out in two's complement, which the same bytes as u16 give. */
  i16(value: number): this {
    return this.u16(value)
  }

  u32(value: number): this {
    return this.u16(value).u16(value >>> 16)
  }

  f32(value: number): this {
    const view = new DataView(new ArrayBuffer(4))
    view.setFloat32(0, value, true)
    for (let i = 0; i < 4; i++) this.u8(view.getUint8(i))
    return this
  }

  /** A length byte, then that many ASCII characters. */
  text(value: string): this {
    this.u8(value.length)
    for (let i = 0; i < value.length; i++) this.u8(value.charCodeAt(i))
    return this
  }

  done(): Uint8Array {
    return Uint8Array.from(this.bytes)
  }
}
