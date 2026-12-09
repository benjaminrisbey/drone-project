import { describe, expect, it } from 'vitest'
import { ByteReader, ByteWriter } from '../../src/link/bytes.ts'

describe('ByteWriter', () => {
  it('writes numbers low byte first', () => {
    expect([...new ByteWriter().u16(0x1234).done()]).toEqual([0x34, 0x12])
    expect([...new ByteWriter().u32(0x12345678).done()]).toEqual([
      0x78, 0x56, 0x34, 0x12,
    ])
  })

  it('writes the largest values whole', () => {
    expect([...new ByteWriter().u8(255).done()]).toEqual([0xff])
    expect([...new ByteWriter().u16(65535).done()]).toEqual([0xff, 0xff])
    expect([...new ByteWriter().u32(4294967295).done()]).toEqual([
      0xff, 0xff, 0xff, 0xff,
    ])
  })

  it('writes a negative number in two’s complement', () => {
    expect([...new ByteWriter().i16(-20).done()]).toEqual([0xec, 0xff])
    expect([...new ByteWriter().i16(-32768).done()]).toEqual([0x00, 0x80])
  })

  it('writes a float as four bytes', () => {
    expect([...new ByteWriter().f32(55).done()]).toEqual([0, 0, 0x5c, 0x42])
  })

  it('writes text as its length, then its characters', () => {
    expect([...new ByteWriter().text('deg').done()]).toEqual([
      3, 0x64, 0x65, 0x67,
    ])
    expect([...new ByteWriter().text('').done()]).toEqual([0])
  })
})

describe('ByteReader', () => {
  it('reads back every kind of field, in order', () => {
    const bytes = new ByteWriter()
      .u8(200)
      .u16(50000)
      .i16(-1234)
      .u32(3000000000)
      .f32(0.5)
      .text('rates.roll.kp')
      .u8(7)
      .done()
    const reader = new ByteReader(bytes)

    expect(reader.u8()).toBe(200)
    expect(reader.u16()).toBe(50000)
    expect(reader.i16()).toBe(-1234)
    expect(reader.u32()).toBe(3000000000)
    expect(reader.f32()).toBe(0.5)
    expect(reader.text()).toBe('rates.roll.kp')
    expect(reader.u8()).toBe(7)
  })

  it('reads a float as the nearest 32-bit one', () => {
    const reader = new ByteReader(new ByteWriter().f32(0.005).done())
    expect(reader.f32()).toBe(Math.fround(0.005))
  })

  it('reads from a piece of a longer array', () => {
    const whole = Uint8Array.from([9, 9, 0x34, 0x12, 9])
    expect(new ByteReader(whole.subarray(2, 4)).u16()).toBe(0x1234)
  })

  it('throws when the data is shorter than the fields', () => {
    expect(() => new ByteReader(Uint8Array.from([1])).u16()).toThrow(RangeError)
    expect(() => new ByteReader(new Uint8Array(0)).u8()).toThrow(RangeError)
  })

  it('throws when text is cut short', () => {
    const cut = Uint8Array.from([5, 0x61, 0x62])
    expect(() => new ByteReader(cut).text()).toThrow(RangeError)
  })
})
