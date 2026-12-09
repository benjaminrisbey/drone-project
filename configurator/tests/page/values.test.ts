import { describe, expect, it } from 'vitest'
import type { Setting } from '../../src/link/messages.ts'
import { readTyped, showValue, showWithUnit } from '../../src/page/values.ts'

const f32 = Math.fround

const TILT: Setting = {
  index: 3,
  name: 'angle.max_tilt_deg',
  unit: 'deg',
  value: 55,
  lowest: 10,
  highest: 80,
  default: 55,
}

const GAIN: Setting = {
  index: 4,
  name: 'rates.roll.kp',
  unit: '',
  value: f32(0.005),
  lowest: 0,
  highest: f32(0.05),
  default: f32(0.005),
}

describe('showValue', () => {
  it.each([
    [f32(0.005), '0.005'],
    [f32(0.00006), '0.00006'],
    [f32(0.00015), '0.00015'],
    [f32(0.1), '0.1'],
    [f32(16.8), '16.8'],
    [55, '55'],
    [670, '670'],
    [0, '0'],
    [-2.5, '-2.5'],
    [16777216, '16777216'],
    [f32(1 / 3), '0.33333334'],
  ])('shows %f as %s', (value, text) => {
    expect(showValue(value)).toBe(text)
  })

  it('always gives text that reads back as exactly the same value', () => {
    for (let i = 1; i <= 2000; i++) {
      const value = f32((i * 0.0137) ** 3 - 40)
      expect(f32(Number(showValue(value)))).toBe(value)
    }
  })
})

describe('showWithUnit', () => {
  it('puts the unit after the value, when there is one', () => {
    expect(showWithUnit(55, 'deg')).toBe('55 deg')
    expect(showWithUnit(f32(0.005), '')).toBe('0.005')
  })
})

describe('readTyped', () => {
  it('reads the value the flight controller holds as no change', () => {
    expect(readTyped(TILT, '55')).toEqual({ kind: 'same' })
    expect(readTyped(TILT, '55.0')).toEqual({ kind: 'same' })
    expect(readTyped(GAIN, '0.005')).toEqual({ kind: 'same' })
  })

  it('reads another number as a change, as the 32-bit float it will be sent as', () => {
    expect(readTyped(TILT, '60')).toEqual({ kind: 'change', value: 60 })
    expect(readTyped(TILT, ' 62.5 ')).toEqual({ kind: 'change', value: 62.5 })
    expect(readTyped(GAIN, '0.006')).toEqual({
      kind: 'change',
      value: f32(0.006),
    })
    expect(readTyped(TILT, '1e1')).toEqual({ kind: 'change', value: 10 })
  })

  it('accepts the limits themselves', () => {
    expect(readTyped(TILT, '10')).toEqual({ kind: 'change', value: 10 })
    expect(readTyped(TILT, '80')).toEqual({ kind: 'change', value: 80 })
    expect(readTyped(GAIN, '0.05')).toEqual({
      kind: 'change',
      value: f32(0.05),
    })
  })

  it.each(['', '   ', 'abc', '5 5', '1,5'])(
    'reads "%s" as not a number',
    (text) => {
      expect(readTyped(TILT, text)).toEqual({
        kind: 'invalid',
        problem: 'not a number',
      })
    },
  )

  it.each(['9.99', '80.01', '-55', 'Infinity'])(
    'reads %s as outside the limits, and names them',
    (text) => {
      expect(readTyped(TILT, text)).toEqual({
        kind: 'invalid',
        problem: 'must be 10 to 80',
      })
    },
  )

  it('names the limits as they are shown, not as 32-bit floats print', () => {
    expect(readTyped(GAIN, '1')).toEqual({
      kind: 'invalid',
      problem: 'must be 0 to 0.05',
    })
  })
})
