// Setting values as text: how the page shows a value, and what it makes of one typed in.

import type { Setting } from '../link/messages.ts'

/** A setting and the new value typed for it. */
export interface Change {
  setting: Setting
  value: number
}

/** What the text in a setting's box means. */
type Typed =
  | { kind: 'same' }
  | { kind: 'change'; value: number }
  | { kind: 'invalid'; problem: string }

/**
 * The shortest text that gives back exactly this value. Settings travel as 32-bit floats, so
 * 0.005 comes back as 0.004999999888241291, and this shows it as 0.005 again.
 */
export function showValue(value: number): string {
  for (let digits = 1; digits <= 9; digits++) {
    const text = String(Number(value.toPrecision(digits)))
    if (Math.fround(Number(text)) === value) return text
  }
  return String(value)
}

/** A value with its unit, such as "55 deg". */
export function showWithUnit(value: number, unit: string): string {
  return unit === '' ? showValue(value) : `${showValue(value)} ${unit}`
}

/** Reads the text typed for a setting: no change, a new value, or something that can't be sent. */
export function readTyped(setting: Setting, text: string): Typed {
  const value = Math.fround(Number(text))
  if (text.trim() === '' || Number.isNaN(value)) {
    return { kind: 'invalid', problem: 'not a number' }
  }
  if (value < setting.lowest || value > setting.highest) {
    const lowest = showValue(setting.lowest)
    const highest = showValue(setting.highest)
    return { kind: 'invalid', problem: `must be ${lowest} to ${highest}` }
  }
  return value === setting.value ? { kind: 'same' } : { kind: 'change', value }
}
