// @vitest-environment jsdom
import { beforeEach, describe, expect, it } from 'vitest'
import type { Setting } from '../../src/link/messages.ts'
import {
  buildSettingsForm,
  inputFor,
  readForm,
  showValues,
} from '../../src/page/settings-form.ts'

const f32 = Math.fround

function setting(
  index: number,
  name: string,
  unit: string,
  [lowest, highest]: [number, number],
  value: number,
): Setting {
  return {
    index,
    name,
    unit,
    value: f32(value),
    lowest: f32(lowest),
    highest: f32(highest),
    default: f32(value),
  }
}

const CUTOFF = setting(0, 'gyro_cutoff_hz', 'Hz', [0, 500], 60)
const ROLL_KP = setting(1, 'rates.roll.kp', '', [0, 0.05], 0.005)
const ROLL_KI = setting(2, 'rates.roll.ki', '', [0, 0.05], 0.003)
const TILT = setting(3, 'angle.max_tilt_deg', 'deg', [10, 80], 55)
const SETTINGS = [CUTOFF, ROLL_KP, ROLL_KI, TILT]
/** One that can be below zero, for the tests that build their own form with it. */
const TRIM = setting(4, 'angle.trim_roll_deg', 'deg', [-10, 10], 0)

let groups: HTMLElement

beforeEach(() => {
  groups = document.createElement('fieldset')
  document.body.replaceChildren(groups)
  buildSettingsForm(groups, SETTINGS)
})

function type(setting: Setting, text: string): void {
  inputFor(groups, setting).value = text
}

function rowOf(setting: Setting): HTMLElement {
  return inputFor(groups, setting).parentElement!
}

describe('buildSettingsForm', () => {
  it('makes a group for each start of a name, in the order they first come', () => {
    const legends = [...groups.querySelectorAll('legend')]
    expect(legends.map((legend) => legend.textContent)).toEqual([
      'general',
      'rates.roll',
      'angle',
    ])
  })

  it('puts the settings that share a group together', () => {
    const rollGroup = groups.querySelectorAll('fieldset')[1]!
    const names = [...rollGroup.querySelectorAll('input')].map(
      (input) => input.name,
    )
    expect(names).toEqual(['rates.roll.kp', 'rates.roll.ki'])
  })

  it('labels each box with the end of the name', () => {
    const input = inputFor(groups, ROLL_KP)
    const label = groups.querySelector(`label[for="${input.id}"]`)
    expect(label?.textContent).toBe('kp')
    expect(rowOf(CUTOFF).querySelector('label')?.textContent).toBe(
      'gyro_cutoff_hz',
    )
  })

  it('makes a box holding the value', () => {
    expect(inputFor(groups, ROLL_KP).value).toBe('0.005')
    expect(inputFor(groups, TILT).value).toBe('55')
  })

  // A number box steps by 1 at an arrow key or a turn of the mouse wheel, and stops at its
  // limits: one press took a gain of 0.00144 to 0, as a change to send. jsdom doesn't step, so
  // what is tested is that the box is of a kind that can't.
  it('makes it a text box, with nothing for a browser to step by or stop at', () => {
    buildSettingsForm(groups, [...SETTINGS, TRIM])
    for (const setting of [...SETTINGS, TRIM]) {
      const input = inputFor(groups, setting)
      expect(input.type).toBe('text')
      for (const attribute of ['min', 'max', 'step']) {
        expect(input.hasAttribute(attribute)).toBe(false)
      }
    }
  })

  it('asks a phone for its number pad, but not where a minus sign is needed', () => {
    buildSettingsForm(groups, [...SETTINGS, TRIM])
    expect(inputFor(groups, ROLL_KP).getAttribute('inputmode')).toBe('decimal')
    expect(inputFor(groups, TILT).getAttribute('inputmode')).toBe('decimal')
    expect(inputFor(groups, TRIM).getAttribute('inputmode')).toBe('text')
  })

  it('keeps the browser from offering or correcting what is typed', () => {
    const input = inputFor(groups, ROLL_KP)
    expect(input.getAttribute('autocomplete')).toBe('off')
    expect(input.getAttribute('spellcheck')).toBe('false')
  })

  it('says the limits, unit and default beside the box', () => {
    expect(rowOf(TILT).querySelector('.facts')?.textContent).toBe(
      '10 to 80 deg, default 55',
    )
    expect(rowOf(ROLL_KP).querySelector('.facts')?.textContent).toBe(
      '0 to 0.05, default 0.005',
    )
    buildSettingsForm(groups, [TRIM])
    expect(rowOf(TRIM).querySelector('.facts')?.textContent).toBe(
      '-10 to 10 deg, default 0',
    )
  })

  it('ties the box to its facts and its problem, for screen readers', () => {
    const input = inputFor(groups, TILT)
    const ids = input.getAttribute('aria-describedby')!.split(' ')
    expect(ids).toHaveLength(2)
    for (const id of ids)
      expect(rowOf(TILT).querySelector(`#${id}`)).not.toBeNull()
  })

  it('replaces what was there when built again', () => {
    buildSettingsForm(groups, [TILT])
    expect(groups.querySelectorAll('input')).toHaveLength(1)
    expect(groups.querySelectorAll('fieldset')).toHaveLength(1)
  })
})

describe('inputFor', () => {
  it('throws for a setting the form has no box for', () => {
    const missing = setting(9, 'not.there', '', [0, 1], 0)
    expect(() => inputFor(groups, missing)).toThrow('not.there')
  })
})

describe('readForm', () => {
  it('reads no changes from a form nobody has typed in', () => {
    expect(readForm(groups, SETTINGS)).toEqual({ changes: [], problemCount: 0 })
    expect(groups.querySelectorAll('.changed')).toHaveLength(0)
  })

  it('reads a new value as a change and marks its row', () => {
    type(TILT, '60')
    type(ROLL_KP, '0.006')

    expect(readForm(groups, SETTINGS)).toEqual({
      changes: [
        { setting: ROLL_KP, value: f32(0.006) },
        { setting: TILT, value: 60 },
      ],
      problemCount: 0,
    })
    expect(rowOf(TILT).classList.contains('changed')).toBe(true)
    expect(rowOf(CUTOFF).classList.contains('changed')).toBe(false)
  })

  it('reads what a number box would never have held as something that can’t be sent', () => {
    type(TILT, '0x3C')
    type(CUTOFF, '60,5')

    expect(readForm(groups, SETTINGS)).toEqual({ changes: [], problemCount: 2 })
    expect(rowOf(TILT).querySelector('.problem')?.textContent).toBe(
      'not a number',
    )
    expect(rowOf(CUTOFF).querySelector('.problem')?.textContent).toBe(
      'not a number: decimals take a point, as in 0.5',
    )
  })

  it('counts a value that can’t be sent, marks its box and says why', () => {
    type(TILT, '95')
    type(CUTOFF, '')

    expect(readForm(groups, SETTINGS)).toEqual({ changes: [], problemCount: 2 })
    expect(inputFor(groups, TILT).getAttribute('aria-invalid')).toBe('true')
    expect(rowOf(TILT).querySelector('.problem')?.textContent).toBe(
      'must be 10 to 80',
    )
    expect(rowOf(CUTOFF).querySelector('.problem')?.textContent).toBe(
      'not a number',
    )
    expect(inputFor(groups, ROLL_KP).getAttribute('aria-invalid')).toBe('false')
  })

  it('takes the marks off again once the value is put right', () => {
    type(TILT, '95')
    readForm(groups, SETTINGS)
    type(TILT, '55')
    readForm(groups, SETTINGS)

    expect(inputFor(groups, TILT).getAttribute('aria-invalid')).toBe('false')
    expect(rowOf(TILT).querySelector('.problem')?.textContent).toBe('')
    expect(rowOf(TILT).classList.contains('changed')).toBe(false)
  })
})

describe('showValues', () => {
  it('puts the settings’ values back in place of what was typed', () => {
    type(TILT, '60')
    type(CUTOFF, 'abc')
    showValues(groups, SETTINGS)

    expect(inputFor(groups, TILT).value).toBe('55')
    expect(inputFor(groups, CUTOFF).value).toBe('60')
    expect(readForm(groups, SETTINGS).changes).toEqual([])
  })

  it('shows new values the flight controller has sent', () => {
    showValues(groups, [CUTOFF, ROLL_KP, ROLL_KI, { ...TILT, value: 62.5 }])
    expect(inputFor(groups, TILT).value).toBe('62.5')
  })
})
