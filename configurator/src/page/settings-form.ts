// The settings form: a box for each setting the flight controller lists.

import { make } from './dom.ts'
import type { Setting } from '../link/messages.ts'
import { readTyped, showValue, type Change } from './values.ts'

interface FormReading {
  changes: Change[]
  /** How many boxes hold something that can't be sent. */
  problemCount: number
}

/**
 * Fills `groups` with a box for each setting. Settings whose names start the same share a
 * group: `rates.roll.kp` goes in the group "rates.roll", labelled "kp".
 */
export function buildSettingsForm(
  groups: HTMLElement,
  settings: Setting[],
): void {
  groups.replaceChildren()
  const fieldsets = new Map<string, HTMLFieldSetElement>()
  for (const setting of settings) {
    const lastDot = setting.name.lastIndexOf('.')
    const group = lastDot < 0 ? 'general' : setting.name.slice(0, lastDot)
    const label = setting.name.slice(lastDot + 1)

    let fieldset = fieldsets.get(group)
    if (!fieldset) {
      fieldset = make('fieldset')
      fieldset.append(make('legend', group))
      fieldsets.set(group, fieldset)
      groups.append(fieldset)
    }
    fieldset.append(settingRow(setting, label))
  }
}

/** The box for a setting. */
export function inputFor(
  groups: HTMLElement,
  setting: Setting,
): HTMLInputElement {
  const input = groups.querySelector<HTMLInputElement>(`#${inputId(setting)}`)
  if (!input) throw new Error(`the form has no box for ${setting.name}`)
  return input
}

/** Puts each setting's value in its box, in place of anything typed there. */
export function showValues(groups: HTMLElement, settings: Setting[]): void {
  for (const setting of settings) {
    inputFor(groups, setting).value = showValue(setting.value)
  }
}

/** Reads every box, and marks each row that is changed or holds something that can't be sent. */
export function readForm(
  groups: HTMLElement,
  settings: Setting[],
): FormReading {
  const reading: FormReading = { changes: [], problemCount: 0 }
  for (const setting of settings) {
    const input = inputFor(groups, setting)
    const typed = readTyped(setting, input.value)
    if (typed.kind === 'change') {
      reading.changes.push({ setting, value: typed.value })
    }
    if (typed.kind === 'invalid') reading.problemCount++

    const row = input.parentElement
    row?.classList.toggle('changed', typed.kind === 'change')
    input.setAttribute('aria-invalid', String(typed.kind === 'invalid'))
    const problem = row?.querySelector('.problem')
    if (problem) {
      problem.textContent = typed.kind === 'invalid' ? typed.problem : ''
    }
  }
  return reading
}

function inputId(setting: Setting): string {
  return `setting-${setting.index}`
}

function settingRow(setting: Setting, labelText: string): HTMLElement {
  const id = inputId(setting)

  const label = make('label', labelText)
  label.htmlFor = id

  // A text box, not a number box. At an arrow key or a turn of the mouse wheel a number box
  // steps by 1 and stops at its limits, so one press took a gain of 0.00144 to 0, as a change
  // to send. What can't be sent is said by the page's own check (readTyped) instead.
  const input = make('input')
  input.id = id
  input.type = 'text'
  // Which keys a phone shows. Its number pad has no minus sign, so only where none is needed.
  input.setAttribute('inputmode', setting.lowest < 0 ? 'text' : 'decimal')
  input.setAttribute('autocomplete', 'off')
  input.setAttribute('spellcheck', 'false')
  input.name = setting.name
  input.value = showValue(setting.value)
  input.setAttribute('aria-describedby', `${id}-facts ${id}-problem`)

  const lowest = showValue(setting.lowest)
  const highest = showValue(setting.highest)
  const unit = setting.unit === '' ? '' : ` ${setting.unit}`
  const facts = make(
    'span',
    `${lowest} to ${highest}${unit}, default ${showValue(setting.default)}`,
  )
  facts.id = `${id}-facts`
  facts.className = 'facts'

  const problem = make('span')
  problem.id = `${id}-problem`
  problem.className = 'problem'

  const row = make('div')
  row.className = 'setting'
  row.append(label, input, facts, problem)
  return row
}
