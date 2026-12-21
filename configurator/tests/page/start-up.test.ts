import { describe, expect, it } from 'vitest'
import { describeStartUp } from '../../src/page/start-up.ts'
import {
  START_UP_FAILURES_FIELDS,
  STARTED_WELL_FIELDS,
} from '../helpers/start-up.ts'

describe('a start-up report, in words', () => {
  it('has nothing to say when every part started and the settings loaded', () => {
    expect(describeStartUp(STARTED_WELL_FIELDS)).toBeNull()
  })

  it('has nothing to say about a board nothing was ever saved on', () => {
    expect(
      describeStartUp({ failed: [], savedSettings: 'nothing saved' }),
    ).toBeNull()
  })

  it('names each part that did not start', () => {
    const text = describeStartUp(START_UP_FAILURES_FIELDS)
    expect(text).toContain(
      "part of the flight controller didn't start: the motor outputs, the battery measurement.",
    )
  })

  it('says it will not arm, only when the motor outputs are among them', () => {
    expect(describeStartUp(START_UP_FAILURES_FIELDS)).toContain(
      "It won't arm without its motor outputs.",
    )
    const battery = describeStartUp({
      failed: ['battery measurement'],
      savedSettings: 'loaded',
    })
    expect(battery).toContain("didn't start: the battery measurement.")
    expect(battery).not.toContain("won't arm")
  })

  it('says the saved settings were for another list, and what to do', () => {
    const text = describeStartUp({
      failed: [],
      savedSettings: 'for another settings list',
    })
    expect(text).toBe(
      'The saved settings were made by a firmware with a different list of settings, ' +
        'so it started on the defaults. Set them again, or load a backup, and save.',
    )
  })

  it('says the saved settings could not be read', () => {
    const text = describeStartUp({ failed: [], savedSettings: 'damaged' })
    expect(text).toContain("The saved settings couldn't be read")
    expect(text).toContain('started on the defaults')
  })

  it('says both, when both happened', () => {
    const text = describeStartUp(START_UP_FAILURES_FIELDS)
    expect(text).toContain("didn't start")
    expect(text).toContain('a different list of settings')
  })
})
