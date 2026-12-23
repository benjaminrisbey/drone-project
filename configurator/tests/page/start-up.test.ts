import { describe, expect, it } from 'vitest'
import { describeStartUp } from '../../src/page/start-up.ts'
import {
  CLOCK_AND_DAMAGED_FIELDS,
  PARTLY_LOADED_FIELDS,
  START_UP_FAILURES_FIELDS,
  STARTED_WELL_FIELDS,
} from '../helpers/start-up.ts'

describe('a start-up report, in words', () => {
  it('has nothing to say when every part started and the settings loaded', () => {
    expect(describeStartUp(STARTED_WELL_FIELDS)).toBeNull()
  })

  it('has nothing to say about a board nothing was ever saved on', () => {
    expect(
      describeStartUp({
        ...STARTED_WELL_FIELDS,
        savedSettings: 'nothing saved',
      }),
    ).toBeNull()
  })

  it('names each part that did not start', () => {
    const text = describeStartUp(START_UP_FAILURES_FIELDS)
    expect(text).toContain(
      "part of the flight controller didn't start: the motor outputs, the battery measurement.",
    )
  })

  it('says it will not arm, only when the motor outputs or the clock are among them', () => {
    expect(describeStartUp(START_UP_FAILURES_FIELDS)).toContain(
      "It won't arm without its motor outputs.",
    )
    expect(
      describeStartUp({ ...STARTED_WELL_FIELDS, failed: ['clock'] }),
    ).toContain("didn't start: the clock. It won't arm without its clock.")
    expect(
      describeStartUp({
        ...STARTED_WELL_FIELDS,
        failed: ['motor outputs', 'clock'],
      }),
    ).toContain("It won't arm without its motor outputs and its clock.")
    const battery = describeStartUp({
      ...STARTED_WELL_FIELDS,
      failed: ['battery measurement'],
    })
    expect(battery).toContain("didn't start: the battery measurement.")
    expect(battery).not.toContain("won't arm")
  })

  it('says the saved settings were for another list, and what to do', () => {
    const text = describeStartUp({
      ...STARTED_WELL_FIELDS,
      savedSettings: 'for another settings list',
    })
    expect(text).toBe(
      'The saved settings were made by a firmware with a different list of settings, ' +
        'so it started on the defaults. Set them again, or load a backup, and save.',
    )
  })

  it('says the saved settings could not be read', () => {
    const text = describeStartUp({
      ...STARTED_WELL_FIELDS,
      savedSettings: 'damaged',
    })
    expect(text).toContain("The saved settings couldn't be read")
    expect(text).toContain('started on the defaults')
    expect(text).toContain("It won't arm until settings have been saved again")
  })

  it('only says saving lets it arm for settings that were damaged', () => {
    for (const savedSettings of [
      'for another settings list',
      'partly loaded',
    ] as const) {
      expect(
        describeStartUp({ ...STARTED_WELL_FIELDS, savedSettings }),
      ).not.toContain("won't arm")
    }
  })

  it('says both, for a clock that is not the board’s and damaged settings', () => {
    const text = describeStartUp(CLOCK_AND_DAMAGED_FIELDS)
    expect(text).toContain("It won't arm without its clock.")
    expect(text).toContain("It won't arm until settings have been saved again")
  })

  it('says some saved settings were kept and the rest are at their defaults', () => {
    const text = describeStartUp(PARTLY_LOADED_FIELDS)
    expect(text).toContain('The ones it had values for were kept')
    expect(text).toContain('the rest are at their defaults')
  })

  it('says a watchdog restarted it, first of all', () => {
    const text = describeStartUp({
      ...STARTED_WELL_FIELDS,
      restartedBy: 'watchdog',
    })
    expect(text).toContain('its watchdog restarted it')
    expect(describeStartUp(START_UP_FAILURES_FIELDS)).toMatch(
      /^Before this start .* watchdog restarted it\./,
    )
  })

  it('says the supply fell too low', () => {
    const text = describeStartUp({
      ...STARTED_WELL_FIELDS,
      restartedBy: 'brown-out',
    })
    expect(text).toContain('its supply fell too low')
  })

  it.each(['unknown', 'power on', 'reset pin', 'the firmware'] as const)(
    'has nothing to say about a restart by: %s',
    (restartedBy) => {
      expect(
        describeStartUp({ ...STARTED_WELL_FIELDS, restartedBy }),
      ).toBeNull()
    },
  )

  it('says all of it, when all of it happened', () => {
    const text = describeStartUp(START_UP_FAILURES_FIELDS)
    expect(text).toContain('watchdog')
    expect(text).toContain("didn't start")
    expect(text).toContain('a different list of settings')
  })
})
