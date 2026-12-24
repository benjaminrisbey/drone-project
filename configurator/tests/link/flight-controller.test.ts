/// <reference types="node" />
import { readFileSync } from 'node:fs'
import { afterEach, describe, expect, it, vi } from 'vitest'
import {
  calibrateAccelerometer,
  readFault,
  readLive,
  readSettings,
  readStartUp,
  resetToDefaults,
  save,
  SAVE_TIMEOUT_MS,
  sayHello,
  setMotorDirection,
  setValue,
  testMotors,
  WrongVersionError,
} from '../../src/link/flight-controller.ts'
import { Link, REPLY_TIMEOUT_MS } from '../../src/link/link.ts'
import {
  CALIBRATE,
  DIRECTION,
  encodeCalibrate,
  encodeFault,
  encodeHello,
  encodeSet,
  encodeSetting,
  FAULT,
  HELLO,
  SAVE,
  SET,
  SETTING,
  type Setting,
} from '../../src/link/messages.ts'
import { PretendFlightController } from '../../src/link/pretend.ts'
import { BUS_ERROR_FIELDS, NO_FAULT_FIELDS } from '../helpers/faults.ts'
import {
  START_UP_FAILURES_FIELDS,
  STARTED_WELL_FIELDS,
} from '../helpers/start-up.ts'
import { examplePacket } from '../helpers/packets.ts'
import { TestTransport } from '../helpers/transport.ts'

afterEach(() => {
  vi.useRealTimers()
})

function settle(): Promise<unknown> {
  return vi.advanceTimersByTimeAsync(0)
}

function setting(index: number, name: string): Setting {
  return { index, name, unit: '', value: 1, lowest: 0, highest: 2, default: 1 }
}

describe('with the pretend flight controller', () => {
  it('says hello', async () => {
    const pretend = new PretendFlightController()
    const hello = await sayHello(new Link(pretend))
    expect(hello.settingCount).toBe(pretend.settings.length)
  })

  it('reads every setting, in order', async () => {
    const pretend = new PretendFlightController()
    const link = new Link(pretend)
    expect(await readSettings(link, pretend.settings.length)).toEqual(
      pretend.settings,
    )
  })

  it('sets a value and gives back what was kept', async () => {
    const pretend = new PretendFlightController()
    const link = new Link(pretend)
    const tilt = pretend.settings.find(
      (one) => one.name === 'angle.max_tilt_deg',
    )!

    expect(await setValue(link, tilt.index, 62.5)).toBe(62.5)
    expect(await setValue(link, tilt.index, 1000)).toBe(80)
    expect(tilt.value).toBe(80)
  })

  it('saves, resets and reads live data', async () => {
    const pretend = new PretendFlightController()
    const link = new Link(pretend)
    const first = pretend.settings[0]!

    await setValue(link, first.index, first.highest)
    await save(link)
    expect(pretend.stored[0]).toBe(first.highest)

    await resetToDefaults(link)
    expect(first.value).toBe(first.default)

    expect((await readLive(link)).state).toBe('disarmed')
  })

  it('passes a refusal on', async () => {
    const pretend = new PretendFlightController()
    pretend.state = 'armed'
    const link = new Link(pretend)

    await expect(setValue(link, 0, 1)).rejects.toMatchObject({
      failure: 'refused',
    })
    await expect(save(link)).rejects.toMatchObject({ failure: 'refused' })
    await expect(resetToDefaults(link)).rejects.toMatchObject({
      failure: 'refused',
    })
    await expect(testMotors(link, [5, 0, 0, 0])).rejects.toMatchObject({
      failure: 'refused',
    })
    await expect(setMotorDirection(link, 1, true)).rejects.toMatchObject({
      failure: 'refused',
    })
  })

  it('reads no fault when the run before ended well', async () => {
    const pretend = new PretendFlightController()
    expect(await readFault(new Link(pretend))).toBeNull()
  })

  it('reads the fault the run before ended in', async () => {
    const pretend = new PretendFlightController()
    pretend.fault = BUS_ERROR_FIELDS
    expect(await readFault(new Link(pretend))).toEqual(BUS_ERROR_FIELDS)
  })

  it('reads how this start went', async () => {
    const pretend = new PretendFlightController()
    expect(await readStartUp(new Link(pretend))).toEqual(STARTED_WELL_FIELDS)
    pretend.startUp = START_UP_FAILURES_FIELDS
    expect(await readStartUp(new Link(pretend))).toEqual(
      START_UP_FAILURES_FIELDS,
    )
  })

  it('spins the motors and gives back what was kept', async () => {
    const link = new Link(new PretendFlightController())
    expect(await testMotors(link, [5, 0, 0, 20])).toEqual([5, 0, 0, 15])
  })

  it('sets a motor’s direction and gives back what is being passed on', async () => {
    const link = new Link(new PretendFlightController())
    expect(await setMotorDirection(link, 1, true)).toEqual({
      motor: 1,
      reversed: true,
    })
  })
})

describe('readFault', () => {
  it('takes a refusal, from firmware that has no FAULT, as nothing to report', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const reading = readFault(new Link(transport))
    await settle()
    transport.answer('!', FAULT)

    await expect(reading).resolves.toBeNull()
  })

  it('takes a report that says no fault happened as nothing to report', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const reading = readFault(new Link(transport))
    await settle()
    transport.answer('>', FAULT, encodeFault(NO_FAULT_FIELDS))

    await expect(reading).resolves.toBeNull()
  })

  it('still fails when there is no answer at all', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const reading = readFault(new Link(transport))
    const failed = expect(reading).rejects.toMatchObject({
      failure: 'no answer',
    })
    await vi.advanceTimersByTimeAsync(2 * REPLY_TIMEOUT_MS)
    await failed
  })
})

describe('sayHello', () => {
  it('throws for a message list this page does not know', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const greeting = sayHello(new Link(transport))
    const failed = expect(greeting).rejects.toThrow(WrongVersionError)
    await settle()
    transport.answer(
      '>',
      HELLO,
      encodeHello({
        listVersion: 5,
        settingCount: 0,
        firmwareVersion: '9.0.0',
        board: 'a newer board',
      }),
    )

    await failed
    await expect(greeting).rejects.toMatchObject({ listVersion: 5 })
  })
})

describe('readSettings', () => {
  it('does not take a late reply about one setting for the next', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const reading = readSettings(new Link(transport), 2)
    await settle()

    transport.answer('>', SETTING, encodeSetting(setting(0, 'first')))
    await settle()
    // The first setting's reply turns up a second time, after the page has asked for the next.
    transport.answer('>', SETTING, encodeSetting(setting(0, 'first')))
    transport.answer('>', SETTING, encodeSetting(setting(1, 'second')))

    expect((await reading).map((one) => one.name)).toEqual(['first', 'second'])
  })
})

describe('setValue', () => {
  it('does not take a late reply about another setting for its own', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const setting = setValue(new Link(transport), 4, 2.5)
    await settle()

    transport.answer('>', SET, encodeSet({ index: 3, value: 9 }))
    transport.answer('>', SET, encodeSet({ index: 4, value: 2.5 }))
    await expect(setting).resolves.toBe(2.5)
  })
})

describe('setMotorDirection', () => {
  it.each([
    ['direction', 1, true],
    ['direction normal', 3, false],
  ])(
    '%s: sends the example request and reads the example reply',
    async (name, motor, reversed) => {
      vi.useFakeTimers()
      const transport = new TestTransport()
      const setting = setMotorDirection(new Link(transport), motor, reversed)
      await settle()
      expect(transport.written).toEqual([examplePacket(`${name} request`)])

      transport.receive(examplePacket(`${name} reply`))
      await expect(setting).resolves.toEqual({ motor, reversed })
    },
  )

  it('passes the example refusal on', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const setting = setMotorDirection(new Link(transport), 1, true)
    const failed = expect(setting).rejects.toMatchObject({ failure: 'refused' })
    await settle()
    transport.receive(examplePacket('direction refusal'))

    await failed
  })

  it('does not take a late reply about another motor for its own', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const setting = setMotorDirection(new Link(transport), 1, true)
    await settle()

    transport.receive(examplePacket('direction normal reply'))
    transport.receive(examplePacket('direction reply'))
    await expect(setting).resolves.toEqual({ motor: 1, reversed: true })
  })

  it('throws for a reply whose direction is neither normal nor reversed', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const setting = setMotorDirection(new Link(transport), 1, true)
    const failed = expect(setting).rejects.toThrow(RangeError)
    await settle()
    transport.answer('>', DIRECTION, Uint8Array.of(1, 2))

    await failed
  })
})

describe('calibrateAccelerometer', () => {
  it('gives back how the pretend flight controller’s measurement ended', async () => {
    const pretend = new PretendFlightController()
    const link = new Link(pretend)
    expect(await calibrateAccelerometer(link)).toBe('measured')
    pretend.calibrationEnds = 'moved'
    expect(await calibrateAccelerometer(link)).toBe('moved')
    pretend.calibrationEnds = 'not level'
    expect(await calibrateAccelerometer(link)).toBe('not level')
  })

  it('passes a refusal on', async () => {
    const pretend = new PretendFlightController()
    pretend.state = 'armed'
    await expect(
      calibrateAccelerometer(new Link(pretend)),
    ).rejects.toMatchObject({ failure: 'refused' })
  })

  it('waits up to 3 s for the answer, which comes when the measuring is over', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const measuring = calibrateAccelerometer(new Link(transport))
    await vi.advanceTimersByTimeAsync(2900)
    expect(transport.written).toHaveLength(1)

    transport.answer('>', CALIBRATE, encodeCalibrate('measured'))
    await expect(measuring).resolves.toBe('measured')
  })

  it('throws for an ending this page does not know', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const measuring = calibrateAccelerometer(new Link(transport))
    const failed = expect(measuring).rejects.toThrow(RangeError)
    await settle()
    transport.answer('>', CALIBRATE, Uint8Array.of(7))
    await failed
  })
})

describe('save', () => {
  /** A file of the firmware's, as text. */
  function firmwareFile(path: string): string {
    return readFileSync(
      new URL(`../../../firmware/${path}`, import.meta.url),
      'utf8',
    )
  }

  /** The number a constant of the firmware's is given, where it is declared. */
  function firmwareNumber(source: string, name: string): number {
    const found = new RegExp(`\\b${name} = (\\d+);`).exec(source)
    if (!found) throw new Error(`the firmware's ${name} wasn't found`)
    return Number(found[1])
  }

  it('waits for the answer for as long as it is given, and asks once', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    const saving = save(new Link(transport))
    await vi.advanceTimersByTimeAsync(SAVE_TIMEOUT_MS - 1)
    expect(transport.written).toHaveLength(1)

    transport.answer('>', SAVE)
    await expect(saving).resolves.toBeUndefined()
  })

  it('is given longer than the firmware gives its flash, so a save still running is never asked for again', () => {
    // The flash driver's save: a wait for the flash to be free, then the erase, each given up
    // after kEraseMostMs; then the record a flash word at a time, each given up after
    // kWordMostMs. Either way the firmware answers then. A page that asks again before that is
    // refused, because a save is running, and the save is stored all the same.
    const driver = firmwareFile('chip/stm32h7/system.cpp')
    const eraseMostMs = firmwareNumber(driver, 'kEraseMostMs')
    const wordMostMs = firmwareNumber(driver, 'kWordMostMs')
    const flashWordBytes = firmwareNumber(driver, 'kFlashWordBytes')
    // The record's size is worked out from the number of settings. If that sum changes, so
    // must the one below.
    const store = firmwareFile('core/include/fw/settings_store.hpp')
    expect(store).toContain(
      'kSettingsRecordSize = 4 + 2 + (8 * kSettingCount) + 4;',
    )
    const settingCount = firmwareNumber(
      firmwareFile('core/include/fw/settings.hpp'),
      'kSettingCount',
    )
    const flashWords = Math.ceil(
      (4 + 2 + 8 * settingCount + 4) / flashWordBytes,
    )
    const firmwareMostMs = 2 * eraseMostMs + flashWords * wordMostMs

    expect(eraseMostMs).toBeGreaterThan(0)
    expect(flashWords).toBeGreaterThan(0)
    // A second to spare for the two checks of the sector, which wait for nothing, and for the
    // answer's way here.
    expect(SAVE_TIMEOUT_MS).toBeGreaterThanOrEqual(firmwareMostMs + 1000)
  })
})
