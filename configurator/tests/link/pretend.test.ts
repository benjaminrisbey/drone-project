import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { Link, REPLY_TIMEOUT_MS } from '../../src/link/link.ts'
import {
  encodeIndex,
  encodeMotors,
  encodeSet,
  FAULT,
  HELLO,
  LIVE,
  MOTORS,
  parseFault,
  parseHello,
  parseLive,
  parseMotors,
  parseSet,
  parseSetting,
  RESET,
  SAVE,
  SET,
  SETTING,
} from '../../src/link/messages.ts'
import { encodePacket, NO_DATA } from '../../src/link/msp.ts'
import { NO_FAULT, PretendFlightController } from '../../src/link/pretend.ts'
import {
  NO_FAULT_FIELDS,
  UNDEFINED_INSTRUCTION_FIELDS,
} from '../helpers/faults.ts'

const REFUSED = { failure: 'refused' }

let pretend: PretendFlightController
let link: Link

beforeEach(() => {
  pretend = new PretendFlightController()
  link = new Link(pretend)
})

afterEach(() => {
  vi.useRealTimers()
})

/** The setting with this name, as the pretend flight controller holds it. */
function held(name: string) {
  const setting = pretend.settings.find((one) => one.name === name)
  if (!setting) throw new Error(`no setting called ${name}`)
  return setting
}

async function set(name: string, value: number) {
  const data = encodeSet({ index: held(name).index, value })
  return parseSet(await link.ask(SET, data))
}

/** Asks for motors 1 to 4 at these percentages. Resolves with what it kept. */
async function spin(percent: number[]) {
  return parseMotors(await link.ask(MOTORS, encodeMotors(percent)))
}

/** What the next live sample says the motors are sent. */
async function motorsInLive() {
  return parseLive(await link.ask(LIVE)).motorsPercent
}

describe('hello', () => {
  it('says which message list it speaks and how many settings it has', async () => {
    expect(parseHello(await link.ask(HELLO))).toEqual({
      listVersion: 1,
      settingCount: pretend.settings.length,
      firmwareVersion: '0.0.0',
      board: 'pretend flight controller',
    })
  })
})

describe('its settings', () => {
  it('are numbered from 0 in order, each with its default inside its limits', () => {
    expect(pretend.settings.length).toBeGreaterThan(20)
    pretend.settings.forEach((setting, index) => {
      expect(setting.index).toBe(index)
      expect(setting.value).toBe(setting.default)
      expect(setting.default).toBeGreaterThanOrEqual(setting.lowest)
      expect(setting.default).toBeLessThanOrEqual(setting.highest)
    })
  })

  it('have names that are all different', () => {
    const names = pretend.settings.map((setting) => setting.name)
    expect(new Set(names).size).toBe(names.length)
  })

  it('are held as 32-bit floats, so what is read is what is held', async () => {
    for (const setting of pretend.settings) {
      const data = await link.ask(SETTING, encodeIndex(setting.index))
      expect(parseSetting(data)).toEqual(setting)
    }
  })

  it('refuses to describe a setting past the last one', async () => {
    const pastTheEnd = encodeIndex(pretend.settings.length)
    await expect(link.ask(SETTING, pastTheEnd)).rejects.toMatchObject(REFUSED)
  })
})

describe('set', () => {
  it('keeps a value inside the limits and says which setting it was', async () => {
    const tilt = held('angle.max_tilt_deg')
    expect(await set('angle.max_tilt_deg', 60)).toEqual({
      index: tilt.index,
      value: 60,
    })
    expect(tilt.value).toBe(60)
  })

  it('moves a value outside the limits to the nearest limit', async () => {
    expect((await set('angle.max_tilt_deg', 500)).value).toBe(80)
    expect((await set('angle.max_tilt_deg', -3)).value).toBe(10)
    expect(held('angle.max_tilt_deg').value).toBe(10)
  })

  it('keeps the limits themselves', async () => {
    expect((await set('angle.max_tilt_deg', 80)).value).toBe(80)
    expect((await set('angle.max_tilt_deg', 10)).value).toBe(10)
  })

  it.each([NaN, Infinity, -Infinity])('refuses %s', async (value) => {
    await expect(set('angle.max_tilt_deg', value)).rejects.toMatchObject(
      REFUSED,
    )
    expect(held('angle.max_tilt_deg').value).toBe(55)
  })

  it('refuses a setting it does not have', async () => {
    const data = encodeSet({ index: 999, value: 1 })
    await expect(link.ask(SET, data)).rejects.toMatchObject(REFUSED)
  })

  it('leaves the other settings alone', async () => {
    const before = pretend.settings.map((setting) => setting.value)
    await set('angle.kp', 7)

    const changed = pretend.settings.filter(
      (setting, index) => setting.value !== before[index],
    )
    expect(changed.map((setting) => setting.name)).toEqual(['angle.kp'])
  })
})

describe('save and reset', () => {
  it('save stores the values held now', async () => {
    await set('angle.kp', 7)
    expect(pretend.stored[held('angle.kp').index]).toBe(6)

    expect(await link.ask(SAVE)).toEqual(NO_DATA)
    expect(pretend.stored[held('angle.kp').index]).toBe(7)
  })

  it('reset puts every setting back to its default, without storing it', async () => {
    await set('angle.kp', 7)
    await set('gyro_cutoff_hz', 90)
    await link.ask(SAVE)

    expect(await link.ask(RESET)).toEqual(NO_DATA)
    for (const setting of pretend.settings) {
      expect(setting.value).toBe(setting.default)
    }
    expect(pretend.stored[held('angle.kp').index]).toBe(7)
  })
})

describe.each(['armed', 'failsafe'] as const)('while %s', (state) => {
  beforeEach(() => {
    pretend.state = state
  })

  it('refuses set, save and reset, and changes nothing', async () => {
    await expect(set('angle.kp', 7)).rejects.toMatchObject(REFUSED)
    await expect(link.ask(SAVE)).rejects.toMatchObject(REFUSED)
    await expect(link.ask(RESET)).rejects.toMatchObject(REFUSED)
    expect(held('angle.kp').value).toBe(6)
  })

  it('refuses the motor test, and its motors stay stopped', async () => {
    await expect(spin([5, 5, 5, 5])).rejects.toMatchObject(REFUSED)
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
  })

  it('still answers hello, fault, setting and live', async () => {
    await expect(link.ask(HELLO)).resolves.toBeDefined()
    await expect(link.ask(FAULT)).resolves.toBeDefined()
    await expect(link.ask(SETTING, encodeIndex(0))).resolves.toBeDefined()
    expect(parseLive(await link.ask(LIVE))).toMatchObject({
      state,
      armBlock: 'nothing',
    })
  })
})

describe('fault', () => {
  it('says the run before ended well, unless told otherwise', async () => {
    expect(pretend.fault).toEqual(NO_FAULT)
    expect(parseFault(await link.ask(FAULT))).toEqual(NO_FAULT_FIELDS)
  })

  it('reports the fault it is given', async () => {
    pretend.fault = UNDEFINED_INSTRUCTION_FIELDS
    expect(parseFault(await link.ask(FAULT))).toEqual(
      UNDEFINED_INSTRUCTION_FIELDS,
    )
  })

  it('has nothing to report after a restart, as after a power cut', async () => {
    pretend.fault = UNDEFINED_INSTRUCTION_FIELDS
    pretend.restart()
    expect(parseFault(await link.ask(FAULT)).happened).toBe(false)
  })
})

describe('the motor test', () => {
  it('holds each motor at most at 15 percent, and says what it kept', async () => {
    expect(await spin([5, 0, 0, 20])).toEqual([5, 0, 0, 15])
  })

  it('shows the motors turning in live data for half a second of its clock', async () => {
    await spin([5, 0, 7.5, 0])
    const seen: number[][] = []
    for (let sample = 0; sample < 5; sample++) seen.push(await motorsInLive())

    expect(seen).toEqual([
      [5, 0, 7.5, 0],
      [5, 0, 7.5, 0],
      [5, 0, 7.5, 0],
      [5, 0, 7.5, 0],
      [0, 0, 0, 0],
    ])
  })

  it('goes on for as long as the requests keep coming', async () => {
    await spin([5, 5, 5, 5])
    for (let sample = 0; sample < 10; sample++) {
      expect(await motorsInLive()).toEqual([5, 5, 5, 5])
      await spin([5, 5, 5, 5])
    }
  })

  it('stops the motors at a request of 0', async () => {
    await spin([5, 5, 5, 5])
    await spin([0, 0, 0, 0])
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
  })

  it('ends when it arms, and doesn’t come back on disarming', async () => {
    await spin([5, 5, 5, 5])
    pretend.state = 'armed'
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
    pretend.state = 'disarmed'
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
  })

  it('ends at a save, as the firmware stops to erase its flash', async () => {
    await spin([5, 5, 5, 5])
    await link.ask(SAVE)
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
  })

  it('ends at a restart', async () => {
    await spin([5, 5, 5, 5])
    pretend.restart()
    expect(await motorsInLive()).toEqual([0, 0, 0, 0])
  })

  it('refuses a request whose data is too short', async () => {
    const short = encodeMotors([5, 5, 5, 5]).subarray(0, 6)
    await expect(link.ask(MOTORS, short)).rejects.toMatchObject(REFUSED)
  })
})

describe('live', () => {
  it('is disarmed on the bench, with no radio link', async () => {
    expect(parseLive(await link.ask(LIVE))).toMatchObject({
      state: 'disarmed',
      armBlock: 'no radio link',
      radioLinkUp: false,
      sensorFault: false,
    })
  })

  it('says it is a tenth of a second later each time', async () => {
    const first = parseLive(await link.ask(LIVE))
    const second = parseLive(await link.ask(LIVE))
    expect(second.timeMs - first.timeMs).toBe(100)
  })

  it('says when it holds settings that differ from the saved ones', async () => {
    const unsaved = async () => parseLive(await link.ask(LIVE)).unsaved

    expect(await unsaved()).toBe(false)
    await set('angle.kp', 7)
    expect(await unsaved()).toBe(true)
    await link.ask(SAVE)
    expect(await unsaved()).toBe(false)
    // Back to the defaults, which are no longer what is saved.
    await link.ask(RESET)
    expect(await unsaved()).toBe(true)
    await set('angle.kp', 7)
    expect(await unsaved()).toBe(false)
  })
})

describe('what it does not understand', () => {
  it('refuses a message that is not on the list', async () => {
    await expect(link.ask(0x5099)).rejects.toMatchObject(REFUSED)
  })

  it('refuses a request whose data is too short', async () => {
    await expect(link.ask(SETTING)).rejects.toMatchObject(REFUSED)
    await expect(link.ask(SET, Uint8Array.of(0, 0, 1))).rejects.toMatchObject(
      REFUSED,
    )
  })

  it('answers nothing to a packet that is not a request', async () => {
    const heard: Uint8Array[] = []
    pretend.onBytes((bytes) => heard.push(bytes))
    await pretend.write(
      encodePacket({ direction: '>', message: HELLO, data: NO_DATA }),
    )
    await Promise.resolve()

    expect(heard).toEqual([])
  })
})

describe('restart', () => {
  it('brings back what was saved, disarmed, with its clock at 0', async () => {
    await set('angle.kp', 7)
    await link.ask(SAVE)
    await set('angle.kp', 8)
    await set('gyro_cutoff_hz', 90)
    await link.ask(LIVE)
    await link.ask(LIVE)
    pretend.state = 'armed'

    pretend.restart()

    expect(held('angle.kp').value).toBe(7)
    expect(held('gyro_cutoff_hz').value).toBe(60)
    expect(pretend.state).toBe('disarmed')
    expect(parseLive(await link.ask(LIVE)).timeMs).toBe(100)
  })
})

describe('unplugged', () => {
  it('answers nothing', async () => {
    vi.useFakeTimers()
    pretend.unplugged = true
    const failed = expect(link.ask(HELLO)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await vi.advanceTimersByTimeAsync(2 * REPLY_TIMEOUT_MS)
    await failed
  })
})
