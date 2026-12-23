import { describe, expect, it } from 'vitest'
import {
  CALIBRATE,
  DIRECTION,
  encodeCalibrate,
  encodeDirection,
  encodeFault,
  encodeHello,
  encodeIndex,
  encodeLive,
  encodeMotors,
  encodeSet,
  encodeSetting,
  encodeStartUp,
  FAULT,
  HELLO,
  LIVE,
  MOTORS,
  parseCalibrate,
  parseDirection,
  parseFault,
  parseHello,
  parseIndex,
  parseLive,
  parseMotors,
  parseSet,
  parseSetting,
  parseStartUp,
  RESET,
  SAVE,
  SET,
  SETTING,
  START_UP_PARTS,
  STARTUP,
  type Hello,
  type Live,
  type Setting,
} from '../../src/link/messages.ts'
import { encodePacket, NO_DATA } from '../../src/link/msp.ts'
import {
  BUS_ERROR_FIELDS,
  NO_FAULT_FIELDS,
  UNDEFINED_INSTRUCTION_FIELDS,
} from '../helpers/faults.ts'
import {
  CLOCK_AND_DAMAGED_FIELDS,
  PARTLY_LOADED_FIELDS,
  START_UP_FAILURES_FIELDS,
  STARTED_WELL_FIELDS,
} from '../helpers/start-up.ts'
import { exampleData, examplePacket } from '../helpers/packets.ts'

// What the example packets in firmware/tests/settings_link/packets.txt carry.
const HELLO_FIELDS: Hello = {
  listVersion: 5,
  settingCount: 45,
  firmwareVersion: '0.1.0',
  board: 'TBS-LUCID-H7',
}

const SETTING_FIELDS: Setting = {
  index: 3,
  name: 'angle.max_tilt_deg',
  unit: 'deg',
  value: 55,
  lowest: 10,
  highest: 80,
  default: 55,
}

const LIVE_FIELDS: Live = {
  timeMs: 12345,
  state: 'disarmed',
  armBlock: 'no radio link',
  radioLinkUp: false,
  angleMode: true,
  sensorFault: false,
  unsaved: false,
  flightLog: 'ready',
  attitudeDeg: { roll: 1.5, pitch: -2, yaw: 90 },
  gyroDps: { roll: 12.3, pitch: -4.5, yaw: 0.7 },
  rateTargetDps: { roll: 10, pitch: -5, yaw: 0 },
  motorsPercent: [12.5, 13, 12, 12.8],
  batteryV: 16.8,
  slowestStepUs: 180,
  missedSteps: 0,
  logFramesDropped: 0,
  logWriteRetries: 0,
  cardStarts: 0,
  motorFramesSkipped: 0,
  motorRestarts: 0,
  channelsUs: [1500, 1500, 1000, 1500],
}

const LIVE_ARMED_FIELDS: Live = {
  timeMs: 600000,
  state: 'armed',
  armBlock: 'nothing',
  radioLinkUp: true,
  angleMode: false,
  sensorFault: true,
  unsaved: true,
  flightLog: 'writing',
  attitudeDeg: { roll: -45, pitch: 30.5, yaw: -179.9 },
  gyroDps: { roll: 250, pitch: -120.5, yaw: 5 },
  rateTargetDps: { roll: 300, pitch: -100, yaw: 0 },
  motorsPercent: [55.5, 60, 48.2, 100],
  batteryV: 14.8,
  slowestStepUs: 412,
  missedSteps: 3,
  logFramesDropped: 7,
  logWriteRetries: 4,
  cardStarts: 3,
  motorFramesSkipped: 2,
  motorRestarts: 1,
  channelsUs: [],
}

const LIVE_FAILSAFE_FIELDS: Live = {
  timeMs: 4294967295,
  state: 'failsafe',
  armBlock: 'nothing',
  radioLinkUp: false,
  angleMode: true,
  sensorFault: false,
  unsaved: false,
  flightLog: 'card failed',
  attitudeDeg: { roll: 0, pitch: 0, yaw: 0 },
  gyroDps: { roll: 0, pitch: 0, yaw: 0 },
  rateTargetDps: { roll: 0, pitch: 0, yaw: 0 },
  motorsPercent: [30, 30, 30, 30],
  batteryV: 0,
  slowestStepUs: 65535,
  missedSteps: 65535,
  logFramesDropped: 65535,
  logWriteRetries: 65535,
  cardStarts: 65535,
  motorFramesSkipped: 65535,
  motorRestarts: 65535,
  channelsUs: [988],
}

describe('the example packets', () => {
  it('hello: the request, and the reply both ways', () => {
    expect(
      encodePacket({ direction: '<', message: HELLO, data: NO_DATA }),
    ).toEqual(examplePacket('hello request'))
    expect(parseHello(exampleData('hello reply'))).toEqual(HELLO_FIELDS)
    expect(encodeHello(HELLO_FIELDS)).toEqual(exampleData('hello reply'))
  })

  it('setting: the request, and the reply both ways', () => {
    expect(
      encodePacket({ direction: '<', message: SETTING, data: encodeIndex(3) }),
    ).toEqual(examplePacket('setting request'))
    expect(parseSetting(exampleData('setting reply'))).toEqual(SETTING_FIELDS)
    expect(encodeSetting(SETTING_FIELDS)).toEqual(exampleData('setting reply'))
  })

  it('set: the request, the reply and the refusal', () => {
    const data = encodeSet({ index: 3, value: 60 })
    expect(encodePacket({ direction: '<', message: SET, data })).toEqual(
      examplePacket('set request'),
    )
    expect(parseSet(exampleData('set reply'))).toEqual({ index: 3, value: 60 })
    expect(encodePacket({ direction: '>', message: SET, data })).toEqual(
      examplePacket('set reply'),
    )
    expect(
      encodePacket({ direction: '!', message: SET, data: NO_DATA }),
    ).toEqual(examplePacket('set refusal'))
  })

  it.each([
    ['save', SAVE],
    ['reset', RESET],
    ['live', LIVE],
  ])('%s: a request with no data', (name, message) => {
    expect(encodePacket({ direction: '<', message, data: NO_DATA })).toEqual(
      examplePacket(`${name} request`),
    )
  })

  it.each([
    ['save', SAVE],
    ['reset', RESET],
  ])('%s: a reply with no data', (name, message) => {
    expect(encodePacket({ direction: '>', message, data: NO_DATA })).toEqual(
      examplePacket(`${name} reply`),
    )
  })

  it.each([
    ['live reply', LIVE_FIELDS],
    ['live reply armed', LIVE_ARMED_FIELDS],
    ['live reply failsafe', LIVE_FAILSAFE_FIELDS],
  ])('%s: both ways', (name, fields) => {
    expect(parseLive(exampleData(name))).toEqual(fields)
    expect(encodeLive(fields)).toEqual(exampleData(name))
  })

  it('fault: a request with no data', () => {
    expect(
      encodePacket({ direction: '<', message: FAULT, data: NO_DATA }),
    ).toEqual(examplePacket('fault request'))
  })

  it.each([
    ['fault reply', NO_FAULT_FIELDS],
    ['fault reply undefined instruction', UNDEFINED_INSTRUCTION_FIELDS],
    ['fault reply bus error', BUS_ERROR_FIELDS],
  ])('%s: both ways', (name, fields) => {
    expect(parseFault(exampleData(name))).toEqual(fields)
    expect(encodeFault(fields)).toEqual(exampleData(name))
  })

  it('startup: a request with no data', () => {
    expect(
      encodePacket({ direction: '<', message: STARTUP, data: NO_DATA }),
    ).toEqual(examplePacket('startup request'))
  })

  it.each([
    ['startup reply', STARTED_WELL_FIELDS],
    ['startup reply failures', START_UP_FAILURES_FIELDS],
    ['startup reply partly', PARTLY_LOADED_FIELDS],
    ['startup reply clock', CLOCK_AND_DAMAGED_FIELDS],
  ])('%s: both ways', (name, fields) => {
    expect(parseStartUp(exampleData(name))).toEqual(fields)
    expect(encodeStartUp(fields)).toEqual(exampleData(name))
  })

  it('startup: every part has a bit, in the firmware’s order', () => {
    const all = parseStartUp(new Uint8Array([0xff, 0x00, 0x03, 0x05]))
    expect(all.failed).toEqual([...START_UP_PARTS])
    expect(all.savedSettings).toBe('damaged')
    expect(all.restartedBy).toBe('brown-out')
    expect(parseStartUp(new Uint8Array([0x40, 0x00, 0x01, 0x02]))).toEqual({
      failed: ["IMU's data-ready pin"],
      savedSettings: 'nothing saved',
      restartedBy: 'reset pin',
    })
    expect(
      parseStartUp(new Uint8Array([0x80, 0x00, 0x00, 0x01])).failed,
    ).toEqual(['clock'])
  })

  it('startup: a part, a fate or a cause this page does not know is an error', () => {
    for (const data of [
      [0x00, 0x01, 0x00, 0x01],
      [0x00, 0x00, 0x05, 0x01],
      [0x00, 0x00, 0x00, 0x06],
    ]) {
      expect(() => parseStartUp(new Uint8Array(data))).toThrow(RangeError)
    }
  })

  it('live: the reason not to arm can be a start-up fault', () => {
    const data = exampleData('live reply').slice()
    data[5] = 10
    expect(parseLive(data).armBlock).toBe('a start-up fault')
  })

  it.each([
    ['motors request', '<', [5, 0, 0, 20]],
    ['motors reply', '>', [5, 0, 0, 15]],
    ['motors stop request', '<', [0, 0, 0, 0]],
    ['motors stop reply', '>', [0, 0, 0, 0]],
  ] as const)('%s: both ways', (name, direction, percent) => {
    expect(parseMotors(exampleData(name))).toEqual(percent)
    expect(
      encodePacket({
        direction,
        message: MOTORS,
        data: encodeMotors([...percent]),
      }),
    ).toEqual(examplePacket(name))
  })

  it('motors: the refusal', () => {
    expect(
      encodePacket({ direction: '!', message: MOTORS, data: NO_DATA }),
    ).toEqual(examplePacket('motors refusal'))
  })

  it.each([
    ['direction request', '<', { motor: 1, reversed: true }],
    ['direction reply', '>', { motor: 1, reversed: true }],
    ['direction normal request', '<', { motor: 3, reversed: false }],
    ['direction normal reply', '>', { motor: 3, reversed: false }],
  ] as const)('%s: both ways', (name, direction, fields) => {
    expect(parseDirection(exampleData(name))).toEqual(fields)
    expect(
      encodePacket({
        direction,
        message: DIRECTION,
        data: encodeDirection(fields),
      }),
    ).toEqual(examplePacket(name))
  })

  it('direction: the refusal', () => {
    expect(
      encodePacket({ direction: '!', message: DIRECTION, data: NO_DATA }),
    ).toEqual(examplePacket('direction refusal'))
  })

  it('calibrate: the request and the refusal', () => {
    expect(
      encodePacket({ direction: '<', message: CALIBRATE, data: NO_DATA }),
    ).toEqual(examplePacket('calibrate request'))
    expect(
      encodePacket({ direction: '!', message: CALIBRATE, data: NO_DATA }),
    ).toEqual(examplePacket('calibrate refusal'))
  })

  it.each([
    ['calibrate reply measured', 'measured'],
    ['calibrate reply moved', 'moved'],
    ['calibrate reply not level', 'not level'],
  ] as const)('%s: both ways', (name, result) => {
    expect(parseCalibrate(exampleData(name))).toBe(result)
    expect(
      encodePacket({
        direction: '>',
        message: CALIBRATE,
        data: encodeCalibrate(result),
      }),
    ).toEqual(examplePacket(name))
  })
})

describe('motors', () => {
  it('sends tenths of a percent, rounded', () => {
    expect(parseMotors(encodeMotors([0.04, 0.05, 12.34, 15]))).toEqual([
      0, 0.1, 12.3, 15,
    ])
  })

  it('sends 0 for a motor it is not given', () => {
    expect(parseMotors(encodeMotors([7.5]))).toEqual([7.5, 0, 0, 0])
  })
})

describe('a motor’s direction', () => {
  it('counts the motor from 0, and sends 0 for normal and 1 for reversed', () => {
    expect([...encodeDirection({ motor: 0, reversed: false })]).toEqual([0, 0])
    expect([...encodeDirection({ motor: 3, reversed: true })]).toEqual([3, 1])
  })

  it('throws for a direction that is neither normal nor reversed', () => {
    expect(() => parseDirection(Uint8Array.of(1, 2))).toThrow(RangeError)
  })
})

describe('which setting', () => {
  it('is the first field of the packets about one', () => {
    expect(parseIndex(encodeIndex(300))).toBe(300)
    expect(parseIndex(exampleData('setting reply'))).toBe(3)
    expect(parseIndex(exampleData('set reply'))).toBe(3)
  })
})

describe('live data', () => {
  it('reads each flag on its own', () => {
    const flagAt = 6
    const withFlags = (flags: number) => {
      const data = exampleData('live reply').slice()
      data[flagAt] = flags
      return parseLive(data)
    }

    const noFlags = {
      radioLinkUp: false,
      angleMode: false,
      sensorFault: false,
      unsaved: false,
    }
    expect(withFlags(0b0000)).toMatchObject(noFlags)
    expect(withFlags(0b0001)).toMatchObject({ ...noFlags, radioLinkUp: true })
    expect(withFlags(0b0010)).toMatchObject({ ...noFlags, angleMode: true })
    expect(withFlags(0b0100)).toMatchObject({ ...noFlags, sensorFault: true })
    expect(withFlags(0b1000)).toMatchObject({ ...noFlags, unsaved: true })
    // Bit 4, "writing a flight log", is read from the flight log's own field, and written
    // from it: the example's log is ready, not being written.
    expect(withFlags(0b10000)).toMatchObject({ ...noFlags, flightLog: 'ready' })
    expect(encodeLive(withFlags(0b11111))[flagAt]).toBe(0b01111)
    expect(
      encodeLive({ ...withFlags(0b01111), flightLog: 'writing' })[flagAt],
    ).toBe(0b11111)
  })

  // The numbers on the wiki's "The settings link" page.
  it.each([
    [0, 'disarmed'],
    [1, 'armed'],
    [2, 'failsafe'],
  ])('reads state %i as %s, and writes it back', (number, state) => {
    const data = exampleData('live reply').slice()
    data[4] = number
    expect(parseLive(data).state).toBe(state)
    expect(encodeLive(parseLive(data))[4]).toBe(number)
  })

  it.each([
    [0, 'no card'],
    [1, 'getting ready'],
    [2, 'ready'],
    [3, 'writing'],
    [4, 'finishing'],
    [5, 'card unreadable or full'],
    [6, 'card failed'],
    [7, 'full'],
  ])('reads flight log %i as %s, and writes it back', (number, log) => {
    const data = exampleData('live reply').slice()
    data[39] = number
    expect(parseLive(data).flightLog).toBe(log)
    expect(encodeLive(parseLive(data))[39]).toBe(number)
  })

  it("stops on a flight log number it doesn't know", () => {
    const data = exampleData('live reply').slice()
    data[39] = 8
    expect(() => parseLive(data)).toThrow()
  })

  it.each([
    [0, 'nothing'],
    [1, 'no radio link'],
    [2, 'gyro calibrating'],
    [3, 'ARM switch off'],
    [4, 'throttle up'],
    [5, 'ARM switch not turned off first'],
    [6, 'a tool is talking'],
    [7, 'tilted'],
    [8, 'sensor fault'],
    [9, 'runaway takeoff'],
  ])(
    'reads reason %i not to arm as "%s", and writes it back',
    (number, reason) => {
      const data = exampleData('live reply').slice()
      data[5] = number
      expect(parseLive(data).armBlock).toBe(reason)
      expect(encodeLive(parseLive(data))[5]).toBe(number)
    },
  )

  it('reads no channels when the radio has sent none', () => {
    const withoutChannels = { ...LIVE_FIELDS, channelsUs: [] }
    expect(parseLive(encodeLive(withoutChannels)).channelsUs).toEqual([])
  })

  it('throws for a state it does not know', () => {
    const data = exampleData('live reply').slice()
    data[4] = 3
    expect(() => parseLive(data)).toThrow(RangeError)
  })

  it('throws for a reason not to arm it does not know', () => {
    const data = exampleData('live reply').slice()
    data[5] = 11
    expect(() => parseLive(data)).toThrow(RangeError)
  })
})

describe('data that is cut short', () => {
  it.each([
    ['hello', () => parseHello(exampleData('hello reply').subarray(0, 5))],
    ['setting', () => parseSetting(exampleData('setting reply').slice(0, 20))],
    ['set', () => parseSet(exampleData('set reply').subarray(0, 3))],
    ['live', () => parseLive(exampleData('live reply').subarray(0, 40))],
    ['which setting', () => parseIndex(NO_DATA)],
    ['fault', () => parseFault(exampleData('fault reply').subarray(0, 28))],
    ['motors', () => parseMotors(exampleData('motors reply').subarray(0, 7))],
    [
      'direction',
      () => parseDirection(exampleData('direction reply').subarray(0, 1)),
    ],
    ['calibrate', () => parseCalibrate(NO_DATA)],
    [
      'calibrate, ended a way it does not know',
      () => parseCalibrate(Uint8Array.of(3)),
    ],
  ])('%s: throws', (_name, parse) => {
    expect(parse).toThrow(RangeError)
  })
})
