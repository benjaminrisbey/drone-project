// The eleven messages of the settings link that the page sends: their numbers, and their data as
// fields. The layouts are on the wiki's "The settings link" page. (The firmware knows more:
// LOADER, which is for the scripts that send it a new program, and LOGS and LOG_READ.)

import { ByteReader, ByteWriter } from './bytes.ts'

export const HELLO = 0x5000
export const LIVE = 0x5001
export const FAULT = 0x5002
export const STARTUP = 0x5003
export const SETTING = 0x5010
export const SET = 0x5011
export const SAVE = 0x5012
export const RESET = 0x5013
export const MOTORS = 0x5020
export const DIRECTION = 0x5021
export const CALIBRATE = 0x5022

/**
 * The version of the message list this code speaks. 2: LIVE's reason not to arm can be "tilted",
 * "sensor fault" or "runaway takeoff". 3: STARTUP, LIVE's reason not to arm can be "a part
 * didn't start", and LIVE says where the flight log is and counts what the log and the motor
 * outputs left out. 4: CALIBRATE. 5: STARTUP's parts can include the clock.
 */
export const LIST_VERSION = 5

export interface Hello {
  listVersion: number
  settingCount: number
  firmwareVersion: string
  board: string
}

export interface Setting {
  /** Its place in the flight controller's list, from 0. */
  index: number
  name: string
  /** May be empty. */
  unit: string
  value: number
  lowest: number
  highest: number
  default: number
}

/** A setting and a value: what SET asks for, and its reply with the value kept. */
export interface SetValue {
  index: number
  value: number
}

const STATES = ['disarmed', 'armed', 'failsafe'] as const

const ARM_BLOCKS = [
  'nothing',
  'no radio link',
  'gyro calibrating',
  'ARM switch off',
  'throttle up',
  'ARM switch not turned off first',
  'a tool is talking',
  'tilted',
  'sensor fault',
  'runaway takeoff',
  // The motor outputs or the clock didn't start, or the saved settings were lost: STARTUP says.
  'a start-up fault',
] as const

/** Where the flight log is, in the order of LIVE's numbers for it. */
const FLIGHT_LOGS = [
  'no card',
  'getting ready',
  'ready',
  'writing',
  'finishing',
  'card unreadable or full',
  'card failed',
  'full',
] as const

export interface Axes {
  roll: number
  pitch: number
  yaw: number
}

export interface Live {
  timeMs: number
  state: (typeof STATES)[number]
  /** Why it won't arm. */
  armBlock: (typeof ARM_BLOCKS)[number]
  radioLinkUp: boolean
  angleMode: boolean
  sensorFault: boolean
  /** It holds settings it hasn't saved. */
  unsaved: boolean
  /**
   * Where the flight log on the microSD card is. Arming starts one only from "ready". After
   * "card unreadable or full" there is none on that card. "card failed" is a
   * log that ended early: the next is got ready once the quad is disarmed. So is "full": the
   * log being written has used up its room on the card, and takes no more frames.
   */
  flightLog: (typeof FLIGHT_LOGS)[number]
  attitudeDeg: Axes
  gyroDps: Axes
  rateTargetDps: Axes
  /** Motors 1 to 4. */
  motorsPercent: number[]
  batteryV: number
  slowestStepUs: number
  missedSteps: number
  /** Frames left out of the log being written, or the last one: the card was too slow. */
  logFramesDropped: number
  /** Writes of that log sent to the card again because it didn't take them. */
  logWriteRetries: number
  /**
   * Times the microSD card has been started again since start-up: it had stopped answering, or
   * wasn't in.
   */
  cardStarts: number
  /** Motor frames not sent because the one before was still going out. */
  motorFramesSkipped: number
  /** Times the motor outputs were started afresh because a frame never finished. */
  motorRestarts: number
  /** Channel 1 first, as the radio sent them. */
  channelsUs: number[]
}

/**
 * How the run before this start ended: the registers the firmware's fault handler read, if it
 * ended in a fault. The wiki's "The settings link" page says what each one holds.
 */
export interface FaultReport {
  /** It ended in a fault. When it didn't, every register is 0. */
  happened: boolean
  pc: number
  lr: number
  xpsr: number
  cfsr: number
  hfsr: number
  mmfar: number
  bfar: number
}

/** The parts of the board the firmware starts, in the order of STARTUP's bits. */
export const START_UP_PARTS = [
  'motor outputs',
  'settings port',
  "receiver's port",
  'battery measurement',
  "IMU's bus",
  'IMU',
  "IMU's data-ready pin",
  'clock',
] as const

const SAVED_SETTINGS = [
  'loaded',
  'nothing saved',
  'for another settings list',
  'damaged',
  'partly loaded',
] as const

const RESTARTED_BY = [
  'unknown',
  'power on',
  'reset pin',
  'the firmware',
  'watchdog',
  'brown-out',
] as const

/** How the firmware's start went: what STARTUP's reply carries. */
export interface StartUp {
  /** The parts that didn't start, in START_UP_PARTS' order. */
  failed: (typeof START_UP_PARTS)[number][]
  /**
   * What became of the settings kept in flash. "partly loaded" left some settings on their
   * defaults, and anything else but "loaded" left them all there.
   */
  savedSettings: (typeof SAVED_SETTINGS)[number]
  /** Why the chip restarted into this run. */
  restartedBy: (typeof RESTARTED_BY)[number]
}

/**
 * Which way one motor's ESC is to turn it: what DIRECTION asks for, and its reply alike. The ESC
 * never says which way it is set, so this is only ever what was asked.
 */
export interface MotorDirection {
  /** Counted from 0: 0 is motor 1, and 3 is motor 4. */
  motor: number
  /** The ESC's reversed way, and not its normal one. */
  reversed: boolean
}

/** How CALIBRATE's measurement ended, in the order of its reply's byte. */
const CALIBRATE_RESULTS = ['measured', 'moved', 'not level'] as const

/**
 * What CALIBRATE's reply says. "measured": the accelerometer's level offsets are in use, with
 * angle mode's trims at 0, and not yet saved. "moved": the quad turned or was knocked. "not
 * level": it read too far from 1 g straight up. After either of those nothing was changed.
 */
export type CalibrateResult = (typeof CALIBRATE_RESULTS)[number]

const MOTOR_COUNT = 4
// The flags' bits.
const RADIO_LINK_UP = 1
const ANGLE_MODE = 2
const SENSOR_FAULT = 4
const UNSAVED = 8
const LOGGING = 16

export function encodeHello(hello: Hello): Uint8Array {
  return new ByteWriter()
    .u8(hello.listVersion)
    .u16(hello.settingCount)
    .text(hello.firmwareVersion)
    .text(hello.board)
    .done()
}

export function parseHello(data: Uint8Array): Hello {
  const reader = new ByteReader(data)
  const listVersion = reader.u8()
  const settingCount = reader.u16()
  const firmwareVersion = reader.text()
  const board = reader.text()
  return { listVersion, settingCount, firmwareVersion, board }
}

/** Which setting: all of SETTING's request, and the first field of every packet about one. */
export function encodeIndex(index: number): Uint8Array {
  return new ByteWriter().u16(index).done()
}

export function parseIndex(data: Uint8Array): number {
  return new ByteReader(data).u16()
}

export function encodeSetting(setting: Setting): Uint8Array {
  return new ByteWriter()
    .u16(setting.index)
    .f32(setting.value)
    .f32(setting.lowest)
    .f32(setting.highest)
    .f32(setting.default)
    .text(setting.name)
    .text(setting.unit)
    .done()
}

export function parseSetting(data: Uint8Array): Setting {
  const reader = new ByteReader(data)
  const index = reader.u16()
  const value = reader.f32()
  const lowest = reader.f32()
  const highest = reader.f32()
  const initial = reader.f32()
  const name = reader.text()
  const unit = reader.text()
  return { index, name, unit, value, lowest, highest, default: initial }
}

export function encodeSet(set: SetValue): Uint8Array {
  return new ByteWriter().u16(set.index).f32(set.value).done()
}

export function parseSet(data: Uint8Array): SetValue {
  const reader = new ByteReader(data)
  const index = reader.u16()
  const value = reader.f32()
  return { index, value }
}

export function encodeLive(live: Live): Uint8Array {
  const writer = new ByteWriter()
    .u32(live.timeMs)
    .u8(STATES.indexOf(live.state))
    .u8(ARM_BLOCKS.indexOf(live.armBlock))
    .u8(
      (live.radioLinkUp ? RADIO_LINK_UP : 0) |
        (live.angleMode ? ANGLE_MODE : 0) |
        (live.sensorFault ? SENSOR_FAULT : 0) |
        (live.unsaved ? UNSAVED : 0) |
        (live.flightLog === 'writing' ? LOGGING : 0),
    )
  for (const axes of [live.attitudeDeg, live.gyroDps, live.rateTargetDps]) {
    writer.i16(tenths(axes.roll)).i16(tenths(axes.pitch)).i16(tenths(axes.yaw))
  }
  for (let motor = 0; motor < MOTOR_COUNT; motor++) {
    writer.u16(tenths(live.motorsPercent[motor] ?? 0))
  }
  writer
    .u16(Math.round(live.batteryV * 1000))
    .u16(live.slowestStepUs)
    .u16(live.missedSteps)
    .u8(FLIGHT_LOGS.indexOf(live.flightLog))
    .u16(live.logFramesDropped)
    .u16(live.logWriteRetries)
    .u16(live.cardStarts)
    .u16(live.motorFramesSkipped)
    .u16(live.motorRestarts)
    .u8(live.channelsUs.length)
  for (const us of live.channelsUs) writer.u16(us)
  return writer.done()
}

export function parseLive(data: Uint8Array): Live {
  const reader = new ByteReader(data)
  const timeMs = reader.u32()
  const state = STATES[reader.u8()]
  const armBlock = ARM_BLOCKS[reader.u8()]
  if (state === undefined || armBlock === undefined) {
    throw new RangeError('the live data has a state this page does not know')
  }
  const flags = reader.u8()
  const attitudeDeg = readAxes(reader)
  const gyroDps = readAxes(reader)
  const rateTargetDps = readAxes(reader)
  const motorsPercent = Array.from(
    { length: MOTOR_COUNT },
    () => reader.u16() / 10,
  )
  const batteryV = reader.u16() / 1000
  const slowestStepUs = reader.u16()
  const missedSteps = reader.u16()
  // The "writing a flight log" flag says nothing this doesn't.
  const flightLog = FLIGHT_LOGS[reader.u8()]
  if (flightLog === undefined) {
    throw new RangeError(
      'the live data has a flight log state this page does not know',
    )
  }
  const logFramesDropped = reader.u16()
  const logWriteRetries = reader.u16()
  const cardStarts = reader.u16()
  const motorFramesSkipped = reader.u16()
  const motorRestarts = reader.u16()
  const channelsUs = Array.from({ length: reader.u8() }, () => reader.u16())
  return {
    timeMs,
    state,
    armBlock,
    radioLinkUp: (flags & RADIO_LINK_UP) !== 0,
    angleMode: (flags & ANGLE_MODE) !== 0,
    sensorFault: (flags & SENSOR_FAULT) !== 0,
    unsaved: (flags & UNSAVED) !== 0,
    flightLog,
    attitudeDeg,
    gyroDps,
    rateTargetDps,
    motorsPercent,
    batteryV,
    slowestStepUs,
    missedSteps,
    logFramesDropped,
    logWriteRetries,
    cardStarts,
    motorFramesSkipped,
    motorRestarts,
    channelsUs,
  }
}

export function encodeFault(fault: FaultReport): Uint8Array {
  return new ByteWriter()
    .u8(fault.happened ? 1 : 0)
    .u32(fault.pc)
    .u32(fault.lr)
    .u32(fault.xpsr)
    .u32(fault.cfsr)
    .u32(fault.hfsr)
    .u32(fault.mmfar)
    .u32(fault.bfar)
    .done()
}

export function parseFault(data: Uint8Array): FaultReport {
  const reader = new ByteReader(data)
  const happened = reader.u8() !== 0
  const pc = reader.u32()
  const lr = reader.u32()
  const xpsr = reader.u32()
  const cfsr = reader.u32()
  const hfsr = reader.u32()
  const mmfar = reader.u32()
  const bfar = reader.u32()
  return { happened, pc, lr, xpsr, cfsr, hfsr, mmfar, bfar }
}

export function encodeStartUp(startUp: StartUp): Uint8Array {
  let bits = 0
  for (const part of startUp.failed) bits |= 1 << START_UP_PARTS.indexOf(part)
  return new ByteWriter()
    .u16(bits)
    .u8(SAVED_SETTINGS.indexOf(startUp.savedSettings))
    .u8(RESTARTED_BY.indexOf(startUp.restartedBy))
    .done()
}

export function parseStartUp(data: Uint8Array): StartUp {
  const reader = new ByteReader(data)
  const bits = reader.u16()
  const savedSettings = SAVED_SETTINGS[reader.u8()]
  const restartedBy = RESTARTED_BY[reader.u8()]
  if (
    bits >> START_UP_PARTS.length !== 0 ||
    savedSettings === undefined ||
    restartedBy === undefined
  ) {
    throw new RangeError(
      'the start-up report has a value this page does not know',
    )
  }
  const failed = START_UP_PARTS.filter((_, bit) => (bits & (1 << bit)) !== 0)
  return { failed, savedSettings, restartedBy }
}

/** MOTORS' request and its reply alike: motors 1 to 4, in percent. */
export function encodeMotors(percent: number[]): Uint8Array {
  const writer = new ByteWriter()
  for (let motor = 0; motor < MOTOR_COUNT; motor++) {
    writer.u16(tenths(percent[motor] ?? 0))
  }
  return writer.done()
}

export function parseMotors(data: Uint8Array): number[] {
  const reader = new ByteReader(data)
  return Array.from({ length: MOTOR_COUNT }, () => reader.u16() / 10)
}

export function encodeDirection(direction: MotorDirection): Uint8Array {
  return new ByteWriter()
    .u8(direction.motor)
    .u8(direction.reversed ? 1 : 0)
    .done()
}

export function parseDirection(data: Uint8Array): MotorDirection {
  const reader = new ByteReader(data)
  const motor = reader.u8()
  const way = reader.u8()
  if (way > 1) {
    throw new RangeError('the direction is neither normal nor reversed')
  }
  return { motor, reversed: way === 1 }
}

export function encodeCalibrate(result: CalibrateResult): Uint8Array {
  return new ByteWriter().u8(CALIBRATE_RESULTS.indexOf(result)).done()
}

export function parseCalibrate(data: Uint8Array): CalibrateResult {
  const result = CALIBRATE_RESULTS[new ByteReader(data).u8()]
  if (result === undefined) {
    throw new RangeError(
      'the calibration ended in a way this page does not know',
    )
  }
  return result
}

/** Angles, rates and percentages travel as whole tenths. */
function tenths(value: number): number {
  return Math.round(value * 10)
}

function readAxes(reader: ByteReader): Axes {
  const roll = reader.i16() / 10
  const pitch = reader.i16() / 10
  const yaw = reader.i16() / 10
  return { roll, pitch, yaw }
}
