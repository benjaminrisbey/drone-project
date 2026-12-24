// What the page asks the flight controller for: one function for each message.

import { Link, LinkError } from './link.ts'
import {
  CALIBRATE,
  DIRECTION,
  encodeDirection,
  encodeIndex,
  encodeMotors,
  encodeSet,
  FAULT,
  HELLO,
  LIST_VERSION,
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
  STARTUP,
  type CalibrateResult,
  type FaultReport,
  type Hello,
  type Live,
  type MotorDirection,
  type Setting,
  type StartUp,
} from './messages.ts'
import { NO_DATA } from './msp.ts'

/**
 * How long SAVE's answer may take. The firmware answers when the save has ended, whichever way,
 * and its flash driver (firmware/chip/stm32h7/system.cpp) gives up a save only after 5 s of
 * waiting for the flash to be free, 5 s of erasing, and 0.1 s for each of the record's flash
 * words. This is longer than all of those together, so the page never asks again while a save
 * is still running. With 3 s here, a save that took longer was asked for a second time, which
 * the firmware refuses while one runs: the page said "refused", and the first save was stored
 * all the same. A test holds this to the firmware's numbers.
 */
export const SAVE_TIMEOUT_MS = 15_000
/** Measuring the accelerometer takes a second: its answer may take this long. */
const CALIBRATE_TIMEOUT_MS = 3000

/** The firmware speaks a version of the message list that this page doesn't. */
export class WrongVersionError extends Error {
  readonly listVersion: number

  constructor(listVersion: number) {
    super(`the firmware speaks version ${listVersion} of the message list`)
    this.listVersion = listVersion
  }
}

/** Asks who's there. Throws a WrongVersionError for a message list this page doesn't know. */
export async function sayHello(link: Link): Promise<Hello> {
  const hello = parseHello(await link.ask(HELLO))
  if (hello.listVersion !== LIST_VERSION) {
    throw new WrongVersionError(hello.listVersion)
  }
  return hello
}

/** Reads every setting the flight controller has, with its value now. */
export async function readSettings(
  link: Link,
  count: number,
): Promise<Setting[]> {
  const settings: Setting[] = []
  for (let index = 0; index < count; index++) {
    const data = await link.ask(SETTING, encodeIndex(index), {
      isReply: isAbout(index),
    })
    settings.push(parseSetting(data))
  }
  return settings
}

/** Changes one setting. Resolves with the value the flight controller kept. */
export async function setValue(
  link: Link,
  index: number,
  value: number,
): Promise<number> {
  const data = await link.ask(SET, encodeSet({ index, value }), {
    isReply: isAbout(index),
  })
  return parseSet(data).value
}

/** Stores the settings, so they are kept over a restart. */
export async function save(link: Link): Promise<void> {
  await link.ask(SAVE, NO_DATA, { timeoutMs: SAVE_TIMEOUT_MS })
}

/**
 * Measures the accelerometer's level offsets, with the quad standing level and still: a second
 * of readings. Resolves with how it ended. If it was measured, the flight controller now uses
 * the offsets and has put angle mode's trims at 0, in memory: saving keeps them. It refuses
 * while armed, with no accelerometer, or before its gyro has settled after power-up.
 */
export async function calibrateAccelerometer(
  link: Link,
): Promise<CalibrateResult> {
  return parseCalibrate(
    await link.ask(CALIBRATE, NO_DATA, { timeoutMs: CALIBRATE_TIMEOUT_MS }),
  )
}

/** Puts every setting back to its default, in memory. */
export async function resetToDefaults(link: Link): Promise<void> {
  await link.ask(RESET)
}

export async function readLive(link: Link): Promise<Live> {
  return parseLive(await link.ask(LIVE))
}

/**
 * How the run before this start ended. Resolves with the fault handler's report if it ended in a
 * fault, and with null if it didn't, or if the firmware refuses FAULT because it doesn't know it:
 * either way there is nothing to report.
 */
export async function readFault(link: Link): Promise<FaultReport | null> {
  let data: Uint8Array
  try {
    data = await link.ask(FAULT)
  } catch (error) {
    if (error instanceof LinkError && error.failure === 'refused') return null
    throw error
  }
  const fault = parseFault(data)
  return fault.happened ? fault : null
}

/** How this start went: the parts that didn't start, and what became of the saved settings. */
export async function readStartUp(link: Link): Promise<StartUp> {
  return parseStartUp(await link.ask(STARTUP))
}

/**
 * Asks for motors 1 to 4 to spin at these percentages, for the motor test. The flight controller
 * holds them for half a second, so this must be sent again while they should go on turning.
 * Resolves with the percentages it kept: it holds each at most at 15 %.
 */
export async function testMotors(
  link: Link,
  percent: number[],
): Promise<number[]> {
  return parseMotors(await link.ask(MOTORS, encodeMotors(percent)))
}

/**
 * Tells one motor's ESC which of its two ways to turn, and to keep it. The motor is counted from
 * 0. The flight controller answers at once, and takes about 2.1 s more to do it: it ends the
 * motor test and sends every motor "stop" for 2 s first, as an ESC takes this only once its
 * motor has stopped turning. Resolves with what it says it is passing on. The ESC itself never
 * answers, so nothing here says which way the motor turns.
 */
export async function setMotorDirection(
  link: Link,
  motor: number,
  reversed: boolean,
): Promise<MotorDirection> {
  const data = await link.ask(DIRECTION, encodeDirection({ motor, reversed }), {
    isReply: isAboutMotor(motor),
  })
  return parseDirection(data)
}

/**
 * A reply about a setting starts with the setting's number. Checking it stops a late reply
 * about one setting from being taken for the next one's.
 */
function isAbout(index: number): (data: Uint8Array) => boolean {
  return (data) => data.length >= 2 && parseIndex(data) === index
}

/** DIRECTION's reply starts with the motor's number, for the same reason. */
function isAboutMotor(motor: number): (data: Uint8Array) => boolean {
  return (data) => data.length >= 1 && data[0] === motor
}
