// A pretend flight controller. It answers the settings link's messages the way the firmware
// should, so the page runs with no board plugged in, and the tests have something to talk to.

import type { Transport } from './link.ts'
import {
  CALIBRATE,
  DIRECTION,
  encodeCalibrate,
  encodeDirection,
  encodeFault,
  encodeStartUp,
  encodeHello,
  encodeLive,
  encodeMotors,
  encodeSet,
  encodeSetting,
  FAULT,
  STARTUP,
  HELLO,
  LIST_VERSION,
  LIVE,
  MOTORS,
  parseDirection,
  parseIndex,
  parseMotors,
  parseSet,
  RESET,
  SAVE,
  SET,
  SETTING,
  type CalibrateResult,
  type FaultReport,
  type StartUp,
  type Live,
  type MotorDirection,
  type SetValue,
  type Setting,
} from './messages.ts'
import { encodePacket, NO_DATA, PacketReader } from './msp.ts'

/** How much later each live sample says it is than the one before. */
const LIVE_STEP_MS = 100
/** It has been running for a minute when the page first meets it. */
const RUNNING_FOR_MS = 60_000
/** The most the motor test may spin a motor, as in the firmware. */
const MOTOR_TEST_MOST_PERCENT = 15
/** How long one MOTORS request keeps the motors turning, on its own clock. */
const MOTOR_TEST_HOLD_MS = 500
const MOTORS_STOPPED = [0, 0, 0, 0]
/** How long it takes to send an ESC a direction, as in the firmware, on its own clock. */
const DIRECTION_TAKES_MS = 2100

/**
 * What its pretend accelerometer reads beyond 1 g straight up, in g: the offsets a calibration
 * measures. The size of a real one's.
 */
export const PRETEND_ACCEL_OFFSETS = { x: 0.028, y: -0.046, z: -0.012 }

/** What FAULT says when the run before this start ended well. */
export const NO_FAULT: FaultReport = {
  happened: false,
  pc: 0,
  lr: 0,
  xpsr: 0,
  cfsr: 0,
  hfsr: 0,
  mmfar: 0,
  bfar: 0,
}

/** What STARTUP says when power came on, every part started and the saved settings loaded. */
export const STARTED_WELL: StartUp = {
  failed: [],
  savedSettings: 'loaded',
  restartedBy: 'power on',
}

export class PretendFlightController implements Transport {
  /** Unless it is disarmed it refuses every change, as the firmware does. */
  state: Live['state'] = 'disarmed'
  /** While unplugged it answers nothing. */
  unplugged = false
  /** The settings it holds now. */
  readonly settings: Setting[] = pretendSettings()
  /** The values SAVE has stored, in the settings' order: what a restart would bring back. */
  stored: number[] = this.settings.map((setting) => setting.value)
  /** How its run before this one ended, as FAULT tells it. Set it to try the fault notice. */
  fault: FaultReport = NO_FAULT
  /** How this run started, as STARTUP tells it. Set it to try the start-up notice. */
  startUp: StartUp = STARTED_WELL
  /** How a calibration of its accelerometer ends. Set it to try the page's other answers. */
  calibrationEnds: CalibrateResult = 'measured'
  /**
   * Set it to have SAVE fail though disarmed, as the firmware's does when its flash can't be
   * written: it refuses, and stores nothing.
   */
  storingFails = false
  /**
   * Whether each motor's pretend ESC turns its reversed way, motor 1 first. A direction change
   * tells the ESC at its end. The real firmware holds no such list: only the ESC knows.
   */
  readonly motorsReversed: boolean[] = [false, false, false, false]

  private readonly reader = new PacketReader()
  private listener: (bytes: Uint8Array) => void = () => {}
  private lostListener: () => void = () => {}
  private timeMs = RUNNING_FOR_MS
  /** What the last MOTORS asked for, as kept, and until when on its clock it holds. */
  private motorTest = { percent: MOTORS_STOPPED, untilMs: 0 }
  /** The direction change it is sending, and until when on its clock. Null while it sends none. */
  private directionChange: (MotorDirection & { untilMs: number }) | null = null

  write(bytes: Uint8Array): Promise<void> {
    for (const { direction, message, data } of this.reader.read(bytes)) {
      if (direction !== '<' || this.unplugged) continue
      const reply = this.replyTo(message, data)
      const answer = encodePacket(
        reply
          ? { direction: '>', message, data: reply }
          : { direction: '!', message, data: NO_DATA },
      )
      // The answer arrives a moment later, as it does from a real board.
      queueMicrotask(() => this.listener(answer))
    }
    return Promise.resolve()
  }

  onBytes(listener: (bytes: Uint8Array) => void): void {
    this.listener = listener
  }

  onLost(listener: () => void): void {
    this.lostListener = listener
  }

  /**
   * Its cable is pulled: it answers nothing more, and the link is told, as a USB port tells the
   * browser. (`unplugged` alone is a board that has stopped answering with its port still open.)
   */
  pullCable(): void {
    this.unplugged = true
    this.lostListener()
  }

  close(): Promise<void> {
    return Promise.resolve()
  }

  /**
   * As if the power went off and on: it holds what was saved, disarmed, with its clock at 0, its
   * motors stopped, and no fault to tell of, as a power cut clears what the fault handler kept.
   * Each motor still turns the way its ESC was last told, as an ESC keeps that. A direction
   * change that was still being sent is lost.
   */
  restart(): void {
    this.settings.forEach((setting, index) => {
      setting.value = this.stored[index] ?? setting.default
    })
    this.state = 'disarmed'
    this.timeMs = 0
    this.fault = NO_FAULT
    this.endMotorTest()
    this.directionChange = null
  }

  /** The data to reply with, or null to refuse. */
  private replyTo(message: number, data: Uint8Array): Uint8Array | null {
    try {
      switch (message) {
        case HELLO:
          return encodeHello({
            listVersion: LIST_VERSION,
            settingCount: this.settings.length,
            firmwareVersion: '0.0.0',
            board: 'pretend flight controller',
          })
        case LIVE:
          return encodeLive(this.nextLive())
        case FAULT:
          return encodeFault(this.fault)
        case STARTUP:
          return encodeStartUp(this.startUp)
        case SETTING: {
          const setting = this.settings[parseIndex(data)]
          return setting ? encodeSetting(setting) : null
        }
        case SET:
          return this.set(parseSet(data))
        case SAVE:
          // The firmware saves nothing while it is sending a direction change.
          if (this.state !== 'disarmed' || this.directionChange) return null
          // The firmware ends the motor test first. (It stores the settings over a second or
          // two and answers when it has; this pretend one stores them at once.)
          this.endMotorTest()
          // A save the flash failed is a refusal too, and the firmware's only other answer.
          if (this.storingFails) return null
          this.stored = this.settings.map((setting) => setting.value)
          return NO_DATA
        case RESET:
          if (this.state !== 'disarmed') return null
          for (const setting of this.settings) setting.value = setting.default
          return NO_DATA
        case MOTORS:
          return this.testMotors(parseMotors(data))
        case DIRECTION:
          return this.setDirection(parseDirection(data))
        case CALIBRATE:
          return this.calibrate()
        default:
          return null
      }
    } catch {
      // The request's data was too short to read, or held a value that means nothing.
      return null
    }
  }

  private set({ index, value }: SetValue): Uint8Array | null {
    const setting = this.settings[index]
    if (!setting || this.state !== 'disarmed' || !Number.isFinite(value)) {
      return null
    }
    setting.value = Math.min(Math.max(value, setting.lowest), setting.highest)
    return encodeSet({ index, value: setting.value })
  }

  private testMotors(percent: number[]): Uint8Array | null {
    if (this.state !== 'disarmed') return null
    if (this.directionChange) {
      // The firmware is sending every motor "stop" for the ESC's sake, and goes on doing so.
      this.endMotorTest()
      return encodeMotors(MOTORS_STOPPED)
    }
    const kept = percent.map((value) =>
      Math.min(value, MOTOR_TEST_MOST_PERCENT),
    )
    this.motorTest = {
      percent: kept,
      untilMs: this.timeMs + MOTOR_TEST_HOLD_MS,
    }
    return encodeMotors(kept)
  }

  private setDirection(asked: MotorDirection): Uint8Array | null {
    const { motor, reversed } = asked
    if (this.state !== 'disarmed' || motor >= this.motorsReversed.length) {
      return null
    }
    const sending = this.directionChange
    if (sending) {
      // The change it is sending may be asked for again, as after a lost reply. No other may.
      const same = sending.motor === motor && sending.reversed === reversed
      return same ? encodeDirection(asked) : null
    }
    // The firmware stops every motor first: an ESC takes this only once its motor has stopped.
    this.endMotorTest()
    this.directionChange = {
      motor,
      reversed,
      untilMs: this.timeMs + DIRECTION_TAKES_MS,
    }
    return encodeDirection(asked)
  }

  /**
   * The firmware measures for a second and answers when it has; this pretend one answers at
   * once. Measured, the offsets are in use and angle mode's trims are 0, and nothing is stored.
   */
  private calibrate(): Uint8Array | null {
    if (this.state !== 'disarmed' || this.directionChange) return null
    // The firmware ends the motor test first: a turning motor shakes the accelerometer.
    this.endMotorTest()
    if (this.calibrationEnds === 'measured') {
      const values: Record<string, number> = {
        'accel.offset_g.x': PRETEND_ACCEL_OFFSETS.x,
        'accel.offset_g.y': PRETEND_ACCEL_OFFSETS.y,
        'accel.offset_g.z': PRETEND_ACCEL_OFFSETS.z,
        'angle.trim_roll_deg': 0,
        'angle.trim_pitch_deg': 0,
      }
      for (const setting of this.settings) {
        const value = values[setting.name]
        if (value !== undefined) setting.value = Math.fround(value)
      }
    }
    return encodeCalibrate(this.calibrationEnds)
  }

  /** Once a direction change has had its time, the pretend ESC has been told. */
  private finishDirectionChange(): void {
    const change = this.directionChange
    if (!change || this.timeMs < change.untilMs) return
    this.motorsReversed[change.motor] = change.reversed
    this.directionChange = null
  }

  /** What the motors are sent now: the motor test's values while they hold, else nothing. */
  private motorsNow(): number[] {
    // Arming ends the test, and it doesn't come back on disarming.
    if (this.state !== 'disarmed') this.endMotorTest()
    return this.timeMs < this.motorTest.untilMs
      ? this.motorTest.percent
      : MOTORS_STOPPED
  }

  private endMotorTest(): void {
    this.motorTest = { percent: MOTORS_STOPPED, untilMs: 0 }
  }

  /** A quad sitting on the bench, rocking a little so the numbers can be seen to move. */
  private nextLive(): Live {
    this.timeMs += LIVE_STEP_MS
    this.finishDirectionChange()
    const seconds = this.timeMs / 1000
    return {
      timeMs: this.timeMs,
      state: this.state,
      armBlock: this.state === 'disarmed' ? 'no radio link' : 'nothing',
      radioLinkUp: this.state === 'armed',
      angleMode: true,
      sensorFault: false,
      unsaved: this.settings.some(
        (setting, index) => setting.value !== this.stored[index],
      ),
      flightLog: 'ready',
      attitudeDeg: {
        roll: 2 * Math.sin(seconds),
        pitch: 1.5 * Math.cos(seconds / 1.3),
        yaw: 90,
      },
      gyroDps: {
        roll: 2 * Math.cos(seconds),
        pitch: (-1.5 / 1.3) * Math.sin(seconds / 1.3),
        yaw: 0,
      },
      rateTargetDps: { roll: 0, pitch: 0, yaw: 0 },
      motorsPercent: [...this.motorsNow()],
      batteryV: 16.8,
      slowestStepUs: 180,
      missedSteps: 0,
      logFramesDropped: 0,
      logWriteRetries: 0,
      cardStarts: 0,
      motorFramesSkipped: 0,
      motorRestarts: 0,
      channelsUs: [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500],
    }
  }
}

/**
 * The settings the flight controller's code has today, with its defaults. The limits are made
 * up: the real list, with real limits, is whatever the firmware sends.
 */
function pretendSettings(): Setting[] {
  const settings: Setting[] = []
  const add = (
    name: string,
    unit: string,
    lowest: number,
    highest: number,
    initial: number,
  ) => {
    // Values travel as 32-bit floats, so that is how they are held.
    settings.push({
      index: settings.length,
      name,
      unit,
      value: Math.fround(initial),
      lowest: Math.fround(lowest),
      highest: Math.fround(highest),
      default: Math.fround(initial),
    })
  }

  add('gyro_cutoff_hz', 'Hz', 0, 500, 60)
  for (const axis of ['roll', 'pitch', 'yaw']) {
    add(`rates.max_rate_dps.${axis}`, 'deg/s', 100, 2000, 670)
  }
  for (const axis of ['roll', 'pitch', 'yaw']) {
    const isYaw = axis === 'yaw'
    const isPitch = axis === 'pitch'
    add(`rates.${axis}.kp`, '', 0, 0.008, isPitch ? 0.00151 : 0.00144)
    add(`rates.${axis}.ki`, '', 0, 0.05, isPitch ? 0.0205 : 0.0196)
    add(
      `rates.${axis}.kd`,
      '',
      0,
      0.00013,
      isYaw ? 0 : isPitch ? 0.000018 : 0.000016,
    )
    add(`rates.${axis}.i_limit`, '', 0, 1, isYaw ? 0.32 : 0.4)
    add(`rates.${axis}.output_limit`, '', 0, 1, isYaw ? 0.4 : 0.5)
    add(`rates.${axis}.d_cutoff_hz`, 'Hz', 0, 500, 50)
  }
  add('rates.i_throttle_min', '', 0, 0.5, 0.05)
  add('angle.max_tilt_deg', 'deg', 10, 80, 55)
  add('angle.kp', '', 1, 20, 6)
  add('angle.max_rate_dps', 'deg/s', 50, 1000, 300)
  add('motor_idle', '', 0, 0.2, 0.055)
  add('angle.trim_roll_deg', 'deg', -10, 10, 0)
  add('angle.trim_pitch_deg', 'deg', -10, 10, 0)
  for (const axis of ['roll', 'pitch', 'yaw']) {
    add(`rates.center_dps.${axis}`, 'deg/s', 10, 2000, 70)
  }
  for (const axis of ['roll', 'pitch', 'yaw']) {
    add(`rates.expo.${axis}`, '', 0, 1, 0)
  }
  for (const axis of ['roll', 'pitch', 'yaw']) {
    add(
      `rates.${axis}.kf`,
      '',
      0,
      0.00007,
      axis === 'pitch' ? 0.0000086 : 0.0000083,
    )
  }
  add('rates.iterm_relax_cutoff_hz', 'Hz', 0, 50, 15)
  add('rates.tpa_rate', '', 0, 1, 0.65)
  add('rates.tpa_breakpoint', '', 0, 0.99, 0.35)
  add('sticks.smoothing_factor', '', 0, 250, 30)
  for (const axis of ['x', 'y', 'z']) {
    add(`accel.offset_g.${axis}`, 'g', -0.2, 0.2, 0)
  }
  return settings
}
