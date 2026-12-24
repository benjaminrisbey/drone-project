/// <reference types="node" />
// The page's own code against the firmware's own code, on the PC. The firmware's settings link
// runs inside a small program (firmware/tests/settings_link/bridge.cpp) that takes bytes on its
// input and answers on its output, the way the board does over USB.
//
// These tests are skipped unless SETTINGS_LINK_BRIDGE names that program.
// scripts/check-settings-link.sh builds it and runs them.

import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process'
import { afterEach, describe, expect, it } from 'vitest'
import {
  calibrateAccelerometer,
  readFault,
  readStartUp,
  readLive,
  readSettings,
  resetToDefaults,
  save,
  sayHello,
  setMotorDirection,
  setValue,
  testMotors,
} from '../src/link/flight-controller.ts'
import { Link, type Transport } from '../src/link/link.ts'
import {
  DIRECTION,
  encodeIndex,
  MOTORS,
  SET,
  SETTING,
  type Setting,
} from '../src/link/messages.ts'
import { PacketReader } from '../src/link/msp.ts'
import {
  BUS_ERROR_FIELDS,
  UNDEFINED_INSTRUCTION_FIELDS,
} from './helpers/faults.ts'
import { examplePacket } from './helpers/packets.ts'
import {
  CLOCK_AND_DAMAGED_FIELDS,
  START_UP_FAILURES_FIELDS,
  STARTED_WELL_FIELDS,
} from './helpers/start-up.ts'

const bridgePath = process.env.SETTINGS_LINK_BRIDGE ?? ''
const REFUSED = { failure: 'refused' }
/** Long enough for the bridge to answer, when the right answer is none at all. */
const NO_ANSWER_WAIT_MS = 150

/** The firmware's settings link, running in the bridge program. */
class Board implements Transport {
  private readonly bridge: ChildProcessWithoutNullStreams
  private listener: (bytes: Uint8Array) => void = () => {}

  /** The arguments choose its state: see the top of firmware/tests/settings_link/bridge.cpp. */
  constructor(...bridgeArguments: string[]) {
    this.bridge = spawn(bridgePath, bridgeArguments)
    this.bridge.stdout.on('data', (bytes: Buffer) =>
      this.listener(new Uint8Array(bytes)),
    )
  }

  write(bytes: Uint8Array): Promise<void> {
    return new Promise((resolve, reject) => {
      this.bridge.stdin.write(bytes, (error) =>
        error ? reject(error) : resolve(),
      )
    })
  }

  onBytes(listener: (bytes: Uint8Array) => void): void {
    this.listener = listener
  }

  close(): Promise<void> {
    this.bridge.kill()
    return Promise.resolve()
  }

  /** Sends these bytes. Resolves with the bytes of the packet that answers, or null for none. */
  answerTo(bytes: Uint8Array): Promise<Uint8Array | null> {
    return new Promise((resolve) => {
      const reader = new PacketReader()
      const answer: number[] = []
      const timer = setTimeout(() => resolve(null), NO_ANSWER_WAIT_MS)
      this.onBytes((arrived) => {
        answer.push(...arrived)
        if (reader.read(arrived).length > 0) {
          clearTimeout(timer)
          resolve(Uint8Array.from(answer))
        }
      })
      void this.write(bytes)
    })
  }
}

let boards: Board[] = []

function board(...bridgeArguments: string[]): Board {
  const started = new Board(...bridgeArguments)
  boards.push(started)
  return started
}

afterEach(async () => {
  await Promise.all(boards.map((started) => started.close()))
  boards = []
})

/** A value part of the way between a setting's limits, as the 32-bit float it is sent as. */
function inside(setting: Setting): number {
  return Math.fround(setting.lowest + (setting.highest - setting.lowest) * 0.37)
}

describe.skipIf(bridgePath === '')('against the firmware’s own code', () => {
  describe('the example packets', () => {
    it.each(['hello', 'setting', 'set', 'save', 'reset'])(
      '%s: the firmware answers the example request with the example reply',
      async (name) => {
        const answer = await board().answerTo(examplePacket(`${name} request`))
        expect(answer).toEqual(examplePacket(`${name} reply`))
      },
    )

    it('set while armed: the firmware answers with the example refusal', async () => {
      const answer = await board('--armed').answerTo(
        examplePacket('set request'),
      )
      expect(answer).toEqual(examplePacket('set refusal'))
    })

    it.each([
      ['live reply', ['--live-example-1']],
      ['live reply armed', ['--live-example-2', '--changed']],
      ['live reply failsafe', ['--live-example-3']],
    ])(
      '%s: the firmware sends the same sample as the same bytes',
      async (name, bridgeArguments) => {
        const answer = await board(...bridgeArguments).answerTo(
          examplePacket('live request'),
        )
        expect(answer).toEqual(examplePacket(name))
      },
    )

    it.each([
      ['fault reply', []],
      ['fault reply undefined instruction', ['--fault-undefined-instruction']],
      ['fault reply bus error', ['--fault-bus-error']],
    ])(
      '%s: the firmware sends the same report as the same bytes',
      async (name, bridgeArguments) => {
        const answer = await board(...bridgeArguments).answerTo(
          examplePacket('fault request'),
        )
        expect(answer).toEqual(examplePacket(name))
      },
    )

    it.each([
      ['startup reply', []],
      ['startup reply failures', ['--startup-failures']],
      ['startup reply partly', ['--startup-partly']],
      ['startup reply clock', ['--startup-clock']],
    ])(
      '%s: the firmware sends the same report as the same bytes',
      async (name, bridgeArguments) => {
        const answer = await board(...bridgeArguments).answerTo(
          examplePacket('startup request'),
        )
        expect(answer).toEqual(examplePacket(name))
      },
    )

    it.each(['motors', 'motors stop'])(
      '%s: the firmware answers the example request with the example reply',
      async (name) => {
        const answer = await board().answerTo(examplePacket(`${name} request`))
        expect(answer).toEqual(examplePacket(`${name} reply`))
      },
    )

    it('motors while armed: the firmware answers with the example refusal', async () => {
      const answer = await board('--armed').answerTo(
        examplePacket('motors request'),
      )
      expect(answer).toEqual(examplePacket('motors refusal'))
    })

    it.each(['direction', 'direction normal'])(
      '%s: the firmware answers the example request with the example reply',
      async (name) => {
        const answer = await board().answerTo(examplePacket(`${name} request`))
        expect(answer).toEqual(examplePacket(`${name} reply`))
      },
    )

    it.each([
      ['calibrate reply measured', []],
      ['calibrate reply moved', ['--calibration-moved']],
      ['calibrate reply not level', ['--calibration-not-level']],
      ['calibrate refusal', ['--armed']],
    ])(
      '%s: the firmware answers the example request with it',
      async (name, how) => {
        const answer = await board(...how).answerTo(
          examplePacket('calibrate request'),
        )
        expect(answer).toEqual(examplePacket(name))
      },
    )

    it('direction while armed: the firmware answers with the example refusal', async () => {
      const answer = await board('--armed').answerTo(
        examplePacket('direction request'),
      )
      expect(answer).toEqual(examplePacket('direction refusal'))
    })
  })

  describe('what the page asks for', () => {
    it('hello: the version of the list, the board and the firmware', async () => {
      const hello = await sayHello(new Link(board()))
      expect(hello).toMatchObject({
        listVersion: 5,
        firmwareVersion: '0.1.0',
        board: 'TBS-LUCID-H7',
      })
      expect(hello.settingCount).toBeGreaterThan(0)
    })

    it('live: a board on the bench, with a clock that goes up', async () => {
      const link = new Link(board())
      const first = await readLive(link)
      const second = await readLive(link)

      expect(first).toMatchObject({
        state: 'disarmed',
        armBlock: 'no radio link',
        unsaved: false,
      })
      expect(second.timeMs).toBeGreaterThan(first.timeMs)
    })

    it('settings: numbered in order, each at its default inside its limits, in plain ASCII', async () => {
      const link = new Link(board())
      const settings = await readSettings(
        link,
        (await sayHello(link)).settingCount,
      )

      expect(settings.map((setting) => setting.index)).toEqual(
        settings.map((_, index) => index),
      )
      expect(new Set(settings.map((setting) => setting.name)).size).toBe(
        settings.length,
      )
      for (const setting of settings) {
        expect(setting.value).toBe(setting.default)
        expect(setting.default).toBeGreaterThanOrEqual(setting.lowest)
        expect(setting.default).toBeLessThanOrEqual(setting.highest)
        expect(setting.name).toMatch(/^[\x21-\x7e]+$/)
        expect(setting.unit).toMatch(/^[\x20-\x7e]*$/)
      }
    })

    it('set: every setting keeps a value inside its limits, moves one outside to the nearest limit, and refuses what isn’t a number', async () => {
      const link = new Link(board())
      const settings = await readSettings(
        link,
        (await sayHello(link)).settingCount,
      )

      for (const setting of settings) {
        const { index, lowest, highest } = setting
        expect(await setValue(link, index, highest * 2 + 1)).toBe(highest)
        expect(await setValue(link, index, lowest - 1)).toBe(lowest)
        await expect(setValue(link, index, NaN)).rejects.toMatchObject(REFUSED)
        await expect(setValue(link, index, Infinity)).rejects.toMatchObject(
          REFUSED,
        )
        expect(await setValue(link, index, inside(setting))).toBe(
          inside(setting),
        )
      }

      const readBack = await readSettings(link, settings.length)
      expect(readBack.map((setting) => setting.value)).toEqual(
        settings.map(inside),
      )
    })

    it('unsaved: live data says so after a set, not after a save, and again after a reset', async () => {
      const link = new Link(board())
      const unsaved = async () => (await readLive(link)).unsaved
      const [first] = await readSettings(link, 1)

      await setValue(link, 0, inside(first!))
      expect(await unsaved()).toBe(true)
      await save(link)
      expect(await unsaved()).toBe(false)
      // Back at the defaults, which are no longer what is saved.
      await resetToDefaults(link)
      expect(await unsaved()).toBe(true)
    })

    it('reset: every setting is back at its default', async () => {
      const link = new Link(board())
      const count = (await sayHello(link)).settingCount
      for (const setting of await readSettings(link, count)) {
        await setValue(link, setting.index, inside(setting))
      }

      await resetToDefaults(link)
      for (const setting of await readSettings(link, count)) {
        expect(setting.value).toBe(setting.default)
      }
    })

    it('refuses a setting past the end, a message off the list, and data cut short', async () => {
      const link = new Link(board())
      const count = (await sayHello(link)).settingCount

      await expect(link.ask(SETTING, encodeIndex(count))).rejects.toMatchObject(
        REFUSED,
      )
      await expect(setValue(link, count, 1)).rejects.toMatchObject(REFUSED)
      await expect(link.ask(0x5099)).rejects.toMatchObject(REFUSED)
      await expect(link.ask(SET, Uint8Array.of(0, 0, 1))).rejects.toMatchObject(
        REFUSED,
      )
      await expect(
        link.ask(MOTORS, Uint8Array.of(50, 0, 0, 0, 0, 0, 200)),
      ).rejects.toMatchObject(REFUSED)
      await expect(link.ask(DIRECTION, Uint8Array.of(1))).rejects.toMatchObject(
        REFUSED,
      )
    })

    it('fault: nothing to report from a board whose run before ended well', async () => {
      expect(await readFault(new Link(board()))).toBeNull()
    })

    it('fault: the report the page reads is the one the board kept', async () => {
      expect(await readFault(new Link(board('--fault-bus-error')))).toEqual(
        BUS_ERROR_FIELDS,
      )
      expect(
        await readFault(new Link(board('--fault-undefined-instruction'))),
      ).toEqual(UNDEFINED_INSTRUCTION_FIELDS)
    })

    it('startup: what started, and what became of the saved settings', async () => {
      expect(await readStartUp(new Link(board()))).toEqual(STARTED_WELL_FIELDS)
      expect(await readStartUp(new Link(board('--startup-failures')))).toEqual(
        START_UP_FAILURES_FIELDS,
      )
      expect(await readStartUp(new Link(board('--startup-clock')))).toEqual(
        CLOCK_AND_DAMAGED_FIELDS,
      )
    })

    it('motors: each is kept as asked up to 15 %, and held at 15 % above it', async () => {
      const link = new Link(board())
      expect(await testMotors(link, [0, 7.5, 15, 100])).toEqual([
        0, 7.5, 15, 15,
      ])
      expect(await testMotors(link, [0.1, 14.9, 15.1, 0])).toEqual([
        0.1, 14.9, 15, 0,
      ])
    })

    it('calibrate: the offsets are in use afterwards and the trims are 0, unsaved', async () => {
      const link = new Link(board('--trimmed'))
      const { settingCount } = await sayHello(link)
      const valueOf = async (name: string) =>
        (await readSettings(link, settingCount)).find(
          (setting) => setting.name === name,
        )?.value
      expect(await valueOf('angle.trim_roll_deg')).toBe(Math.fround(2.4))
      expect(await valueOf('accel.offset_g.x')).toBe(0)

      expect(await calibrateAccelerometer(link)).toBe('measured')
      expect(await valueOf('accel.offset_g.x')).toBe(Math.fround(0.028))
      expect(await valueOf('accel.offset_g.y')).toBe(Math.fround(-0.046))
      expect(await valueOf('accel.offset_g.z')).toBe(Math.fround(-0.012))
      expect(await valueOf('angle.trim_roll_deg')).toBe(0)
      expect(await valueOf('angle.trim_pitch_deg')).toBe(0)
      expect((await readLive(link)).unsaved).toBe(true)
    })

    it.each([
      ['moved', '--calibration-moved'],
      ['not level', '--calibration-not-level'],
    ] as const)(
      'calibrate: says when the quad %s, and nothing is changed',
      async (ending, how) => {
        const link = new Link(board(how))
        expect(await calibrateAccelerometer(link)).toBe(ending)
        expect((await readLive(link)).unsaved).toBe(false)
      },
    )

    // A board for each, as a board that is sending one direction refuses another.
    it('direction: the reply names the motor and the way it was asked for', async () => {
      expect(await setMotorDirection(new Link(board()), 1, true)).toEqual({
        motor: 1,
        reversed: true,
      })
      expect(await setMotorDirection(new Link(board()), 3, false)).toEqual({
        motor: 3,
        reversed: false,
      })
    })

    it('direction: refuses a motor past the fourth, and a way that is neither normal nor reversed', async () => {
      const link = new Link(board())

      await expect(setMotorDirection(link, 4, true)).rejects.toMatchObject(
        REFUSED,
      )
      await expect(
        link.ask(DIRECTION, Uint8Array.of(1, 2)),
      ).rejects.toMatchObject(REFUSED)
    })
  })

  describe.each(['armed', 'failsafe'] as const)('while %s', (state) => {
    it('says so in live data, refuses every change, and still lists its settings', async () => {
      const link = new Link(board(`--${state}`))

      expect((await readLive(link)).state).toBe(state)
      await expect(setValue(link, 0, 500)).rejects.toMatchObject(REFUSED)
      await expect(save(link)).rejects.toMatchObject(REFUSED)
      await expect(resetToDefaults(link)).rejects.toMatchObject(REFUSED)
      for (const setting of await readSettings(link, 3)) {
        expect(setting.value).toBe(setting.default)
      }
    })

    it('refuses the motor test, and still tells how the run before ended', async () => {
      const link = new Link(board(`--${state}`))

      await expect(testMotors(link, [5, 0, 0, 0])).rejects.toMatchObject(
        REFUSED,
      )
      expect(await readFault(link)).toBeNull()
    })

    it('refuses to set a motor’s direction', async () => {
      const link = new Link(board(`--${state}`))

      await expect(setMotorDirection(link, 1, true)).rejects.toMatchObject(
        REFUSED,
      )
    })
  })

  describe('a board that can’t store its settings', () => {
    it('refuses to save, and goes on saying they are unsaved', async () => {
      const link = new Link(board('--no-save'))
      const [first] = await readSettings(link, 1)
      await setValue(link, 0, inside(first!))

      await expect(save(link)).rejects.toMatchObject(REFUSED)
      expect((await readLive(link)).unsaved).toBe(true)
    })
  })

  describe('bytes that arrive badly', () => {
    const hello = examplePacket('hello request')
    const helloReply = examplePacket('hello reply')

    it('answers a request that has noise in front of it', async () => {
      const noisy = Uint8Array.of(0x00, 0xff, 0x24, 0x24, 0x58, 0x41, ...hello)
      expect(await board().answerTo(noisy)).toEqual(helloReply)
    })

    it('answers a request that arrives one byte at a time', async () => {
      const slow = board()
      const answers = []
      for (const byte of hello) {
        answers.push(await slow.answerTo(Uint8Array.of(byte)))
      }
      expect(answers.at(-1)).toEqual(helloReply)
      expect(answers.slice(0, -1).every((answer) => answer === null)).toBe(true)
    })

    it.each([
      ['a request with a wrong checksum', hello.with(-1, hello.at(-1)! ^ 1)],
      [
        'a request that claims 129 bytes of data',
        Uint8Array.of(0x24, 0x58, 0x3c, 0, 0x00, 0x50, 129, 0),
      ],
      ['a packet that starts $M, as the older MSP does', hello.with(1, 0x4d)],
      ['a reply, which is not a request', helloReply],
    ])(
      'gives no answer to %s, and answers the next good request',
      async (_what, bytes) => {
        const patient = board()
        expect(await patient.answerTo(bytes)).toBeNull()
        expect(await patient.answerTo(hello)).toEqual(helloReply)
      },
    )
  })
})
