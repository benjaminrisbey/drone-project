// @vitest-environment jsdom
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import indexHtml from '../../index.html?raw'
import type { Transport } from '../../src/link/link.ts'
import {
  CALIBRATE,
  DIRECTION,
  encodeHello,
  encodeMotors,
  HELLO,
  MOTORS,
  parseDirection,
  parseMotors,
  parseSet,
  SET,
  SETTING,
  type MotorDirection,
  type Setting,
} from '../../src/link/messages.ts'
import { encodePacket, PacketReader } from '../../src/link/msp.ts'
import { startPage, type PageParts } from '../../src/page/page.ts'
import { PretendFlightController } from '../../src/link/pretend.ts'
import { UNDEFINED_INSTRUCTION_FIELDS } from '../helpers/faults.ts'
import { START_UP_FAILURES_FIELDS } from '../helpers/start-up.ts'
import { examplePacket } from '../helpers/packets.ts'
import { TestTransport } from '../helpers/transport.ts'
import { showValue, showWithUnit } from '../../src/page/values.ts'

let pretend: PretendFlightController
let savedFiles: { fileName: string; text: string }[]
/** Takes the page that is open off the document, so that it hears no more of its events. */
let stopPage: () => void = () => {}

/** Puts index.html on the page and starts it, with the pretend flight controller behind both buttons. */
function openPage(parts: Partial<PageParts> = {}): void {
  stopPage()
  const parsed = new DOMParser().parseFromString(indexHtml, 'text/html')
  document.body.innerHTML = parsed.body.innerHTML
  stopPage = startPage({
    openUsb: async () => pretend,
    openPretend: () => pretend,
    saveTextFile: (fileName, text) => savedFiles.push({ fileName, text }),
    ...parts,
  })
}

function element<T extends HTMLElement = HTMLElement>(id: string): T {
  const found = document.getElementById(id)
  if (!found) throw new Error(`the page has no element with id="${id}"`)
  return found as T
}

function button(id: string): HTMLButtonElement {
  return element<HTMLButtonElement>(id)
}

/** The box for the setting with this name. */
function box(name: string): HTMLInputElement {
  const input = document.querySelector<HTMLInputElement>(
    `input[name="${name}"]`,
  )
  if (!input) throw new Error(`the page has no box for ${name}`)
  return input
}

function type(name: string, text: string): void {
  box(name).value = text
  box(name).dispatchEvent(new Event('input', { bubbles: true }))
}

/** The value the pretend flight controller holds for this setting. */
function held(name: string): number {
  return pretend.settings.find((setting) => setting.name === name)!.value
}

function text(id: string): string {
  return element(id).textContent?.replace(/\s+/g, ' ').trim() ?? ''
}

function isConnected(): boolean {
  return !element('connected').hidden
}

function boxesAreLocked(): boolean {
  return element<HTMLFieldSetElement>('setting-groups').disabled
}

/** The rows of the list of changes, each as its three cells' text. */
function listedChanges(): string[][] {
  return [...element('change-rows').children].map((row) =>
    [...row.children].map((cell) => cell.textContent ?? ''),
  )
}

async function connect(buttonId = 'connect-pretend'): Promise<void> {
  button(buttonId).click()
  await vi.waitFor(() => expect(isConnected()).toBe(true))
}

async function noteSays(part: string): Promise<void> {
  await vi.waitFor(() => expect(text('note')).toContain(part))
}

/** Waits for a live reading to show or hide the warning about unsaved settings. */
async function unsavedWarningIs(shown: boolean): Promise<void> {
  await vi.waitFor(() => expect(element('unsaved').hidden).toBe(!shown))
}

/**
 * Calls `seen` with each message's number and its data, just after the pretend flight
 * controller gets it.
 */
function watchRequests(
  seen: (message: number, data: Uint8Array) => void,
): void {
  const reader = new PacketReader()
  const realWrite = pretend.write.bind(pretend)
  vi.spyOn(pretend, 'write').mockImplementation(async (bytes) => {
    await realWrite(bytes)
    for (const packet of reader.read(bytes)) seen(packet.message, packet.data)
  })
}

beforeEach(() => {
  pretend = new PretendFlightController()
  savedFiles = []
})

afterEach(() => {
  // Stops the page asking for live data.
  const disconnect = document.getElementById('disconnect')
  if (disconnect && !disconnect.hidden) disconnect.click()
  // Every test's page is in the one document, and would go on hearing its events.
  stopPage()
  stopPage = () => {}
  vi.restoreAllMocks()
  vi.useRealTimers()
})

describe('before connecting', () => {
  it('says it is not connected and shows only the two ways to connect', () => {
    openPage()
    expect(text('status')).toBe('Not connected.')
    expect(isConnected()).toBe(false)
    expect(button('disconnect').hidden).toBe(true)
    expect(button('connect-usb').hidden).toBe(false)
    expect(button('connect-pretend').hidden).toBe(false)
  })

  it('says to use another browser when this one has no USB serial ports', () => {
    openPage({ openUsb: null })
    expect(button('connect-usb').disabled).toBe(true)
    expect(text('status')).toContain('use Chrome or Edge')
    expect(button('connect-pretend').disabled).toBe(false)
  })
})

describe('connecting', () => {
  it('says what it is connected to and makes a box for every setting', async () => {
    openPage()
    await connect()

    expect(text('status')).toBe(
      'Connected to pretend flight controller, firmware 0.0.0.',
    )
    expect(document.querySelectorAll('#settings input')).toHaveLength(
      pretend.settings.length,
    )
    expect(box('angle.max_tilt_deg').value).toBe('55')
    expect(box('rates.roll.kp').value).toBe('0.00144')
  })

  it('swaps the ways to connect for a way to disconnect', async () => {
    openPage()
    await connect()

    expect(button('connect-usb').hidden).toBe(true)
    expect(button('connect-pretend').hidden).toBe(true)
    expect(button('disconnect').hidden).toBe(false)
  })

  it('shows live readings from the start', async () => {
    openPage()
    await connect()

    expect(text('live')).toContain('disarmed')
    expect(text('live')).toContain('no radio link')
  })

  it('connects over USB with the port the user picks', async () => {
    const openUsb = vi.fn(async (): Promise<Transport> => pretend)
    openPage({ openUsb })
    await connect('connect-usb')

    expect(openUsb).toHaveBeenCalledOnce()
    expect(text('status')).toContain('Connected to pretend flight controller')
  })

  it('says so when no port is picked', async () => {
    const noChoice = new DOMException('No port selected.', 'NotFoundError')
    openPage({ openUsb: () => Promise.reject(noChoice) })
    button('connect-usb').click()

    await vi.waitFor(() => expect(text('status')).toBe('No port was chosen.'))
    expect(isConnected()).toBe(false)
    expect(button('connect-usb').disabled).toBe(false)
  })

  it('asks whether it is our firmware when nothing answers', async () => {
    vi.useFakeTimers()
    pretend.unplugged = true
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(text('status')).toBe('Connecting...')
    expect(button('connect-pretend').disabled).toBe(true)

    await vi.advanceTimersByTimeAsync(600)
    expect(text('status')).toBe(
      'Nothing answered on that port. Is it running our firmware?',
    )
    expect(isConnected()).toBe(false)
    expect(button('connect-pretend').disabled).toBe(false)
  })

  it('asks whether it is our firmware when the hello is refused', async () => {
    vi.useFakeTimers()
    const otherFirmware = new TestTransport()
    openPage({ openPretend: () => otherFirmware })
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    otherFirmware.answer('!', HELLO)
    await vi.advanceTimersByTimeAsync(0)

    expect(text('status')).toBe(
      "What is on that port doesn't know our messages. Is it running our firmware?",
    )
    expect(otherFirmware.closed).toBe(true)
  })

  it('says which versions differ when the firmware speaks a newer message list', async () => {
    vi.useFakeTimers()
    const transport = new TestTransport()
    openPage({ openPretend: () => transport })
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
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
    await vi.advanceTimersByTimeAsync(0)

    expect(text('status')).toBe(
      'This page speaks version 4 of the message list, and the firmware speaks version 5.',
    )
    expect(transport.closed).toBe(true)
  })

  it('shows a drone that is already armed as locked from the start', async () => {
    pretend.state = 'armed'
    openPage()
    await connect()

    expect(element('locked').hidden).toBe(false)
    expect(boxesAreLocked()).toBe(true)
  })

  it('warns at once when the flight controller already holds unsaved settings', async () => {
    openPage()
    await connect()
    type('angle.kp', '7')
    button('write').click()
    await noteSays('Wrote 1 change.')

    button('disconnect').click()
    await connect()
    expect(element('unsaved').hidden).toBe(false)
    expect(box('angle.kp').value).toBe('7')
  })

  it('notices a restart that happens while the settings are being read', async () => {
    vi.useFakeTimers()
    let restarted = false
    watchRequests((message) => {
      if (message === SETTING && !restarted) {
        restarted = true
        pretend.restart()
      }
    })
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)

    await vi.advanceTimersByTimeAsync(150)
    expect(text('status')).toBe(
      'The flight controller restarted. Connect again to see its settings.',
    )
    expect(isConnected()).toBe(false)
  })
})

describe('changing a setting', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  it('starts with nothing changed and nothing to write', () => {
    expect(element('no-changes').hidden).toBe(false)
    expect(element('changes').hidden).toBe(true)
    expect(button('write').disabled).toBe(true)
    expect(button('discard').disabled).toBe(true)
  })

  it('lists a typed value beside the value now, and sends nothing yet', () => {
    type('angle.max_tilt_deg', '60')

    expect(listedChanges()).toEqual([
      ['angle.max_tilt_deg', '55 deg', '60 deg'],
    ])
    expect(element('changes').hidden).toBe(false)
    expect(element('no-changes').hidden).toBe(true)
    expect(button('write').textContent).toBe('Write 1 change')
    expect(button('write').disabled).toBe(false)
    expect(held('angle.max_tilt_deg')).toBe(55)
  })

  it('takes a change off the list when the old value is typed back', () => {
    type('angle.max_tilt_deg', '60')
    type('angle.max_tilt_deg', '55')

    expect(listedChanges()).toEqual([])
    expect(button('write').disabled).toBe(true)
  })

  it('won’t write while any box holds something that can’t be sent', () => {
    type('angle.kp', '7')
    type('angle.max_tilt_deg', '95')

    expect(button('write').disabled).toBe(true)
    expect(box('angle.max_tilt_deg').getAttribute('aria-invalid')).toBe('true')
    expect(listedChanges()).toEqual([['angle.kp', '6', '7']])
    expect(button('discard').disabled).toBe(false)
  })

  it('holds back Save and the backup file while a change is waiting, as they take what the flight controller holds', () => {
    expect(button('save').disabled).toBe(false)
    expect(button('backup').disabled).toBe(false)

    type('angle.kp', '7')
    expect(button('save').disabled).toBe(true)
    expect(button('backup').disabled).toBe(true)

    type('angle.kp', 'abc')
    expect(button('save').disabled).toBe(true)

    button('discard').click()
    expect(button('save').disabled).toBe(false)
    expect(button('backup').disabled).toBe(false)
  })

  it('discards what was typed', () => {
    type('angle.kp', '7')
    type('angle.max_tilt_deg', 'abc')
    button('discard').click()

    expect(box('angle.kp').value).toBe('6')
    expect(box('angle.max_tilt_deg').value).toBe('55')
    expect(listedChanges()).toEqual([])
    expect(button('write').disabled).toBe(true)
  })

  it('does not send the form anywhere when Enter is pressed in a box', () => {
    const submit = new Event('submit', { cancelable: true })
    element('settings').dispatchEvent(submit)
    expect(submit.defaultPrevented).toBe(true)
  })
})

describe('writing', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  /** Counts the SET messages the pretend flight controller is sent. */
  function countSets(): { count: number } {
    const sets = { count: 0 }
    watchRequests((message) => {
      if (message === SET) sets.count++
    })
    return sets
  }

  it('sends each change, then shows what the flight controller holds', async () => {
    type('angle.max_tilt_deg', '60')
    type('rates.roll.kp', '0.006')
    button('write').click()

    await noteSays('Wrote 2 changes.')
    expect(held('angle.max_tilt_deg')).toBe(60)
    expect(held('rates.roll.kp')).toBe(Math.fround(0.006))
    expect(box('angle.max_tilt_deg').value).toBe('60')
    expect(box('rates.roll.kp').value).toBe('0.006')
    expect(listedChanges()).toEqual([])
    expect(button('write').disabled).toBe(true)
  })

  it('warns that the flight controller now holds settings it has not saved', async () => {
    expect(element('unsaved').hidden).toBe(true)
    type('angle.kp', '7')
    button('write').click()

    await noteSays('Wrote 1 change.')
    await unsavedWarningIs(true)
    expect(pretend.stored).not.toContain(7)
  })

  it('says so when the flight controller keeps a different value', async () => {
    // The firmware's limit turns out to be tighter than the one it listed.
    pretend.settings.find(
      (setting) => setting.name === 'angle.max_tilt_deg',
    )!.highest = 58
    type('angle.max_tilt_deg', '60')
    button('write').click()

    await noteSays('angle.max_tilt_deg was kept as 58.')
    expect(box('angle.max_tilt_deg').value).toBe('58')
  })

  it('writes once when Write is pressed twice', async () => {
    const sets = countSets()
    type('angle.kp', '7')
    button('write').click()
    button('write').click()

    await noteSays('Wrote 1 change.')
    expect(sets.count).toBe(1)
  })

  it('writes once even when a second press gets past the button', async () => {
    const sets = countSets()
    type('angle.kp', '7')
    // Unlike click(), an event sent straight to the button reaches it while it is disabled.
    button('write').dispatchEvent(new Event('click'))
    button('write').dispatchEvent(new Event('click'))

    await noteSays('Wrote 1 change.')
    expect(sets.count).toBe(1)
  })

  it('holds everything still while it writes', async () => {
    type('angle.kp', '7')
    button('write').click()

    expect(boxesAreLocked()).toBe(true)
    expect(button('write').disabled).toBe(true)
    expect(button('disconnect').disabled).toBe(true)
    await noteSays('Wrote 1 change.')
    expect(boxesAreLocked()).toBe(false)
    expect(button('disconnect').disabled).toBe(false)
  })

  it('says the flight controller refused, and shows what it still holds', async () => {
    type('angle.kp', '7')
    // Armed a moment ago: the page hasn't heard yet.
    pretend.state = 'armed'
    button('write').click()

    await noteSays('The flight controller refused.')
    expect(held('angle.kp')).toBe(6)
    expect(box('angle.kp').value).toBe('6')
  })
})

describe('when an answer is lost during a write', () => {
  it('closes the link, even if answers come again later', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    // The write itself is answered, and then nothing is for a while.
    watchRequests((message) => {
      if (message === SET) pretend.unplugged = true
    })
    type('angle.kp', '7')
    button('write').click()
    await vi.advanceTimersByTimeAsync(600)
    pretend.unplugged = false
    await vi.advanceTimersByTimeAsync(600)

    // The value was written, but the page could not read it back.
    expect(held('angle.kp')).toBe(7)
    expect(text('status')).toBe(
      "The flight controller didn't answer. The link is closed.",
    )
    expect(isConnected()).toBe(false)
  })
})

describe('saving and resetting', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  it('save stores what the flight controller holds', async () => {
    type('angle.kp', '7')
    button('write').click()
    await noteSays('Wrote 1 change.')
    await unsavedWarningIs(true)

    button('save').click()
    await noteSays('Saved.')
    expect(pretend.stored).toContain(7)
    await unsavedWarningIs(false)
  })

  it('says the save failed, and not that the drone is armed, when a save is refused while disarmed', async () => {
    pretend.storingFails = true
    button('save').click()

    await noteSays('Not saved, though the drone is disarmed')
    expect(text('note')).toContain('its flash memory failed')
    expect(text('note')).toContain('Press Save again in a few seconds.')
    expect(text('note')).not.toContain('It refuses changes unless')
    // Let go again, for that second press.
    await vi.waitFor(() => expect(button('save').disabled).toBe(false))
    expect(boxesAreLocked()).toBe(false)

    pretend.storingFails = false
    button('save').click()
    await noteSays('Saved.')
  })

  it('says the drone is armed when that is why a save was refused, and locks the settings', async () => {
    // It armed since the last live reading, so the page hadn't locked Save yet.
    pretend.state = 'armed'
    expect(button('save').disabled).toBe(false)
    button('save').click()

    await noteSays(
      'Not saved: the drone is armed or in failsafe. It saves only while disarmed.',
    )
    expect(boxesAreLocked()).toBe(true)
    expect(element('locked').hidden).toBe(false)
  })

  it('reset asks first, then puts every setting back to its default', async () => {
    const confirm = vi.spyOn(window, 'confirm').mockReturnValue(true)
    type('angle.kp', '7')
    button('write').click()
    await noteSays('Wrote 1 change.')
    button('save').click()
    await noteSays('Saved.')
    type('angle.max_tilt_deg', '60')

    button('reset').click()
    await noteSays('Every setting is back at its default.')
    expect(confirm).toHaveBeenCalledOnce()
    expect(held('angle.kp')).toBe(6)
    expect(box('angle.kp').value).toBe('6')
    expect(box('angle.max_tilt_deg').value).toBe('55')
    // The saved 7 is still what a restart would bring back.
    await unsavedWarningIs(true)
  })

  it('reset does nothing when the answer is no', async () => {
    vi.spyOn(window, 'confirm').mockReturnValue(false)
    type('angle.kp', '7')
    button('write').click()
    await noteSays('Wrote 1 change.')

    button('reset').click()
    await new Promise((resolve) => setTimeout(resolve, 20))
    expect(held('angle.kp')).toBe(7)
    expect(text('note')).toBe('Wrote 1 change.')
  })
})

describe('measuring level', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  it('shows the offsets the flight controller measured, and the trims at 0', async () => {
    type('angle.trim_roll_deg', '2.4')
    type('angle.trim_pitch_deg', '-1.4')
    button('write').click()
    await noteSays('Wrote 2 changes.')
    button('save').click()
    await noteSays('Saved.')
    const stored = [...pretend.stored]

    button('calibrate').click()
    await noteSays('Measured.')
    expect(box('accel.offset_g.x').value).toBe('0.028')
    expect(box('accel.offset_g.y').value).toBe('-0.046')
    expect(box('accel.offset_g.z').value).toBe('-0.012')
    expect(box('angle.trim_roll_deg').value).toBe('0')
    expect(box('angle.trim_pitch_deg').value).toBe('0')
    expect(listedChanges()).toEqual([])
    // In memory only, until Save.
    expect(pretend.stored).toEqual(stored)
    await unsavedWarningIs(true)

    button('save').click()
    await noteSays('Saved.')
    expect(pretend.stored).toContain(Math.fround(0.028))
    await unsavedWarningIs(false)
  })

  it.each([
    ['moved', 'the quad moved'],
    ['not level', 'not standing level'],
  ] as const)(
    'says when the quad %s, and shows nothing changed',
    async (ending, words) => {
      pretend.calibrationEnds = ending

      button('calibrate').click()
      await noteSays(words)
      expect(text('note')).toContain('Nothing was changed.')
      expect(box('accel.offset_g.x').value).toBe('0')
      await unsavedWarningIs(false)
    },
  )

  it('says why when the flight controller refuses', async () => {
    // Armed since the last live reading, so the button is still there to press.
    pretend.state = 'armed'
    button('calibrate').click()
    await noteSays('It could not measure')
    expect(held('accel.offset_g.x')).toBe(0)
  })

  it('can’t be pressed over a change that is still being typed', () => {
    expect(button('calibrate').disabled).toBe(false)
    type('angle.kp', '7')
    expect(button('calibrate').disabled).toBe(true)
    button('discard').click()
    expect(button('calibrate').disabled).toBe(false)
  })

  it('holds the controls still while it measures', async () => {
    // The board keeps CALIBRATE's answer back until the test lets it go.
    let letGo: () => void = () => {}
    const reader = new PacketReader()
    const realWrite = pretend.write.bind(pretend)
    vi.spyOn(pretend, 'write').mockImplementation(async (bytes) => {
      if (reader.read(bytes).some((packet) => packet.message === CALIBRATE)) {
        letGo = () => void realWrite(bytes)
      } else {
        void realWrite(bytes)
      }
    })

    button('calibrate').click()
    await vi.waitFor(() =>
      expect(text('note')).toBe('Measuring. Keep the quad still.'),
    )
    expect(button('calibrate').disabled).toBe(true)
    expect(button('save').disabled).toBe(true)
    expect(boxesAreLocked()).toBe(true)

    letGo()
    await noteSays('Measured.')
    expect(button('calibrate').disabled).toBe(false)
    expect(boxesAreLocked()).toBe(false)
  })
})

describe('while the drone is not disarmed', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  it.each(['armed', 'failsafe'] as const)(
    'locks the settings while %s, and unlocks when disarmed',
    async (state) => {
      pretend.state = state

      await vi.waitFor(() => expect(element('locked').hidden).toBe(false))
      expect(boxesAreLocked()).toBe(true)
      expect(button('save').disabled).toBe(true)
      expect(button('reset').disabled).toBe(true)
      expect(button('calibrate').disabled).toBe(true)
      expect(element<HTMLInputElement>('restore').disabled).toBe(true)
      // Looking is still allowed.
      expect(button('backup').disabled).toBe(false)

      pretend.state = 'disarmed'
      await vi.waitFor(() => expect(element('locked').hidden).toBe(true))
      expect(boxesAreLocked()).toBe(false)
      expect(button('save').disabled).toBe(false)
    },
  )

  it('won’t write a change that was typed before it armed', async () => {
    type('angle.kp', '7')
    expect(button('write').disabled).toBe(false)

    pretend.state = 'armed'
    await vi.waitFor(() => expect(element('locked').hidden).toBe(false))
    expect(button('write').disabled).toBe(true)

    pretend.state = 'disarmed'
    await vi.waitFor(() => expect(element('locked').hidden).toBe(true))
    expect(button('write').disabled).toBe(false)
    expect(listedChanges()).toEqual([['angle.kp', '6', '7']])
  })
})

describe('when the link is lost', () => {
  it('says so and goes back to not connected', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)

    pretend.unplugged = true
    await vi.advanceTimersByTimeAsync(1000)

    expect(text('status')).toBe(
      "The flight controller didn't answer. The link is closed.",
    )
    expect(isConnected()).toBe(false)
    expect(button('connect-pretend').hidden).toBe(false)
  })

  it('closes at once when the cable is pulled, even while a save waits for its answer', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)

    // The save's answer never comes. It is given 15 s, and then a second try.
    pretend.unplugged = true
    button('save').click()
    await vi.advanceTimersByTimeAsync(1000)
    expect(isConnected()).toBe(true)
    expect(button('disconnect').disabled).toBe(true)

    // The port tells the page it has gone, and the page is closed within one live reading's
    // wait: not held still, saying "Connected", until both tries have run out.
    pretend.pullCable()
    await vi.advanceTimersByTimeAsync(100)
    expect(isConnected()).toBe(false)
    expect(text('status')).toBe(
      "The flight controller didn't answer. The link is closed.",
    )
    expect(button('connect-pretend').hidden).toBe(false)
    expect(button('connect-pretend').disabled).toBe(false)
  })

  it('closes at once when the cable is pulled while nothing is asked', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)

    pretend.pullCable()
    await vi.advanceTimersByTimeAsync(100)
    expect(isConnected()).toBe(false)
  })
})

describe('when the flight controller restarts', () => {
  it('closes the link, because it may hold its saved settings again', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(300)
    type('angle.kp', '7')
    button('write').click()
    await vi.advanceTimersByTimeAsync(300)
    expect(held('angle.kp')).toBe(7)

    pretend.restart()
    await vi.advanceTimersByTimeAsync(300)

    expect(text('status')).toBe(
      'The flight controller restarted. Connect again to see its settings.',
    )
    expect(isConnected()).toBe(false)

    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(300)
    expect(box('angle.kp').value).toBe('6')
  })
})

describe('disconnecting', () => {
  it('goes back to not connected, and can connect again', async () => {
    openPage()
    await connect()
    type('angle.kp', '7')

    button('disconnect').click()
    expect(text('status')).toBe('Not connected.')
    expect(isConnected()).toBe(false)

    await connect()
    expect(document.querySelectorAll('#settings input')).toHaveLength(
      pretend.settings.length,
    )
    expect(box('angle.kp').value).toBe('6')
    expect(listedChanges()).toEqual([])
  })

  it('closes the port', async () => {
    const close = vi.spyOn(pretend, 'close')
    openPage()
    await connect()
    expect(close).not.toHaveBeenCalled()

    button('disconnect').click()
    expect(close).toHaveBeenCalledOnce()
  })

  it('leaves the next connection alone when the old one’s last question fails', async () => {
    vi.useFakeTimers()
    openPage()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)

    // The old connection asks for live data and gets no answer in time.
    pretend.unplugged = true
    await vi.advanceTimersByTimeAsync(150)
    button('disconnect').click()
    pretend.unplugged = false
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)

    // The old connection's question runs out of time. The new connection must not suffer.
    await vi.advanceTimersByTimeAsync(1000)
    expect(isConnected()).toBe(true)
    expect(text('status')).toContain('Connected to')
  })
})

describe('the backup file', () => {
  beforeEach(async () => {
    openPage()
    await connect()
  })

  /** Chooses a file in the page's file box. */
  function chooseFile(file: {
    name: string
    size?: number
    text: () => Promise<string>
  }) {
    Object.defineProperty(element('restore'), 'files', {
      configurable: true,
      value: [file],
    })
    element('restore').dispatchEvent(new Event('change'))
  }

  function chooseFileHolding(fileName: string, contents: string): void {
    chooseFile({ name: fileName, text: async () => contents })
  }

  it('saves every setting the flight controller holds as a line of text', () => {
    button('backup').click()

    expect(savedFiles).toHaveLength(1)
    expect(savedFiles[0]?.fileName).toBe('drone-settings.txt')
    const lines = savedFiles[0]!.text.trimEnd().split('\n')
    expect(lines).toHaveLength(pretend.settings.length + 1)
    expect(lines).toContain('angle.max_tilt_deg = 55')
    expect(lines).toContain('rates.roll.kp = 0.00144')
  })

  it('loads a file’s values as changes still to be written', async () => {
    chooseFileHolding('tuned.txt', 'angle.kp = 7\nangle.max_tilt_deg = 60\n')

    await noteSays('Loaded 2 settings from tuned.txt.')
    expect(text('note')).toContain('Nothing is sent until you press Write.')
    expect(listedChanges()).toEqual([
      ['angle.max_tilt_deg', '55 deg', '60 deg'],
      ['angle.kp', '6', '7'],
    ])
    expect(held('angle.kp')).toBe(6)
  })

  it('names the settings the flight controller does not have, and the lines it could not read', async () => {
    chooseFileHolding('old.txt', 'angle.kp = 7\nold.setting = 3\nnot a line\n')

    await noteSays('Loaded 1 setting from old.txt.')
    expect(text('note')).toContain('The flight controller has no old.setting.')
    expect(text('note')).toContain("These lines couldn't be read: not a line.")
  })

  it('marks a loaded value that is outside the limits, so it can’t be written', async () => {
    chooseFileHolding('wild.txt', 'angle.max_tilt_deg = 500\n')

    await noteSays('Loaded 1 setting')
    expect(box('angle.max_tilt_deg').getAttribute('aria-invalid')).toBe('true')
    expect(button('write').disabled).toBe(true)
  })

  it('says so when the file can’t be read', async () => {
    chooseFile({
      name: 'gone.txt',
      text: () => Promise.reject(new Error('the file has gone')),
    })

    await noteSays("gone.txt couldn't be read.")
    expect(listedChanges()).toEqual([])
  })

  it('keeps the note short when the file is no backup at all', async () => {
    // The shape of a Betaflight "dump": 300 lines, and no setting of ours among them. Every
    // one of them used to go in the note, which is in the header that stays in view.
    const lines = Array.from({ length: 300 }, (_, i) =>
      i % 3 === 0
        ? `feature -THING_${i}`
        : `set betaflight_setting_${i} = ${i}`,
    )
    chooseFileHolding('dump.txt', lines.join('\n') + '\n')

    await noteSays('Loaded 0 settings from dump.txt.')
    expect(text('note')).toContain('and 195 more.')
    expect(text('note')).toContain('and 95 more.')
    expect(text('note')).toContain('Is it a file that')
    expect(text('note').length).toBeLessThan(600)
    expect(listedChanges()).toEqual([])
  })

  it('turns away a file far too big to be a backup, without reading it', async () => {
    let read = false
    chooseFile({
      name: 'LOG00001.BFL',
      size: 5_000_000,
      text: async () => {
        read = true
        return 'angle.kp = 7\n'
      },
    })

    await noteSays('LOG00001.BFL is too big to be a file of settings.')
    expect(read).toBe(false)
    expect(listedChanges()).toEqual([])
  })

  it('says to check the value on a last line that was never ended', async () => {
    // Cut short in the middle of "rates.roll.kp = 0.00144".
    chooseFileHolding('cut.txt', 'angle.kp = 7\nrates.roll.kp = 0.00')

    await noteSays('Loaded 2 settings from cut.txt.')
    expect(text('note')).toContain(
      'The file stops straight after its value for rates.roll.kp, with no line end.',
    )
    expect(listedChanges()).toContainEqual(['rates.roll.kp', '0.00144', '0'])
  })
})

describe('for a screen reader', () => {
  it('shows the locked and the unsaved notice inside regions that are there from the start', async () => {
    openPage()
    await connect()
    for (const id of ['locked', 'unsaved']) {
      const notice = element(id)
      const region = notice.parentElement!
      // A region that is always there says what appears in it. One that is itself hidden
      // until then is new when it shows, and what a new region already holds isn't read out.
      expect(region.getAttribute('role'), id).toBe('status')
      expect(region.hidden, id).toBe(false)
      expect(notice.hidden, id).toBe(true)
    }

    pretend.state = 'armed'
    await vi.waitFor(() => expect(element('locked').hidden).toBe(false))
    expect(element('locked').parentElement!.hidden).toBe(false)
  })
})

// Many made-up sessions: a user pressing things in any order while the board arms, restarts,
// goes quiet for a moment and comes back. Two things must hold whatever happens.
describe('the fault notice', () => {
  it('is hidden when the run before this start ended well', async () => {
    openPage()
    await connect()
    expect(element('fault').hidden).toBe(true)
  })

  it('says what the last fault was, and how to find its line', async () => {
    pretend.fault = UNDEFINED_INSTRUCTION_FIELDS
    openPage()
    await connect()

    expect(element('fault').hidden).toBe(false)
    expect(text('fault')).toContain(
      "The firmware crashed before this start: an instruction the chip doesn't have",
    )
    expect(text('fault')).toContain(
      'arm-none-eabi-addr2line -e drone_firmware.elf 0x08001234',
    )
  })

  it('goes away on disconnecting, and is shown again on connecting', async () => {
    pretend.fault = UNDEFINED_INSTRUCTION_FIELDS
    openPage()
    await connect()

    button('disconnect').click()
    expect(element('fault').hidden).toBe(true)
    await connect()
    expect(element('fault').hidden).toBe(false)
  })
})

describe('the start-up notice', () => {
  it('is hidden when every part started and the settings loaded', async () => {
    openPage()
    await connect()
    expect(element('startup').hidden).toBe(true)
  })

  it('says which parts did not start, and what became of the saved settings', async () => {
    pretend.startUp = START_UP_FAILURES_FIELDS
    openPage()
    await connect()

    expect(element('startup').hidden).toBe(false)
    expect(text('startup')).toContain(
      "didn't start: the motor outputs, the battery measurement.",
    )
    expect(text('startup')).toContain('started on the defaults')
  })

  it('goes away on disconnecting, and is shown again on connecting', async () => {
    pretend.startUp = START_UP_FAILURES_FIELDS
    openPage()
    await connect()

    button('disconnect').click()
    expect(element('startup').hidden).toBe(true)
    await connect()
    expect(element('startup').hidden).toBe(false)
  })
})

describe('the motor test', () => {
  function slider(motor: number): HTMLInputElement {
    return element<HTMLInputElement>(`motor-${motor}`)
  }

  function sliders(): string[] {
    return [1, 2, 3, 4].map((motor) => slider(motor).value)
  }

  /** Drags a slider, the way the user does. */
  function moveSlider(motor: number, percent: number): void {
    slider(motor).value = String(percent)
    slider(motor).dispatchEvent(new Event('input', { bubbles: true }))
  }

  function propsOff(): HTMLInputElement {
    return element<HTMLInputElement>('props-off')
  }

  /** Each MOTORS request the pretend flight controller gets, as its four percentages. */
  function watchMotors(): number[][] {
    const sent: number[][] = []
    const reader = new PacketReader()
    const realWrite = pretend.write.bind(pretend)
    vi.spyOn(pretend, 'write').mockImplementation(async (bytes) => {
      // A page that asked without end would hang the test: its clock can't move meanwhile.
      // Left without answers it stops asking, and the test fails on what it counted.
      if (sent.length >= 500) return
      await realWrite(bytes)
      for (const packet of reader.read(bytes)) {
        if (packet.message === MOTORS) sent.push(parseMotors(packet.data))
      }
    })
    return sent
  }

  const STOPPED = [0, 0, 0, 0]

  /**
   * The browser hides the page, as when the user switches to another tab, or shows it again.
   * The test's clock doesn't slow down while the page is hidden, as a browser's timers do.
   */
  function pageBecomes(state: DocumentVisibilityState): void {
    vi.spyOn(document, 'visibilityState', 'get').mockReturnValue(state)
    document.dispatchEvent(new Event('visibilitychange'))
  }

  /** Connects with the clock stopped, so the test moves time itself. */
  async function connectNow(): Promise<void> {
    vi.useFakeTimers()
    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(isConnected()).toBe(true)
  }

  it('is locked until the box says the propellers are off', async () => {
    openPage()
    await connectNow()
    expect(propsOff().checked).toBe(false)
    expect(propsOff().disabled).toBe(false)
    expect(slider(1).disabled).toBe(true)

    propsOff().click()
    expect([1, 2, 3, 4].map((motor) => slider(motor).disabled)).toEqual([
      false,
      false,
      false,
      false,
    ])
  })

  it('sends the sliders’ values every 100 ms while one is up, and stops after one request of 0', async () => {
    openPage()
    const sent = watchMotors()
    await connectNow()
    propsOff().click()

    // The first request goes at once, and the next carries what was moved meanwhile.
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(0)
    expect(sent).toEqual([[5, 0, 0, 0]])
    moveSlider(3, 2.5)
    await vi.advanceTimersByTimeAsync(350)
    expect(sent).toEqual([
      [5, 0, 0, 0],
      [5, 0, 2.5, 0],
      [5, 0, 2.5, 0],
      [5, 0, 2.5, 0],
    ])
    expect(text('motor-1-kept')).toBe('5.0 %')
    expect(text('motor-3-kept')).toBe('2.5 %')
    expect(text('live')).toContain('5.0, 0.0, 2.5, 0.0 %')

    moveSlider(1, 0)
    moveSlider(3, 0)
    await vi.advanceTimersByTimeAsync(1000)
    expect(sent).toHaveLength(5)
    expect(sent.at(-1)).toEqual(STOPPED)
    expect(text('motor-1-kept')).toBe('0.0 %')
    expect(text('live')).toContain('0.0, 0.0, 0.0, 0.0 %')
  })

  it('shows what the flight controller kept', async () => {
    openPage()
    await connectNow()
    propsOff().click()
    // A firmware with a lower limit than the sliders': what it gets is cut to 10 %.
    const realWrite = pretend.write.bind(pretend)
    vi.spyOn(pretend, 'write').mockImplementation((bytes) => {
      const [packet] = new PacketReader().read(bytes)
      if (packet?.message !== MOTORS) return realWrite(bytes)
      const lower = parseMotors(packet.data).map((value) => Math.min(value, 10))
      const data = encodeMotors(lower)
      return realWrite(encodePacket({ direction: '<', message: MOTORS, data }))
    })

    moveSlider(2, 12)
    await vi.advanceTimersByTimeAsync(0)
    expect(text('motor-2-kept')).toBe('10.0 %')
  })

  it.each([
    ['unticking the box', () => propsOff().click()],
    ['Stop all motors', () => button('stop-motors').click()],
  ])(
    '%s puts every slider back to 0, and so stops the motors',
    async (_name, stop) => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(2, 7.5)
      moveSlider(4, 3)
      await vi.advanceTimersByTimeAsync(150)

      stop()
      expect(sliders()).toEqual(['0', '0', '0', '0'])
      await vi.advanceTimersByTimeAsync(1000)
      expect(sent.at(-1)).toEqual(STOPPED)
      expect(text('live')).toContain('0.0, 0.0, 0.0, 0.0 %')
    },
  )

  it('locks the sliders at 0 when the drone arms', async () => {
    openPage()
    await connectNow()
    propsOff().click()
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(150)

    pretend.state = 'armed'
    await vi.advanceTimersByTimeAsync(300)
    expect(element('locked').hidden).toBe(false)
    expect(sliders()).toEqual(['0', '0', '0', '0'])
    expect(slider(1).disabled).toBe(true)
    expect(propsOff().disabled).toBe(true)
  })

  it('holds the sliders at 0 while a write is running', async () => {
    openPage()
    await connectNow()
    propsOff().click()
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(150)

    type('angle.kp', '7')
    button('write').click()
    expect(sliders()).toEqual(['0', '0', '0', '0'])
    expect(slider(1).disabled).toBe(true)

    await vi.advanceTimersByTimeAsync(300)
    expect(text('note')).toBe('Wrote 1 change.')
    expect(slider(1).disabled).toBe(false)
    expect(sliders()).toEqual(['0', '0', '0', '0'])
  })

  it('says so when the flight controller refuses, and puts the sliders back to 0', async () => {
    openPage()
    await connectNow()
    propsOff().click()
    // Armed a moment ago: the page hasn't heard yet.
    pretend.state = 'armed'

    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(0)
    expect(text('note')).toBe(
      'The flight controller refused the motor test. It runs it only while disarmed.',
    )
    expect(sliders()).toEqual(['0', '0', '0', '0'])
    expect(text('motor-1-kept')).toBe('0.0 %')
  })

  it('is closed by Reset’s question, and stays stopped when the answer is no', async () => {
    openPage()
    const sent = watchMotors()
    await connectNow()
    propsOff().click()
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(150)
    expect(sent.at(-1)).toEqual([5, 0, 0, 0])
    const before = sent.length

    // In a browser the question holds the page's script still for as long as it is up, and
    // the flight controller stops the motors by itself meanwhile. What matters is what the
    // page sends once it is answered.
    vi.spyOn(window, 'confirm').mockReturnValue(false)
    button('reset').click()
    expect(sliders()).toEqual(['0', '0', '0', '0'])
    await vi.advanceTimersByTimeAsync(1000)

    // One request of 0 and no more. The slider's 5 % used to be sent again, and on and on.
    expect(sent.slice(before)).toEqual([STOPPED])
    expect(text('motor-1-kept')).toBe('0.0 %')
    expect(text('note')).toBe(
      'The motors were stopped while the question was showing. Move a slider to start again.',
    )
    // The test is still open: moving a slider starts it again.
    moveSlider(2, 3)
    await vi.advanceTimersByTimeAsync(0)
    expect(sent.at(-1)).toEqual([0, 3, 0, 0])
  })

  it('sends nothing while the box is unticked, even for a slider moved anyway', async () => {
    openPage()
    const sent = watchMotors()
    await connectNow()

    // Unlike a drag, an event sent straight to a slider reaches it while it is disabled.
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(300)
    expect(sent).toEqual([])
    expect(sliders()).toEqual(['0', '0', '0', '0'])
  })

  it('stops asking on disconnecting, and starts the next connection stopped and unticked', async () => {
    openPage()
    const sent = watchMotors()
    await connectNow()
    propsOff().click()
    moveSlider(1, 5)
    await vi.advanceTimersByTimeAsync(150)

    button('disconnect').click()
    const sentBefore = sent.length
    await vi.advanceTimersByTimeAsync(1000)
    expect(sent).toHaveLength(sentBefore)

    button('connect-pretend').click()
    await vi.advanceTimersByTimeAsync(0)
    expect(propsOff().checked).toBe(false)
    expect(sliders()).toEqual(['0', '0', '0', '0'])
    expect(text('motor-1-kept')).toBe('0.0 %')
    expect(slider(1).disabled).toBe(true)
  })

  describe('when the page is hidden', () => {
    const STOPPED_BECAUSE_HIDDEN =
      'The motors were stopped, because this page was no longer showing. ' +
      'The motor test runs only while the page is showing. ' +
      'Move a slider to start again.'

    it('stops the motors at once, says why, and asks for nothing more', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      moveSlider(3, 2.5)
      await vi.advanceTimersByTimeAsync(150)
      expect(sent).toEqual([
        [5, 0, 0, 0],
        [5, 0, 2.5, 0],
      ])

      // The request of 0 goes now, 50 ms before the next one was due.
      pageBecomes('hidden')
      expect(sliders()).toEqual(['0', '0', '0', '0'])
      await vi.advanceTimersByTimeAsync(0)
      expect(sent).toHaveLength(3)
      expect(sent.at(-1)).toEqual(STOPPED)
      expect(text('motor-1-kept')).toBe('0.0 %')
      expect(text('note')).toBe(STOPPED_BECAUSE_HIDDEN)

      await vi.advanceTimersByTimeAsync(10_000)
      expect(sent).toHaveLength(3)
      expect(text('live')).toContain('0.0, 0.0, 0.0, 0.0 %')
    })

    it('stops them at once even while an answer is on its way', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()

      // The first request is made, and the page is hidden before its answer comes.
      moveSlider(1, 5)
      pageBecomes('hidden')
      await vi.advanceTimersByTimeAsync(0)
      expect(sent).toEqual([[5, 0, 0, 0], STOPPED])
      expect(text('motor-1-kept')).toBe('0.0 %')
      expect(text('note')).toBe(STOPPED_BECAUSE_HIDDEN)
    })

    it('sends a request of 0 that was already due at once, and adds no note', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(150)

      // The slider is back at 0, and its request of 0 is due in 50 ms.
      moveSlider(1, 0)
      pageBecomes('hidden')
      await vi.advanceTimersByTimeAsync(0)
      expect(sent.at(-1)).toEqual(STOPPED)
      expect(text('note')).toBe('')
    })

    it('goes on asking, and says nothing, when it is told the page is showing', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(150)
      expect(sent).toHaveLength(2)

      pageBecomes('visible')
      expect(sliders()).toEqual(['5', '0', '0', '0'])
      await vi.advanceTimersByTimeAsync(200)
      // No request came early: the four are still 100 ms apart.
      expect(sent).toEqual([
        [5, 0, 0, 0],
        [5, 0, 0, 0],
        [5, 0, 0, 0],
        [5, 0, 0, 0],
      ])
      expect(text('note')).toBe('')
    })

    it('sends 0 once and stops asking, even if it was never told the page is hidden', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(150)
      expect(sent).toHaveLength(2)

      // A browser always sends the event. Stopping the motors mustn't depend on it.
      vi.spyOn(document, 'visibilityState', 'get').mockReturnValue('hidden')
      await vi.advanceTimersByTimeAsync(50)
      expect(sent).toHaveLength(3)
      expect(sent.at(-1)).toEqual(STOPPED)
      expect(sliders()).toEqual(['0', '0', '0', '0'])

      await vi.advanceTimersByTimeAsync(3000)
      expect(sent).toHaveLength(3)
    })

    it('is not heard by a page that has been stopped', async () => {
      openPage()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(150)

      stopPage()
      pageBecomes('hidden')
      expect(sliders()).toEqual(['5', '0', '0', '0'])
      expect(text('note')).toBe('')
    })

    it('stays stopped when the page shows again, until a slider is moved', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(150)
      pageBecomes('hidden')
      await vi.advanceTimersByTimeAsync(3000)
      const sentBefore = sent.length

      pageBecomes('visible')
      await vi.advanceTimersByTimeAsync(3000)
      expect(sent).toHaveLength(sentBefore)
      expect(sliders()).toEqual(['0', '0', '0', '0'])
      expect(text('note')).toBe(STOPPED_BECAUSE_HIDDEN)
      // The box is still ticked: the propellers are as off as they were.
      expect(propsOff().checked).toBe(true)
      expect(slider(1).disabled).toBe(false)

      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(0)
      expect(sent.at(-1)).toEqual([5, 0, 0, 0])
    })

    it('locks the sliders, and unlocks them when the page shows again', async () => {
      openPage()
      await connectNow()
      propsOff().click()
      expect(slider(1).disabled).toBe(false)

      pageBecomes('hidden')
      expect([1, 2, 3, 4].map((motor) => slider(motor).disabled)).toEqual([
        true,
        true,
        true,
        true,
      ])

      pageBecomes('visible')
      expect(slider(1).disabled).toBe(false)
    })

    it('sends nothing, even for a slider moved anyway', async () => {
      openPage()
      const sent = watchMotors()
      await connectNow()
      propsOff().click()
      pageBecomes('hidden')

      // Unlike a drag, an event sent straight to a slider reaches it while it is disabled.
      moveSlider(1, 5)
      await vi.advanceTimersByTimeAsync(300)
      expect(sent).toEqual([])
      expect(sliders()).toEqual(['0', '0', '0', '0'])
    })

    it('leaves the note alone when no motor was turning', async () => {
      openPage()
      await connectNow()
      propsOff().click()
      type('angle.kp', '7')
      button('write').click()
      await vi.advanceTimersByTimeAsync(300)
      expect(text('note')).toBe('Wrote 1 change.')

      pageBecomes('hidden')
      pageBecomes('visible')
      expect(text('note')).toBe('Wrote 1 change.')
    })
  })

  describe('a motor’s direction', () => {
    const TELLING_MOTOR_2 =
      "Telling motor 2's ESC to turn its reversed way. This takes two seconds."
    const TOLD_MOTOR_2 =
      'Motor 2 was told to turn its reversed way, and to keep it. Spin it to check. ' +
      'If it turns the same way as before, try once more: ' +
      'an ESC ignores this while its motor is still turning.'
    const LINK_CLOSED =
      "The flight controller didn't answer. The link is closed."

    /** The two buttons of each motor: motor 1's Normal and Reversed, then motor 2's. */
    function directionButtons(): HTMLButtonElement[] {
      return [1, 2, 3, 4].flatMap((motor) => [
        button(`motor-${motor}-normal`),
        button(`motor-${motor}-reversed`),
      ])
    }

    function directionsAreLocked(): boolean {
      const locked = directionButtons().map((one) => one.disabled)
      expect(new Set(locked).size).toBe(1)
      return locked[0]!
    }

    /** Each MOTORS and DIRECTION request the pretend flight controller gets, in order. */
    function watchMotorRequests(): (number[] | MotorDirection)[] {
      const sent: (number[] | MotorDirection)[] = []
      watchRequests((message, data) => {
        if (message === MOTORS) sent.push(parseMotors(data))
        if (message === DIRECTION) sent.push(parseDirection(data))
      })
      return sent
    }

    /** Opens the page, connects with the clock stopped, and ticks the box. */
    async function openMotorTest(): Promise<void> {
      openPage()
      await connectNow()
      propsOff().click()
    }

    /** What can be pressed or typed in while nothing runs, and can't while something does. */
    function heldStill(): boolean[] {
      return [
        boxesAreLocked(),
        button('save').disabled,
        button('reset').disabled,
        button('calibrate').disabled,
        element<HTMLInputElement>('restore').disabled,
        button('disconnect').disabled,
        propsOff().disabled,
        slider(1).disabled,
        slider(4).disabled,
        directionsAreLocked(),
      ]
    }

    it('has two buttons for each motor, locked until the box says the propellers are off', async () => {
      openPage()
      await connectNow()
      const labels = directionButtons().map((one) => one.textContent?.trim())
      expect(labels).toEqual([1, 2, 3, 4].flatMap(() => ['Normal', 'Reversed']))
      expect(directionsAreLocked()).toBe(true)

      propsOff().click()
      expect(directionsAreLocked()).toBe(false)

      propsOff().click()
      expect(directionsAreLocked()).toBe(true)
    })

    it.each([
      ['direction request', 'motor-2-reversed'],
      ['direction normal request', 'motor-4-normal'],
    ])('sends the example "%s" for %s', async (name, id) => {
      openPage()
      const write = vi.spyOn(pretend, 'write')
      await connectNow()
      propsOff().click()

      button(id).click()
      await vi.advanceTimersByTimeAsync(0)
      expect(write).toHaveBeenCalledWith(examplePacket(name))
    })

    it('says what it is doing for 2.5 s, then what was done', async () => {
      await openMotorTest()

      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(text('note')).toBe(TELLING_MOTOR_2)
      await vi.advanceTimersByTimeAsync(2499)
      expect(text('note')).toBe(TELLING_MOTOR_2)

      await vi.advanceTimersByTimeAsync(1)
      expect(text('note')).toBe(TOLD_MOTOR_2)
      expect(pretend.motorsReversed).toEqual([false, true, false, false])
    })

    it('says so for a motor told to turn its normal way', async () => {
      await openMotorTest()

      button('motor-4-normal').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(text('note')).toBe(
        "Telling motor 4's ESC to turn its normal way. This takes two seconds.",
      )
      await vi.advanceTimersByTimeAsync(2500)
      expect(text('note')).toContain(
        'Motor 4 was told to turn its normal way, and to keep it.',
      )
    })

    it('holds everything still for those 2.5 s, as while a write runs, and then lets go', async () => {
      await openMotorTest()
      const free = heldStill().map(() => false)
      const held = heldStill().map(() => true)
      expect(heldStill()).toEqual(free)

      button('motor-2-reversed').click()
      expect(heldStill()).toEqual(held)
      await vi.advanceTimersByTimeAsync(2499)
      expect(heldStill()).toEqual(held)

      await vi.advanceTimersByTimeAsync(1)
      expect(heldStill()).toEqual(free)
      expect(sliders()).toEqual(['0', '0', '0', '0'])
    })

    it('won’t write a typed change until those 2.5 s are over', async () => {
      await openMotorTest()
      type('angle.kp', '7')
      expect(button('write').disabled).toBe(false)

      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(2499)
      expect(button('write').disabled).toBe(true)
      expect(button('discard').disabled).toBe(true)

      await vi.advanceTimersByTimeAsync(1)
      expect(button('write').disabled).toBe(false)
      expect(listedChanges()).toEqual([['angle.kp', '6', '7']])
    })

    it('puts every slider back to 0, and asks for no motor to turn from then on', async () => {
      openPage()
      const sent = watchMotorRequests()
      await connectNow()
      propsOff().click()
      moveSlider(1, 5)
      moveSlider(3, 2.5)
      await vi.advanceTimersByTimeAsync(150)
      expect(sent.at(-1)).toEqual([5, 0, 2.5, 0])

      button('motor-2-reversed').click()
      expect(sliders()).toEqual(['0', '0', '0', '0'])
      await vi.advanceTimersByTimeAsync(3000)

      const asked = sent.findIndex((one) => !Array.isArray(one))
      expect(sent[asked]).toEqual({ motor: 1, reversed: true })
      // The motor test's last request, and nothing after it.
      expect(sent.slice(asked + 1)).toEqual([STOPPED])
      expect(text('motor-1-kept')).toBe('0.0 %')
      expect(text('motor-3-kept')).toBe('0.0 %')
      expect(text('live')).toContain('0.0, 0.0, 0.0, 0.0 %')
    })

    it('sends one request however often the buttons are pressed meanwhile', async () => {
      openPage()
      const sent = watchMotorRequests()
      await connectNow()
      propsOff().click()

      button('motor-2-reversed').click()
      button('motor-2-reversed').click()
      // Unlike click(), an event sent straight to a button reaches it while it is disabled.
      button('motor-2-reversed').dispatchEvent(new Event('click'))
      await vi.advanceTimersByTimeAsync(1000)
      button('motor-2-normal').dispatchEvent(new Event('click'))
      button('motor-3-reversed').dispatchEvent(new Event('click'))
      await vi.advanceTimersByTimeAsync(2000)

      expect(sent).toEqual([{ motor: 1, reversed: true }])
      expect(text('note')).toBe(TOLD_MOTOR_2)
    })

    it('takes the next direction once the first is over', async () => {
      openPage()
      const sent = watchMotorRequests()
      await connectNow()
      propsOff().click()
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(2500)

      button('motor-3-reversed').click()
      await vi.advanceTimersByTimeAsync(2500)
      expect(sent).toEqual([
        { motor: 1, reversed: true },
        { motor: 2, reversed: true },
      ])
      expect(text('note')).toContain(
        'Motor 3 was told to turn its reversed way',
      )
      expect(pretend.motorsReversed).toEqual([false, true, true, false])
    })

    it('spins a motor again once the direction is set', async () => {
      await openMotorTest()
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(2500)

      moveSlider(2, 5)
      await vi.advanceTimersByTimeAsync(150)
      expect(text('motor-2-kept')).toBe('5.0 %')
      expect(text('live')).toContain('0.0, 5.0, 0.0, 0.0 %')
    })

    it('says why when the flight controller refuses, and lets go at once', async () => {
      await openMotorTest()
      // Armed a moment ago: the page hasn't heard yet.
      pretend.state = 'armed'

      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(text('note')).toBe(
        'The flight controller refused to set the direction. ' +
          'It sets one only while disarmed, and only when it drives the motors with DShot.',
      )
      expect(button('disconnect').disabled).toBe(false)
      await vi.advanceTimersByTimeAsync(3000)
      expect(pretend.motorsReversed).toEqual([false, false, false, false])
    })

    it('sends nothing while the box is unticked, even for a button pressed anyway', async () => {
      openPage()
      const sent = watchMotorRequests()
      await connectNow()

      // Unlike click(), an event sent straight to a button reaches it while it is disabled.
      button('motor-2-reversed').dispatchEvent(new Event('click'))
      await vi.advanceTimersByTimeAsync(300)
      expect(sent).toEqual([])
      expect(text('note')).toBe('')
      expect(button('save').disabled).toBe(false)
    })

    it('locks the buttons when the drone arms, and unlocks them when it disarms', async () => {
      await openMotorTest()

      pretend.state = 'armed'
      await vi.advanceTimersByTimeAsync(300)
      expect(element('locked').hidden).toBe(false)
      expect(directionsAreLocked()).toBe(true)

      pretend.state = 'disarmed'
      await vi.advanceTimersByTimeAsync(300)
      expect(directionsAreLocked()).toBe(false)
    })

    it('locks the buttons while a write is running', async () => {
      await openMotorTest()
      type('angle.kp', '7')
      button('write').click()
      expect(directionsAreLocked()).toBe(true)

      await vi.advanceTimersByTimeAsync(300)
      expect(text('note')).toBe('Wrote 1 change.')
      expect(directionsAreLocked()).toBe(false)
    })

    it('locks the buttons while the page is hidden', async () => {
      await openMotorTest()

      pageBecomes('hidden')
      expect(directionsAreLocked()).toBe(true)

      pageBecomes('visible')
      expect(directionsAreLocked()).toBe(false)
    })

    it('goes on with a change when the page is hidden meanwhile, and says what was done', async () => {
      await openMotorTest()
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(1000)

      pageBecomes('hidden')
      expect(text('note')).toBe(TELLING_MOTOR_2)
      await vi.advanceTimersByTimeAsync(1500)
      expect(text('note')).toBe(TOLD_MOTOR_2)
      expect(pretend.motorsReversed).toEqual([false, true, false, false])
      // Nothing else is held still any longer, but the motor test stays shut while hidden.
      expect(button('disconnect').disabled).toBe(false)
      expect(directionsAreLocked()).toBe(true)

      pageBecomes('visible')
      expect(directionsAreLocked()).toBe(false)
    })

    it('ends the wait at once when the link is lost, and the status says so', async () => {
      await openMotorTest()
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(text('note')).toBe(TELLING_MOTOR_2)

      pretend.unplugged = true
      await vi.advanceTimersByTimeAsync(700)
      expect(text('status')).toBe(LINK_CLOSED)
      expect(isConnected()).toBe(false)
      // Whether the ESC was told isn't known, so the page doesn't say that it was.
      expect(text('note')).toBe('')

      // Well inside the 2.5 s, nothing is held still for the next connection.
      pretend.unplugged = false
      button('connect-pretend').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(isConnected()).toBe(true)
      expect(boxesAreLocked()).toBe(false)
      expect(button('save').disabled).toBe(false)
      expect(button('disconnect').disabled).toBe(false)
      await vi.advanceTimersByTimeAsync(3000)
      expect(text('note')).toBe('')
    })

    it('ends the wait at once when the flight controller restarts', async () => {
      await openMotorTest()
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(0)

      pretend.restart()
      await vi.advanceTimersByTimeAsync(150)
      expect(text('status')).toBe(
        'The flight controller restarted. Connect again to see its settings.',
      )
      expect(text('note')).toBe('')

      button('connect-pretend').click()
      await vi.advanceTimersByTimeAsync(0)
      expect(button('save').disabled).toBe(false)
      expect(pretend.motorsReversed).toEqual([false, false, false, false])
    })

    it('leaves the note alone when the link is lost before the answer', async () => {
      await openMotorTest()
      type('angle.kp', '7')
      button('write').click()
      await vi.advanceTimersByTimeAsync(300)
      expect(text('note')).toBe('Wrote 1 change.')

      pretend.unplugged = true
      button('motor-2-reversed').click()
      await vi.advanceTimersByTimeAsync(700)
      expect(text('status')).toBe(LINK_CLOSED)
      expect(text('note')).toBe('Wrote 1 change.')
      expect(isConnected()).toBe(false)
    })
  })
})

describe('whatever the user and the board do', () => {
  /** Numbers from 0 up to 1 that are the same on every run. */
  function randomNumbers(seed: number): () => number {
    let state = seed
    return () => {
      state = (state * 1664525 + 1013904223) >>> 0
      return state / 2 ** 32
    }
  }

  /** Clicks a button the way a user can: only if it is on show and not disabled. */
  function press(id: string): void {
    const target = button(id)
    if (!target.disabled && !target.closest('[hidden]')) target.click()
  }

  it('sends only values that were listed when Write was pressed, and shows what the board holds', async () => {
    vi.useFakeTimers()
    vi.spyOn(window, 'confirm').mockReturnValue(true)
    let setsSeen = 0
    let sessionsEndedConnected = 0

    for (let session = 1; session <= 40; session++) {
      const random = randomNumbers(session)
      const pick = <T>(items: readonly T[]): T =>
        items[Math.floor(random() * items.length)]!
      const board = new PretendFlightController()
      pretend = board
      openPage()

      // Each request takes the board a few milliseconds, so that other things can happen
      // in the middle of a write. Every value it is sent must be one the list showed at the
      // last press of Write.
      let listedAtWrite: string[][] = []
      const notListed: string[] = []
      const reader = new PacketReader()
      const realWrite = board.write.bind(board)
      vi.spyOn(board, 'write').mockImplementation(async (bytes) => {
        for (const packet of reader.read(bytes)) {
          if (packet.message !== SET) continue
          setsSeen++
          const { index, value } = parseSet(packet.data)
          const setting = board.settings[index]!
          const wasListed = listedAtWrite.some(
            ([name, , next]) =>
              name === setting.name &&
              next === showWithUnit(value, setting.unit),
          )
          if (!wasListed) notListed.push(`${setting.name} = ${value}`)
        }
        setTimeout(() => void realWrite(bytes), 5)
      })

      const typeInto = (text: (setting: Setting) => string) => () => {
        if (!isConnected() || boxesAreLocked()) return
        const setting = pick(board.settings)
        type(setting.name, text(setting))
      }
      const somewhereInside = ({ lowest, highest }: Setting) =>
        (lowest + random() * (highest - lowest)).toPrecision(3)

      const write = () => {
        listedAtWrite = listedChanges()
        press('write')
      }
      /** Does something to the board, and undoes it a moment later. */
      const forAMoment = (start: () => void, end: () => void) => () => {
        start()
        setTimeout(end, pick([50, 300, 600]))
      }

      // Each action with how often it is picked, out of 31.
      const actions: [times: number, action: () => void][] = [
        [9, typeInto(somewhereInside)],
        [1, typeInto(() => pick(['abc', '1e9', '']))],
        [6, write],
        [2, () => press('save')],
        [1, () => press('reset')],
        [1, () => press('calibrate')],
        [1, () => press('discard')],
        [1, () => press('disconnect')],
        [5, () => press('connect-pretend')],
        [
          1,
          forAMoment(
            () => (board.state = pick(['armed', 'failsafe'])),
            () => (board.state = 'disarmed'),
          ),
        ],
        [
          2,
          forAMoment(
            () => (board.unplugged = true),
            () => (board.unplugged = false),
          ),
        ],
        [1, () => board.restart()],
      ]
      const choices = actions.flatMap(([times, action]) =>
        Array.from({ length: times }, () => action),
      )

      press('connect-pretend')
      await vi.advanceTimersByTimeAsync(500)
      for (let step = 0; step < 60; step++) {
        pick(choices)()
        await vi.advanceTimersByTimeAsync(pick([0, 10, 40, 150, 700]))
      }

      // Let things settle with the board answering, long enough for a slow save to give up.
      board.state = 'disarmed'
      await vi.advanceTimersByTimeAsync(8000)

      expect(notListed, `session ${session}`).toEqual([])
      // Whenever the page says it is connected, what it shows is what the board holds.
      if (isConnected()) {
        sessionsEndedConnected++
        press('discard')
        for (const setting of board.settings) {
          expect(box(setting.name).value, `session ${session}`).toBe(
            showValue(setting.value),
          )
        }
        const holdsUnsaved = board.settings.some(
          (setting, index) => setting.value !== board.stored[index],
        )
        expect(element('unsaved').hidden, `session ${session}`).toBe(
          !holdsUnsaved,
        )
      }
      press('disconnect')
      await vi.advanceTimersByTimeAsync(1000)
    }

    // The sessions did write, and did end connected, often enough to mean something.
    expect(setsSeen).toBeGreaterThan(100)
    expect(sessionsEndedConnected).toBeGreaterThan(10)
  })
})
