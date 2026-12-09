// @vitest-environment jsdom
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import indexHtml from '../../index.html?raw'
import type { Transport } from '../../src/link/link.ts'
import {
  encodeHello,
  encodeMotors,
  HELLO,
  MOTORS,
  parseMotors,
  parseSet,
  SET,
  SETTING,
  type Setting,
} from '../../src/link/messages.ts'
import { encodePacket, PacketReader } from '../../src/link/msp.ts'
import { startPage, type PageParts } from '../../src/page/page.ts'
import { PretendFlightController } from '../../src/link/pretend.ts'
import { UNDEFINED_INSTRUCTION_FIELDS } from '../helpers/faults.ts'
import { TestTransport } from '../helpers/transport.ts'
import { showValue, showWithUnit } from '../../src/page/values.ts'

let pretend: PretendFlightController
let savedFiles: { fileName: string; text: string }[]

/** Puts index.html on the page and starts it, with the pretend flight controller behind both buttons. */
function openPage(parts: Partial<PageParts> = {}): void {
  const parsed = new DOMParser().parseFromString(indexHtml, 'text/html')
  document.body.innerHTML = parsed.body.innerHTML
  startPage({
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

/** Calls `seen` with each message's number, just after the pretend flight controller gets it. */
function watchRequests(seen: (message: number) => void): void {
  const reader = new PacketReader()
  const realWrite = pretend.write.bind(pretend)
  vi.spyOn(pretend, 'write').mockImplementation(async (bytes) => {
    await realWrite(bytes)
    for (const packet of reader.read(bytes)) seen(packet.message)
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
    expect(box('rates.roll.kp').value).toBe('0.005')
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
        listVersion: 2,
        settingCount: 0,
        firmwareVersion: '9.0.0',
        board: 'a newer board',
      }),
    )
    await vi.advanceTimersByTimeAsync(0)

    expect(text('status')).toBe(
      'This page speaks version 1 of the message list, and the firmware speaks version 2.',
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
  function chooseFile(file: { name: string; text: () => Promise<string> }) {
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
    expect(lines).toContain('rates.roll.kp = 0.005')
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
      await realWrite(bytes)
      for (const packet of reader.read(bytes)) {
        if (packet.message === MOTORS) sent.push(parseMotors(packet.data))
      }
    })
    return sent
  }

  const STOPPED = [0, 0, 0, 0]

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

      // Each action with how often it is picked, out of 30.
      const actions: [times: number, action: () => void][] = [
        [9, typeInto(somewhereInside)],
        [1, typeInto(() => pick(['abc', '1e9', '']))],
        [6, write],
        [2, () => press('save')],
        [1, () => press('reset')],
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
