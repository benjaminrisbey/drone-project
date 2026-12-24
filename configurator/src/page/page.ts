// The page: what each button does, and what is shown when.

import { backupText, readBackup, restoreReport } from './backup.ts'
import { byId, make } from './dom.ts'
import { describeFault } from './fault.ts'
import { describeStartUp } from './start-up.ts'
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
  WrongVersionError,
} from '../link/flight-controller.ts'
import { Link, LinkError, type Transport } from '../link/link.ts'
import { showLive } from './live-view.ts'
import {
  LIST_VERSION,
  type CalibrateResult,
  type FaultReport,
  type StartUp,
  type Hello,
  type Live,
  type Setting,
} from '../link/messages.ts'
import {
  buildSettingsForm,
  inputFor,
  readForm,
  showValues,
} from './settings-form.ts'
import { showValue, showWithUnit, type Change } from './values.ts'

/** What the page is given from outside, so the tests can give it something else. */
export interface PageParts {
  /** Opens the USB port the user picks. Null in a browser that can't. */
  openUsb: (() => Promise<Transport>) | null
  openPretend: () => Transport
  saveTextFile: (fileName: string, text: string) => void
}

interface Connection {
  link: Link
  hello: Hello
  /** The settings as the flight controller held them when last read. */
  settings: Setting[]
}

const LIVE_EVERY_MS = 100
const BACKUP_FILE_NAME = 'drone-settings.txt'
/**
 * A file bigger than this isn't read as a backup. One is a thousand bytes or so: a file a
 * thousand times that was chosen by mistake, and reading it through would hold the page still.
 */
const BACKUP_FILE_MOST_BYTES = 1_000_000
/**
 * How often the motor test asks again while a motor should turn. The flight controller holds
 * each request for 500 ms, which leaves room for a few answers that are slow to come.
 */
const MOTORS_EVERY_MS = 100
const MOTORS_STOPPED = [0, 0, 0, 0]
/**
 * How long a direction change counts as still running after the flight controller's reply to
 * DIRECTION. The firmware replies at once and then takes about 2.1 s: it sends every motor
 * "stop" for 2 s, so that the motor has really stopped turning, and then tells the ESC. Until it
 * has finished it refuses SAVE and any other DIRECTION, and spins no motor.
 */
const DIRECTION_WAIT_MS = 2500

/**
 * Starts the page. The function it returns takes the page's listener off the document again.
 * The app never calls it: its one page lasts as long as the document does. The tests do, as
 * each starts a new page in the same document, and a page left listening would act on the next
 * test's events.
 */
export function startPage(parts: PageParts): () => void {
  const status = byId('status', HTMLElement)
  const note = byId('note', HTMLElement)
  const connectUsb = byId('connect-usb', HTMLButtonElement)
  const connectPretend = byId('connect-pretend', HTMLButtonElement)
  const disconnectButton = byId('disconnect', HTMLButtonElement)
  const connected = byId('connected', HTMLElement)
  const locked = byId('locked', HTMLElement)
  const form = byId('settings', HTMLFormElement)
  const groups = byId('setting-groups', HTMLFieldSetElement)
  const noChanges = byId('no-changes', HTMLElement)
  const changesTable = byId('changes', HTMLTableElement)
  const changeRows = byId('change-rows', HTMLElement)
  const writeButton = byId('write', HTMLButtonElement)
  const discardButton = byId('discard', HTMLButtonElement)
  const unsavedNote = byId('unsaved', HTMLElement)
  const saveButton = byId('save', HTMLButtonElement)
  const resetButton = byId('reset', HTMLButtonElement)
  const calibrateButton = byId('calibrate', HTMLButtonElement)
  const backupButton = byId('backup', HTMLButtonElement)
  const restoreInput = byId('restore', HTMLInputElement)
  const liveList = byId('live', HTMLElement)
  const faultNotice = byId('fault', HTMLElement)
  const startUpNotice = byId('startup', HTMLElement)
  const propsOff = byId('props-off', HTMLInputElement)
  const motorSliders = [1, 2, 3, 4].map((motor) =>
    byId(`motor-${motor}`, HTMLInputElement),
  )
  const motorsKept = [1, 2, 3, 4].map((motor) =>
    byId(`motor-${motor}-kept`, HTMLOutputElement),
  )
  const stopMotorsButton = byId('stop-motors', HTMLButtonElement)
  const directionButtons = [1, 2, 3, 4].map((motor) => ({
    normal: byId(`motor-${motor}-normal`, HTMLButtonElement),
    reversed: byId(`motor-${motor}-reversed`, HTMLButtonElement),
  }))

  let connection: Connection | null = null
  /** Something the user asked for is running, so the controls are held still. */
  let busy = false
  /** The drone is armed or in failsafe, when the firmware refuses every change. */
  let armed = false
  /** The changes the page lists now: exactly what Write sends. */
  let listed: Change[] = []
  /** The connection whose motor test is sending MOTORS, while one is. */
  let motorsDriven: Connection | null = null
  /** Ends the wait for a direction change at once. It does nothing while none is waited for. */
  let endDirectionWait: () => void = () => {}
  /** Ends the motor test's wait for its next request at once. The same, while it waits for none. */
  let endMotorsWait: () => void = () => {}

  /** Shows what follows from the state above: the list of changes, and what can be pressed. */
  function refresh(): void {
    connectUsb.hidden = connectPretend.hidden = connection !== null
    disconnectButton.hidden = connected.hidden = connection === null
    if (!connection) {
      listed = []
      return
    }

    const { changes, problemCount } = readForm(groups, connection.settings)
    listed = changes
    changeRows.replaceChildren(...changes.map(changeRow))
    changesTable.hidden = changes.length === 0
    noChanges.hidden = changes.length > 0
    writeButton.textContent =
      changes.length === 0
        ? 'Write changes'
        : `Write ${count(changes.length, 'change')}`

    const frozen = busy || armed
    const edited = changes.length + problemCount > 0
    groups.disabled = frozen
    writeButton.disabled = frozen || changes.length === 0 || problemCount > 0
    discardButton.disabled = busy || !edited
    // Saving and the backup file take what the flight controller holds, not what is typed.
    saveButton.disabled = frozen || edited
    backupButton.disabled = busy || edited
    resetButton.disabled = frozen
    // It changes five settings on the flight controller, so not over ones still being typed.
    calibrateButton.disabled = frozen || edited
    restoreInput.disabled = frozen
    disconnectButton.disabled = busy
    locked.hidden = !armed

    propsOff.disabled = frozen
    for (const slider of motorSliders) slider.disabled = !motorTestOpen()
    for (const { normal, reversed } of directionButtons) {
      normal.disabled = reversed.disabled = !motorTestOpen()
    }
    // Whatever closed it, the motors stop: the test is sending the sliders' values.
    if (!motorTestOpen()) zeroSliders()
  }

  /** The motor test may spin motors, and set their directions, only while this holds. */
  function motorTestOpen(): boolean {
    return (
      connection !== null && !busy && !armed && propsOff.checked && pageShows()
    )
  }

  /** Whether the browser is showing this page: not hidden behind another tab, or minimised. */
  function pageShows(): boolean {
    return document.visibilityState === 'visible'
  }

  /**
   * The browser has hidden the page, or is showing it again. A browser lets a hidden page's
   * timers run only once a second. A motor test left running would then ask that seldom, and
   * the flight controller holds a request for half a second: the motor would turn for half a
   * second and stand for half a second, over and over. So hiding the page closes the test,
   * and the motors are stopped at once and not by a timer that is already slowed.
   */
  function pageShownOrHidden(): void {
    const wasTurning = sliderValues().some((value) => value > 0)
    refresh()
    if (pageShows()) return
    // Also for a slider that was just put back to 0: its request of 0 is still to go.
    endMotorsWait()
    if (!wasTurning) return
    note.textContent =
      'The motors were stopped, because this page was no longer showing. ' +
      'The motor test runs only while the page is showing. ' +
      'Move a slider to start again.'
  }

  async function connect(open: () => Transport | Promise<Transport>) {
    connectUsb.disabled = connectPretend.disabled = true
    status.textContent = 'Connecting...'
    note.textContent = ''
    let link: Link | null = null
    try {
      link = new Link(await open())
      const hello = await sayHello(link)
      // It is about the run before this one, so it can't change while connected.
      const fault = await readFault(link)
      // And this is about how this run began, so neither can it.
      const startUp = await readStartUp(link)
      // Read before the settings, so that a restart while they are being read still shows
      // up as the clock going back.
      const live = await readLive(link)
      const settings = await readSettings(link, hello.settingCount)
      buildSettingsForm(groups, settings)
      connection = { link, hello, settings }
      armed = false
      status.textContent = `Connected to ${hello.board}, firmware ${hello.firmwareVersion}.`
      showFault(fault)
      showStartUp(startUp)
      resetMotorTest()
      showReading(live)
      refresh()
      void watchLive(connection, live.timeMs)
    } catch (error) {
      await link?.close().catch(() => {})
      status.textContent = whyNotConnected(error)
    } finally {
      connectUsb.disabled = parts.openUsb === null
      connectPretend.disabled = false
    }
  }

  async function disconnect(why: string): Promise<void> {
    const old = connection
    connection = null
    status.textContent = why
    // A direction change can't be followed to its end without the link.
    endDirectionWait()
    showFault(null)
    showStartUp(null)
    // A motor still turning stops by itself within half a second, once no more requests come.
    resetMotorTest()
    refresh()
    await old?.link.close().catch(() => {})
  }

  function showFault(fault: FaultReport | null): void {
    faultNotice.textContent = fault ? describeFault(fault) : ''
    faultNotice.hidden = fault === null
  }

  function showStartUp(startUp: StartUp | null): void {
    const words = startUp ? describeStartUp(startUp) : null
    startUpNotice.textContent = words ?? ''
    startUpNotice.hidden = words === null
  }

  /**
   * Keeps the live readings up to date for as long as this connection lasts. It is also what
   * closes the connection when the link breaks: once a request has gone unanswered, every
   * later one fails at once, this loop's next among them.
   */
  async function watchLive(watched: Connection, firstTimeMs: number) {
    let lastTimeMs = firstTimeMs
    for (;;) {
      await sleep(LIVE_EVERY_MS)
      if (connection !== watched) return
      try {
        const live = await readLive(watched.link)
        if (connection !== watched) return
        if (live.timeMs < lastTimeMs) {
          // Its clock went back, so it restarted, and it may hold its saved settings again.
          await disconnect(
            'The flight controller restarted. Connect again to see its settings.',
          )
          return
        }
        lastTimeMs = live.timeMs
        showReading(live)
      } catch (error) {
        if (connection === watched) {
          await disconnect(`${explain(error)} The link is closed.`)
        }
        return
      }
    }
  }

  /** Shows a live reading, and locks or unlocks the settings when the drone arms or disarms. */
  function showReading(live: Live): void {
    showLive(liveList, live)
    unsavedNote.hidden = !live.unsaved
    const nowArmed = live.state !== 'disarmed'
    if (nowArmed !== armed) {
      armed = nowArmed
      refresh()
    }
  }

  /**
   * Runs one thing the user asked for and shows how it went. The controls are held still
   * meanwhile, so nothing else can be started or typed until it is over.
   */
  async function run(
    action: (connection: Connection) => Promise<string>,
  ): Promise<void> {
    const current = connection
    if (!current || busy) return
    busy = true
    refresh()
    try {
      note.textContent = await action(current)
    } catch (error) {
      note.textContent = explain(error)
    } finally {
      busy = false
      refresh()
    }
  }

  function write(): Promise<void> {
    return run(async (current) => {
      const changes = listed
      const moved: string[] = []
      try {
        for (const { setting, value } of changes) {
          const kept = await setValue(current.link, setting.index, value)
          if (kept !== value) {
            moved.push(`${setting.name} was kept as ${showValue(kept)}.`)
          }
        }
      } finally {
        // Whatever happened, show what the flight controller holds now.
        await showWhatItHolds(current)
      }
      return [`Wrote ${count(changes.length, 'change')}.`, ...moved].join(' ')
    })
  }

  function saveSettings(): Promise<void> {
    return run(async (current) => {
      try {
        await save(current.link)
      } catch (error) {
        if (error instanceof LinkError && error.failure === 'refused') {
          return whySaveWasRefused(current)
        }
        throw error
      }
      return 'Saved. The settings are kept when the power goes off.'
    })
  }

  /**
   * A refused SAVE doesn't say why, and there are two reasons that call for different things.
   * The firmware starts no save unless it is disarmed, which a live reading tells. Otherwise it
   * tried, or was busy, and its answer is the same for a save its flash failed.
   */
  async function whySaveWasRefused(current: Connection): Promise<string> {
    const live = await readLive(current.link)
    if (connection === current) showReading(live)
    if (live.state !== 'disarmed') {
      return 'Not saved: the drone is armed or in failsafe. It saves only while disarmed.'
    }
    return (
      'Not saved, though the drone is disarmed: the flight controller was busy with ' +
      'something else, or its flash memory failed. It still holds the settings, until the ' +
      'power goes off. Press Save again in a few seconds. If that fails too, keep them ' +
      'with “Save settings to a file”.'
    )
  }

  async function reset(): Promise<void> {
    // The question holds this page's script still for as long as it is up, the motor test's
    // requests with it, and the flight controller stops the motors by itself half a second
    // after the last one. With a slider left up, they started again the moment the question
    // was answered with Cancel. So the question closes the test, as everything else that
    // interrupts it does.
    const wasTurning = sliderValues().some((value) => value > 0)
    zeroSliders()
    if (!window.confirm('Put every setting back to its default?')) {
      if (wasTurning && connection) {
        note.textContent =
          'The motors were stopped while the question was showing. ' +
          'Move a slider to start again.'
      }
      return
    }
    await run(async (current) => {
      await resetToDefaults(current.link)
      await showWhatItHolds(current)
      return 'Every setting is back at its default.'
    })
  }

  /**
   * Has the flight controller measure what its accelerometer is off by, and shows what it holds
   * afterwards: a measurement changes the three offsets and puts angle mode's trims at 0.
   */
  function calibrate(): Promise<void> {
    return run(async (current) => {
      note.textContent = 'Measuring. Keep the quad still.'
      let result: CalibrateResult
      try {
        result = await calibrateAccelerometer(current.link)
      } catch (error) {
        if (error instanceof LinkError && error.failure === 'refused') {
          return 'It could not measure: it is armed, it has no accelerometer, or its gyro is still settling after power-up. Try again in a moment.'
        }
        throw error
      }
      if (result === 'moved') {
        return 'Not measured: the quad moved. Leave it still and measure again. Nothing was changed.'
      }
      if (result === 'not level') {
        return 'Not measured: the quad is not standing level. Nothing was changed.'
      }
      await showWhatItHolds(current)
      return 'Measured. Level now reads as level, and angle mode’s trims are 0. Save to keep it.'
    })
  }

  /** Starts sending the sliders' values, unless that is already going on for this connection. */
  function driveMotors(): void {
    const current = connection
    if (!current || motorsDriven === current) return
    motorsDriven = current
    void sendMotors(current).finally(() => {
      if (motorsDriven === current) motorsDriven = null
    })
  }

  /**
   * Sends the sliders' values as MOTORS every MOTORS_EVERY_MS for as long as any is above 0, then
   * once more with all of them at 0, and stops. The flight controller holds each request for half
   * a second, so if they stop coming for any reason, the motors stop by themselves.
   */
  async function sendMotors(watched: Connection): Promise<void> {
    for (;;) {
      if (connection !== watched) return
      // Whatever closes the test puts the sliders to 0. This doesn't count on it: with the test
      // closed and a slider left up, it would send 0 after 0 with no wait and no end.
      if (!motorTestOpen()) zeroSliders()
      // Nothing but 0 goes out unless the test is open, whatever the sliders say.
      const percent = motorTestOpen() ? sliderValues() : MOTORS_STOPPED
      let kept: number[]
      try {
        kept = await testMotors(watched.link, percent)
      } catch (error) {
        if (connection === watched) motorTestFailed(error)
        return
      }
      if (connection !== watched) return
      showKept(kept)
      const sentStop = percent.every((value) => value === 0)
      // A slider may have been moved while the answer was on its way.
      if (sentStop && sliderValues().every((value) => value === 0)) return
      // If the test closed while the answer was on its way, the 0s go next and don't wait.
      if (!sentStop && motorTestOpen()) await nextMotorsRequest()
    }
  }

  /** Waits until the next MOTORS is due. The page being hidden ends the wait at once. */
  function nextMotorsRequest(): Promise<void> {
    return new Promise((resolve) => {
      const timer = setTimeout(resolve, MOTORS_EVERY_MS)
      endMotorsWait = () => {
        clearTimeout(timer)
        resolve()
      }
    })
  }

  /** The motor test can't go on. Why is noted, unless the link broke: the status says that. */
  function motorTestFailed(error: unknown): void {
    zeroSliders()
    showKept(MOTORS_STOPPED)
    if (error instanceof LinkError && error.failure === 'no answer') return
    note.textContent =
      error instanceof LinkError
        ? 'The flight controller refused the motor test. It runs it only while disarmed.'
        : explain(error)
  }

  /**
   * Tells one motor's ESC which way to turn, and notes how it goes. The motor is counted from 0.
   * The controls are held still until the change is over, which closes the motor test and so
   * puts every slider back to 0: an ESC takes this only once its motor has stopped turning.
   */
  async function setDirection(motor: number, reversed: boolean) {
    const current = connection
    if (!current || !motorTestOpen()) return
    busy = true
    refresh()
    try {
      const told = await setMotorDirection(current.link, motor, reversed)
      const which = told.motor + 1
      const way = told.reversed ? 'reversed' : 'normal'
      note.textContent =
        `Telling motor ${which}'s ESC to turn its ${way} way. ` +
        'This takes two seconds.'
      await directionChangeOver()
      if (connection !== current) {
        // The link closed first, so whether the ESC was told isn't known. The status says why.
        note.textContent = ''
        return
      }
      note.textContent =
        `Motor ${which} was told to turn its ${way} way, and to keep it. ` +
        'Spin it to check. If it turns the same way as before, try once more: ' +
        'an ESC ignores this while its motor is still turning.'
    } catch (error) {
      if (connection === current) directionFailed(error)
    } finally {
      busy = false
      refresh()
    }
  }

  /**
   * Waits for as long as the flight controller takes to send a direction change. The link
   * closing ends the wait at once.
   */
  function directionChangeOver(): Promise<void> {
    return new Promise((resolve) => {
      const timer = setTimeout(resolve, DIRECTION_WAIT_MS)
      endDirectionWait = () => {
        clearTimeout(timer)
        resolve()
      }
    })
  }

  /** A direction wasn't set. Why is noted, unless the link broke: the status says that. */
  function directionFailed(error: unknown): void {
    if (error instanceof LinkError && error.failure === 'no answer') return
    note.textContent =
      error instanceof LinkError
        ? 'The flight controller refused to set the direction. ' +
          'It sets one only while disarmed, and only when it drives the motors with DShot.'
        : explain(error)
  }

  function sliderValues(): number[] {
    return motorSliders.map((slider) => Number(slider.value))
  }

  function zeroSliders(): void {
    for (const slider of motorSliders) slider.value = '0'
  }

  /** Shows what each motor is being sent, as the flight controller answered. */
  function showKept(percent: number[]): void {
    motorsKept.forEach((kept, motor) => {
      kept.textContent = `${(percent[motor] ?? 0).toFixed(1)} %`
    })
  }

  /** Each connection starts with the motors stopped, and asks again about the propellers. */
  function resetMotorTest(): void {
    propsOff.checked = false
    zeroSliders()
    showKept(MOTORS_STOPPED)
  }

  async function showWhatItHolds(current: Connection): Promise<void> {
    const howMany = current.settings.length
    current.settings = await readSettings(current.link, howMany)
    showValues(groups, current.settings)
  }

  function discard(): void {
    if (!connection) return
    showValues(groups, connection.settings)
    note.textContent = ''
    refresh()
  }

  function backup(): void {
    if (!connection) return
    const text = backupText(connection.hello, connection.settings)
    parts.saveTextFile(BACKUP_FILE_NAME, text)
  }

  /** Puts a backup file's values in the boxes, as changes that are still to be written. */
  async function restore(): Promise<void> {
    const file = restoreInput.files?.[0]
    if (!file) return
    // Cleared so that choosing the same file again is noticed.
    restoreInput.value = ''
    if (file.size > BACKUP_FILE_MOST_BYTES) {
      note.textContent = `${file.name} is too big to be a file of settings. Nothing was loaded.`
      return
    }
    let backup
    try {
      backup = readBackup(await file.text())
    } catch {
      note.textContent = `${file.name} couldn't be read.`
      return
    }
    if (!connection) return

    for (const setting of connection.settings) {
      const text = backup.values.get(setting.name)
      if (text !== undefined) inputFor(groups, setting).value = text
    }
    note.textContent = restoreReport(
      file.name,
      backup,
      connection.settings.map((setting) => setting.name),
    )
    refresh()
  }

  connectUsb.addEventListener('click', () => {
    if (parts.openUsb) void connect(parts.openUsb)
  })
  connectPretend.addEventListener(
    'click',
    () => void connect(parts.openPretend),
  )
  disconnectButton.addEventListener('click', () => {
    note.textContent = ''
    void disconnect('Not connected.')
  })
  groups.addEventListener('input', refresh)
  // Pressing Enter in a box must not send the form anywhere.
  form.addEventListener('submit', (event) => event.preventDefault())
  writeButton.addEventListener('click', () => void write())
  discardButton.addEventListener('click', discard)
  saveButton.addEventListener('click', () => void saveSettings())
  resetButton.addEventListener('click', () => void reset())
  calibrateButton.addEventListener('click', () => void calibrate())
  backupButton.addEventListener('click', backup)
  restoreInput.addEventListener('change', () => void restore())
  propsOff.addEventListener('change', refresh)
  for (const slider of motorSliders) {
    slider.addEventListener('input', () => {
      if (!motorTestOpen()) {
        zeroSliders()
        return
      }
      if (sliderValues().some((value) => value > 0)) driveMotors()
    })
  }
  // The sending goes on, and sends the 0s.
  stopMotorsButton.addEventListener('click', zeroSliders)
  document.addEventListener('visibilitychange', pageShownOrHidden)
  directionButtons.forEach(({ normal, reversed }, motor) => {
    normal.addEventListener('click', () => void setDirection(motor, false))
    reversed.addEventListener('click', () => void setDirection(motor, true))
  })

  if (!parts.openUsb) {
    connectUsb.disabled = true
    status.textContent =
      "This browser can't open USB serial ports: use Chrome or Edge. " +
      'The pretend flight controller works anywhere.'
  }
  refresh()
  return () => {
    document.removeEventListener('visibilitychange', pageShownOrHidden)
  }
}

function changeRow({ setting, value }: Change): HTMLElement {
  const row = make('tr')
  row.append(
    make('td', setting.name),
    make('td', showWithUnit(setting.value, setting.unit)),
    make('td', showWithUnit(value, setting.unit)),
  )
  return row
}

/** A sentence for the user about what went wrong. */
function explain(error: unknown): string {
  if (error instanceof LinkError) {
    return error.failure === 'refused'
      ? 'The flight controller refused. It refuses changes unless it is disarmed.'
      : "The flight controller didn't answer."
  }
  if (error instanceof WrongVersionError) {
    return (
      `This page speaks version ${LIST_VERSION} of the message list, ` +
      `and the firmware speaks version ${error.listVersion}.`
    )
  }
  if (error instanceof RangeError) {
    return "The flight controller's answer couldn't be read."
  }
  return error instanceof Error ? error.message : String(error)
}

function whyNotConnected(error: unknown): string {
  if (error instanceof LinkError) {
    return error.failure === 'refused'
      ? "What is on that port doesn't know our messages. Is it running our firmware?"
      : 'Nothing answered on that port. Is it running our firmware?'
  }
  // What the browser throws when its list of ports is closed without a choice.
  if (error instanceof DOMException && error.name === 'NotFoundError') {
    return 'No port was chosen.'
  }
  return explain(error)
}

/** "1 change", "2 changes". */
function count(howMany: number, thing: string): string {
  return `${howMany} ${thing}${howMany === 1 ? '' : 's'}`
}

function sleep(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms))
}
