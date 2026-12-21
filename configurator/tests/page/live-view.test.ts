// @vitest-environment jsdom
import { describe, expect, it } from 'vitest'
import { liveRows, showLive } from '../../src/page/live-view.ts'
import type { Live } from '../../src/link/messages.ts'

const LIVE: Live = {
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

describe('liveRows', () => {
  it('gives every reading a label and text with its unit', () => {
    expect(liveRows(LIVE)).toEqual([
      ['State', 'disarmed'],
      ["Why it won't arm", 'no radio link'],
      ['Radio link', 'down'],
      ['Mode', 'angle'],
      ['Sensors', 'ok'],
      ['Flight log', 'ready'],
      ['Roll, pitch, yaw', '1.5, -2.0, 90.0 deg'],
      ['Gyro', '12.3, -4.5, 0.7 deg/s'],
      ['Rate target', '10.0, -5.0, 0.0 deg/s'],
      ['Motors 1 to 4', '12.5, 13.0, 12.0, 12.8 %'],
      ['Battery', '16.80 V'],
      ['Slowest step', '180 us'],
      ['Missed steps', '0'],
      ['Card restarts', '0'],
      ['Motor frames skipped', '0'],
      ['Motor output restarts', '0'],
      ['Radio channels', '1500, 1500, 1000, 1500 us'],
      ['Running for', '12.3 s'],
    ])
  })

  it('words the other side of each yes-or-no reading', () => {
    const rows = new Map(
      liveRows({
        ...LIVE,
        state: 'armed',
        armBlock: 'nothing',
        radioLinkUp: true,
        angleMode: false,
        sensorFault: true,
      }),
    )
    expect(rows.get('State')).toBe('armed')
    expect(rows.get('Radio link')).toBe('up')
    expect(rows.get('Mode')).toBe('acro')
    expect(rows.get('Sensors')).toBe('fault')
  })

  it.each([
    ['no card', 'no card'],
    ['getting ready', 'getting ready'],
    ['ready', 'ready'],
    ['writing', 'writing'],
    ['finishing', 'finishing'],
    ['card unreadable or full', 'none: the card is unreadable or full'],
    ['card failed', 'stopped early: the card failed'],
  ] as const)('says where the flight log is: %s', (flightLog, text) => {
    const rows = new Map(liveRows({ ...LIVE, flightLog }))
    expect(rows.get('Flight log')).toBe(text)
  })

  it('says a flight has no log if it armed before one was ready', () => {
    for (const state of ['armed', 'failsafe'] as const) {
      const rows = new Map(
        liveRows({ ...LIVE, state, flightLog: 'getting ready' }),
      )
      expect(rows.get('Flight log')).toBe(
        'none for this flight: it armed before one was ready',
      )
    }
  })

  it('says how many frames the log has had to leave out, if any', () => {
    const writing = new Map(
      liveRows({ ...LIVE, flightLog: 'writing', logFramesDropped: 12 }),
    )
    expect(writing.get('Flight log')).toBe('writing, 12 frames left out')
    const failed = new Map(
      liveRows({ ...LIVE, flightLog: 'card failed', logFramesDropped: 4000 }),
    )
    expect(failed.get('Flight log')).toBe(
      'stopped early: the card failed, 4000 frames left out',
    )
  })

  it('says a log is full once it has used up its room', () => {
    const full = new Map(
      liveRows({
        ...LIVE,
        state: 'armed',
        flightLog: 'full',
        logFramesDropped: 65535,
      }),
    )
    expect(full.get('Flight log')).toBe(
      'full: this log has used up its room on the card, 65535 frames left out',
    )
  })

  it('says how many times the card has been started again', () => {
    const rows = new Map(liveRows({ ...LIVE, cardStarts: 2 }))
    expect(rows.get('Card restarts')).toBe('2')
  })

  it('says how many writes the card had to be sent again, if any', () => {
    const writing = new Map(
      liveRows({ ...LIVE, flightLog: 'writing', logWriteRetries: 2 }),
    )
    expect(writing.get('Flight log')).toBe('writing, 2 writes sent again')
    const both = new Map(
      liveRows({
        ...LIVE,
        flightLog: 'card failed',
        logFramesDropped: 900,
        logWriteRetries: 3,
      }),
    )
    expect(both.get('Flight log')).toBe(
      'stopped early: the card failed, 900 frames left out, 3 writes sent again',
    )
  })

  it('shows the motor outputs’ two counts', () => {
    const rows = new Map(
      liveRows({ ...LIVE, motorFramesSkipped: 3, motorRestarts: 1 }),
    )
    expect(rows.get('Motor frames skipped')).toBe('3')
    expect(rows.get('Motor output restarts')).toBe('1')
  })

  it('says none when the radio has sent no channels', () => {
    const rows = new Map(liveRows({ ...LIVE, channelsUs: [] }))
    expect(rows.get('Radio channels')).toBe('none')
  })
})

describe('showLive', () => {
  it('fills an empty list with a label and a reading for each row', () => {
    const list = document.createElement('dl')
    showLive(list, LIVE)

    const labels = [...list.querySelectorAll('dt')].map((dt) => dt.textContent)
    const readings = [...list.querySelectorAll('dd')].map(
      (dd) => dd.textContent,
    )
    expect(labels).toEqual(liveRows(LIVE).map(([label]) => label))
    expect(readings).toEqual(liveRows(LIVE).map(([, text]) => text))
  })

  it('refills the same rows the next time, so the page doesn’t jump', () => {
    const list = document.createElement('dl')
    showLive(list, LIVE)
    const firstReading = list.querySelector('dd')

    showLive(list, { ...LIVE, state: 'armed' })
    expect(list.querySelector('dd')).toBe(firstReading)
    expect(firstReading?.textContent).toBe('armed')
    expect(list.children).toHaveLength(liveRows(LIVE).length * 2)
  })
})
