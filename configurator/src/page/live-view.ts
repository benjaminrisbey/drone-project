// The live readings, as rows of a label and text.

import { make } from './dom.ts'
import type { Axes, Live } from '../link/messages.ts'

/** Each reading's label and text, in the order shown. */
export function liveRows(live: Live): [label: string, text: string][] {
  return [
    ['State', live.state],
    ["Why it won't arm", live.armBlock],
    ['Radio link', live.radioLinkUp ? 'up' : 'down'],
    ['Mode', live.angleMode ? 'angle' : 'acro'],
    ['Sensors', live.sensorFault ? 'fault' : 'ok'],
    ['Flight log', flightLog(live)],
    ['Roll, pitch, yaw', `${axes(live.attitudeDeg)} deg`],
    ['Gyro', `${axes(live.gyroDps)} deg/s`],
    ['Rate target', `${axes(live.rateTargetDps)} deg/s`],
    ['Motors 1 to 4', `${tenths(live.motorsPercent)} %`],
    ['Battery', `${live.batteryV.toFixed(2)} V`],
    ['Slowest step', `${live.slowestStepUs} us`],
    ['Missed steps', String(live.missedSteps)],
    ['Motor frames skipped', String(live.motorFramesSkipped)],
    ['Motor output restarts', String(live.motorRestarts)],
    [
      'Radio channels',
      live.channelsUs.length > 0 ? `${live.channelsUs.join(', ')} us` : 'none',
    ],
    ['Running for', `${(live.timeMs / 1000).toFixed(1)} s`],
  ]
}

/** Shows the readings in a <dl>. Its rows are made the first time and only refilled after. */
export function showLive(list: HTMLElement, live: Live): void {
  const rows = liveRows(live)
  if (list.children.length !== rows.length * 2) {
    list.replaceChildren(
      ...rows.flatMap(([label]) => [make('dt', label), make('dd')]),
    )
  }
  rows.forEach(([, text], row) => {
    const reading = list.children[row * 2 + 1]
    if (reading) reading.textContent = text
  })
}

/** Where the log is, in words, and how many frames it has had to leave out, if any. */
function flightLog(live: Live): string {
  const leftOut =
    live.logFramesDropped > 0
      ? `, ${live.logFramesDropped} frames left out`
      : ''
  switch (live.flightLog) {
    case 'getting ready':
      // Arming starts a log only once one is ready.
      return live.state === 'disarmed'
        ? 'getting ready'
        : 'none for this flight: it armed before one was ready'
    case 'card unreadable or full':
      return 'none until a restart: the card is unreadable or full'
    case 'card failed':
      return `none until a restart: the card failed${leftOut}`
    case 'no card':
    case 'ready':
    case 'writing':
    case 'finishing':
      return live.flightLog + leftOut
  }
}

function axes({ roll, pitch, yaw }: Axes): string {
  return tenths([roll, pitch, yaw])
}

function tenths(values: number[]): string {
  return values.map((value) => value.toFixed(1)).join(', ')
}
