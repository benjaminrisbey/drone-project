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
    ['Card restarts', String(live.cardStarts)],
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

/**
 * Where the log is, in words, and what it has had to put up with, if anything: frames it left
 * out, and writes the card had to be sent again.
 */
function flightLog(live: Live): string {
  const trouble =
    (live.logFramesDropped > 0
      ? `, ${live.logFramesDropped} frames left out`
      : '') +
    (live.logWriteRetries > 0
      ? `, ${live.logWriteRetries} writes sent again`
      : '')
  switch (live.flightLog) {
    case 'getting ready':
      // Arming starts a log only once one is ready.
      return live.state === 'disarmed'
        ? 'getting ready'
        : 'none for this flight: it armed before one was ready'
    case 'card unreadable or full':
      return 'none: the card is unreadable or full'
    case 'card failed':
      return `stopped early: the card failed${trouble}`
    case 'full':
      return `full: this log has used up its room on the card${trouble}`
    case 'no card':
    case 'ready':
    case 'writing':
    case 'finishing':
      return live.flightLog + trouble
  }
}

function axes({ roll, pitch, yaw }: Axes): string {
  return tenths([roll, pitch, yaw])
}

function tenths(values: number[]): string {
  return values.map((value) => value.toFixed(1)).join(', ')
}
