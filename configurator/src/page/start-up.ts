// A start-up report as words: why the flight controller restarted, which parts of it didn't
// start, and what became of the saved settings, when any of them is something the pilot should
// know.

import type { StartUp } from '../link/messages.ts'

/** What to tell the pilot about this start, or null when there is nothing to tell. */
export function describeStartUp(startUp: StartUp): string | null {
  const sentences = [
    whyItRestarted(startUp),
    whatFailed(startUp),
    whatOfTheSettings(startUp),
  ].filter((sentence) => sentence !== '')
  return sentences.length === 0 ? null : sentences.join(' ')
}

function whyItRestarted(startUp: StartUp): string {
  switch (startUp.restartedBy) {
    case 'watchdog':
      return (
        'Before this start the firmware stopped running its control steps for a quarter of a ' +
        'second, and its watchdog restarted it. That is a fault in the firmware: ' +
        'note what the quad was doing, and report it.'
      )
    case 'brown-out':
      return (
        'The flight controller restarted because its supply fell too low to run on. ' +
        'Check the battery, and the wiring to the flight controller.'
      )
    case 'unknown':
    case 'power on':
    case 'reset pin':
    case 'the firmware':
      return ''
  }
}

function whatFailed(startUp: StartUp): string {
  if (startUp.failed.length === 0) return ''
  const parts = startUp.failed.map((part) => `the ${part}`).join(', ')
  const wontArm = startUp.failed.includes('motor outputs')
    ? " It won't arm without its motor outputs."
    : ''
  return (
    `At this start, part of the flight controller didn't start: ${parts}.${wontArm} ` +
    'Unplug it and plug it in again; if it says so again, the board or the firmware is at fault.'
  )
}

function whatOfTheSettings(startUp: StartUp): string {
  switch (startUp.savedSettings) {
    case 'for another settings list':
      return (
        'The saved settings were made by a firmware with a different list of settings, ' +
        'so it started on the defaults. Set them again, or load a backup, and save.'
      )
    case 'damaged':
      return (
        "The saved settings couldn't be read, so it started on the defaults. " +
        'Set them again, or load a backup, and save.'
      )
    case 'partly loaded':
      return (
        'The saved settings were made by a firmware with a different list of settings. ' +
        'The ones it had values for were kept, and the rest are at their defaults. ' +
        'Check them, and save.'
      )
    case 'loaded':
    case 'nothing saved':
      return ''
  }
}
