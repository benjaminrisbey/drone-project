// What the four STARTUP replies in firmware/tests/settings_link/packets.txt carry.

import type { StartUp } from '../../src/link/messages.ts'

/** "startup reply": power came on, every part started, and the saved settings were loaded. */
export const STARTED_WELL_FIELDS: StartUp = {
  failed: [],
  savedSettings: 'loaded',
  restartedBy: 'power on',
}

/**
 * "startup reply failures": no motor outputs, no battery measurement, another list's settings,
 * after a watchdog restart.
 */
export const START_UP_FAILURES_FIELDS: StartUp = {
  failed: ['motor outputs', 'battery measurement'],
  savedSettings: 'for another settings list',
  restartedBy: 'watchdog',
}

/** "startup reply partly": some saved settings loaded, after a restart the firmware asked for. */
export const PARTLY_LOADED_FIELDS: StartUp = {
  failed: [],
  savedSettings: 'partly loaded',
  restartedBy: 'the firmware',
}

/** "startup reply clock": the clock isn't the board's, and the saved settings were damaged. */
export const CLOCK_AND_DAMAGED_FIELDS: StartUp = {
  failed: ['clock'],
  savedSettings: 'damaged',
  restartedBy: 'power on',
}
