// What the two STARTUP replies in firmware/tests/settings_link/packets.txt carry.

import type { StartUp } from '../../src/link/messages.ts'

/** "startup reply": every part started, and the saved settings were loaded. */
export const STARTED_WELL_FIELDS: StartUp = {
  failed: [],
  savedSettings: 'loaded',
}

/** "startup reply failures": no motor outputs, no battery measurement, another list's settings. */
export const START_UP_FAILURES_FIELDS: StartUp = {
  failed: ['motor outputs', 'battery measurement'],
  savedSettings: 'for another settings list',
}
