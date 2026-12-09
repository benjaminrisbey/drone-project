// What the three fault replies in firmware/tests/settings_link/packets.txt carry.

import type { FaultReport } from '../../src/link/messages.ts'

/** "fault reply": the run before this start ended well. */
export const NO_FAULT_FIELDS: FaultReport = {
  happened: false,
  pc: 0,
  lr: 0,
  xpsr: 0,
  cfsr: 0,
  hfsr: 0,
  mmfar: 0,
  bfar: 0,
}

/** "fault reply undefined instruction": in the main loop. */
export const UNDEFINED_INSTRUCTION_FIELDS: FaultReport = {
  happened: true,
  pc: 0x08001234,
  lr: 0x08000f57,
  xpsr: 0x01000000,
  cfsr: 0x00010000,
  hfsr: 0x40000000,
  mmfar: 0,
  bfar: 0,
}

/** "fault reply bus error": a read of 0x60000000, in the millisecond tick. */
export const BUS_ERROR_FIELDS: FaultReport = {
  happened: true,
  pc: 0x08002468,
  lr: 0x080024ab,
  xpsr: 0x0100000f,
  cfsr: 0x00008200,
  hfsr: 0x40000000,
  mmfar: 0x60000000,
  bfar: 0x60000000,
}
