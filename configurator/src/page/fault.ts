// A fault report as words: what went wrong when the firmware last crashed, where, and how to find
// the line. The registers and their bits are on the wiki's "The settings link" page, "Faults".

import type { FaultReport } from '../link/messages.ts'

/**
 * What each of CFSR's bits says happened, the likeliest cause first: a stack that overflowed
 * shows up as other faults too, so it is named before them.
 */
const CFSR_BITS: [bit: number, what: string][] = [
  [
    12,
    'a failed save of the registers for an exception: the stack has probably overflowed',
  ],
  [
    4,
    'a save of the registers for an exception that broke the memory protection: the stack has probably overflowed',
  ],
  [13, 'a failed save of the floating-point registers for an exception'],
  [
    5,
    'a save of the floating-point registers for an exception that broke the memory protection',
  ],
  [11, 'a failed restore of the registers at the end of an exception'],
  [
    3,
    'a restore of the registers at the end of an exception that broke the memory protection',
  ],
  [9, 'a read or write of an address with nothing there'],
  [10, 'a write to an address with nothing there, noticed a little after it'],
  [8, 'an instruction fetched from an address with nothing there'],
  [1, 'a read or write that the memory protection forbids'],
  [0, "an instruction fetched from an address that can't hold code"],
  [16, "an instruction the chip doesn't have"],
  [
    17,
    'a jump to an address without its lowest bit set, usually a broken function pointer',
  ],
  [18, 'a return from an exception that went wrong'],
  [19, 'a floating-point instruction with the floating-point unit off'],
  [24, "a read or write at an address that isn't a multiple of its size"],
  [25, 'a division by zero'],
]

// CFSR's bits that say MMFAR or BFAR holds the address the faulting instruction tried to reach.
const MMFAR_VALID = 1 << 7
const BFAR_VALID = 1 << 15
// The exception that was running is in xPSR's lowest 9 bits.
const EXCEPTION_BITS = 0x1ff
const SYSTICK = 15
const FIRST_INTERRUPT = 16

/** One sentence about the fault, and the command that names the line it happened on. */
export function describeFault(fault: FaultReport): string {
  const address = reachedFor(fault)
  const reaching = address === null ? '' : ` (${hex(address)})`
  return (
    `The firmware crashed before this start: ${whatHappened(fault.cfsr)}${reaching}, ` +
    `at ${hex(fault.pc)} in ${whereItRan(fault.xpsr)}, called from ${hex(fault.lr)}. ` +
    `To find its line: arm-none-eabi-addr2line -e drone_firmware.elf ${hex(fault.pc)}`
  )
}

function whatHappened(cfsr: number): string {
  const known = CFSR_BITS.find(([bit]) => (cfsr & (1 << bit)) !== 0)
  return known ? known[1] : 'a fault'
}

/** The address the faulting instruction tried to reach, if the chip says it knows it. */
function reachedFor({ cfsr, mmfar, bfar }: FaultReport): number | null {
  if ((cfsr & MMFAR_VALID) !== 0) return mmfar
  if ((cfsr & BFAR_VALID) !== 0) return bfar
  return null
}

function whereItRan(xpsr: number): string {
  const exception = xpsr & EXCEPTION_BITS
  if (exception === 0) return 'the main loop'
  if (exception === SYSTICK) return 'the millisecond tick'
  if (exception >= FIRST_INTERRUPT) {
    return `interrupt ${exception - FIRST_INTERRUPT}`
  }
  return `exception ${exception}`
}

/** An address as the debugger and the map file write it: 0x08001234. */
function hex(value: number): string {
  return `0x${(value >>> 0).toString(16).toUpperCase().padStart(8, '0')}`
}
