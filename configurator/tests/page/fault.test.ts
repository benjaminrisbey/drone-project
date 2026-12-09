import { describe, expect, it } from 'vitest'
import { describeFault } from '../../src/page/fault.ts'
import {
  BUS_ERROR_FIELDS,
  UNDEFINED_INSTRUCTION_FIELDS,
} from '../helpers/faults.ts'

describe('a fault, in words', () => {
  it('says what happened, where, who called, and how to find the line', () => {
    expect(describeFault(UNDEFINED_INSTRUCTION_FIELDS)).toBe(
      "The firmware crashed before this start: an instruction the chip doesn't have, " +
        'at 0x08001234 in the main loop, called from 0x08000F57. ' +
        'To find its line: arm-none-eabi-addr2line -e drone_firmware.elf 0x08001234',
    )
  })

  it('names the address it tried to reach when the chip says it knows it', () => {
    expect(describeFault(BUS_ERROR_FIELDS)).toBe(
      'The firmware crashed before this start: a read or write of an address with nothing ' +
        'there (0x60000000), at 0x08002468 in the millisecond tick, called from 0x080024AB. ' +
        'To find its line: arm-none-eabi-addr2line -e drone_firmware.elf 0x08002468',
    )
  })

  it('leaves out an address the chip says is not valid', () => {
    // MMFAR and BFAR hold something, but neither of CFSR's "valid" bits is set.
    const text = describeFault({
      ...BUS_ERROR_FIELDS,
      cfsr: 1 << 9,
    })
    expect(text).not.toContain('0x60000000')
  })

  it('takes MMFAR when its bit says it is the valid one', () => {
    const text = describeFault({
      ...UNDEFINED_INSTRUCTION_FIELDS,
      cfsr: (1 << 1) | (1 << 7),
      mmfar: 0x20020010,
      bfar: 0x60000000,
    })
    expect(text).toContain(
      'a read or write that the memory protection forbids (0x20020010)',
    )
  })

  it.each([
    [0, 'an instruction fetched from an address that can’t hold code'],
    [1, 'a read or write that the memory protection forbids'],
    [4, 'the stack has probably overflowed'],
    [8, 'an instruction fetched from an address with nothing there'],
    [9, 'a read or write of an address with nothing there'],
    [3, 'a restore of the registers at the end of an exception that broke'],
    [5, 'a save of the floating-point registers for an exception that broke'],
    [10, 'a write to an address with nothing there, noticed a little after it'],
    [11, 'a failed restore of the registers at the end of an exception'],
    [12, 'the stack has probably overflowed'],
    [13, 'a failed save of the floating-point registers for an exception'],
    [16, 'an instruction the chip doesn’t have'],
    [17, 'usually a broken function pointer'],
    [18, 'a return from an exception that went wrong'],
    [19, 'a floating-point instruction with the floating-point unit off'],
    [24, 'a read or write at an address that isn’t a multiple of its size'],
    [25, 'a division by zero'],
  ])('reads CFSR bit %i', (bit, words) => {
    const text = describeFault({
      ...UNDEFINED_INSTRUCTION_FIELDS,
      cfsr: 2 ** bit,
    })
    expect(text.replaceAll("'", '’')).toContain(words)
  })

  it('names a stack overflow first, before what it caused', () => {
    const text = describeFault({
      ...UNDEFINED_INSTRUCTION_FIELDS,
      cfsr: (1 << 12) | (1 << 10),
    })
    expect(text).toContain('the stack has probably overflowed')
    expect(text).not.toContain('noticed a little after it')
  })

  it('says only "a fault" for bits it does not know', () => {
    const text = describeFault({ ...UNDEFINED_INSTRUCTION_FIELDS, cfsr: 0 })
    expect(text).toContain('before this start: a fault, at 0x08001234')
  })

  it.each([
    [0x01000000, 'the main loop'],
    [0x0100000f, 'the millisecond tick'],
    [0x01000010, 'interrupt 0'],
    [0x01000036, 'interrupt 38'],
    [0x0100000b, 'exception 11'],
  ])('reads xPSR %s as running in %s', (xpsr, where) => {
    const text = describeFault({ ...UNDEFINED_INSTRUCTION_FIELDS, xpsr })
    expect(text).toContain(`at 0x08001234 in ${where}, called from`)
  })

  it('writes addresses as eight hex digits, high ones too', () => {
    const text = describeFault({
      ...UNDEFINED_INSTRUCTION_FIELDS,
      pc: 0x1f4,
      lr: 0xfffffff9,
    })
    expect(text).toContain(
      'at 0x000001F4 in the main loop, called from 0xFFFFFFF9.',
    )
  })
})
