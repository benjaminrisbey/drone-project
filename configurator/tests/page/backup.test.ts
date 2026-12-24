import { describe, expect, it } from 'vitest'
import { backupText, readBackup, restoreReport } from '../../src/page/backup.ts'
import type { Hello, Setting } from '../../src/link/messages.ts'
import { PretendFlightController } from '../../src/link/pretend.ts'
import tune from '../../../firmware/bsp/lucid_h7/betaflight-tune.txt?raw'

const HELLO: Hello = {
  listVersion: 1,
  settingCount: 2,
  firmwareVersion: '0.1.0',
  board: 'TBS-LUCID-H7',
}

const SETTINGS: Setting[] = [
  {
    index: 0,
    name: 'gyro_cutoff_hz',
    unit: 'Hz',
    value: 60,
    lowest: 0,
    highest: 500,
    default: 60,
  },
  {
    index: 1,
    name: 'rates.roll.kp',
    unit: '',
    value: Math.fround(0.005),
    lowest: 0,
    highest: Math.fround(0.05),
    default: Math.fround(0.005),
  },
]

describe('backupText', () => {
  it('writes a line saying where the settings came from, then one for each', () => {
    expect(backupText(HELLO, SETTINGS)).toBe(
      '# Drone settings from TBS-LUCID-H7, firmware 0.1.0\n' +
        'gyro_cutoff_hz = 60\n' +
        'rates.roll.kp = 0.005\n',
    )
  })
})

describe('readBackup', () => {
  it('reads each line’s name and value', () => {
    const backup = readBackup('gyro_cutoff_hz = 60\nrates.roll.kp = 0.005\n')
    expect([...backup.values]).toEqual([
      ['gyro_cutoff_hz', '60'],
      ['rates.roll.kp', '0.005'],
    ])
    expect(backup.unreadable).toEqual([])
  })

  it('skips empty lines and lines that start with #', () => {
    const backup = readBackup('# a note\n\n  \nangle.kp = 6\n# another\n')
    expect([...backup.values]).toEqual([['angle.kp', '6']])
    expect(backup.unreadable).toEqual([])
  })

  it('reads lines however they are spaced, and Windows line ends', () => {
    const backup = readBackup(
      '  angle.kp=6\r\nangle.max_tilt_deg   =   55  \r\n',
    )
    expect([...backup.values]).toEqual([
      ['angle.kp', '6'],
      ['angle.max_tilt_deg', '55'],
    ])
  })

  it('lists the lines that are not name = value', () => {
    const backup = readBackup(
      'angle.kp = 6\nno equals sign\n= 5\nangle.kp =\na = b = c\n',
    )
    expect([...backup.values]).toEqual([['angle.kp', '6']])
    expect(backup.unreadable).toEqual([
      'no equals sign',
      '= 5',
      'angle.kp =',
      'a = b = c',
    ])
  })

  it('keeps the later value when a name comes twice', () => {
    const backup = readBackup('angle.kp = 6\nangle.kp = 7\n')
    expect(backup.values.get('angle.kp')).toBe('7')
  })

  it('names the setting on a last line that was never ended', () => {
    // What is left of "rates.roll.kp = 0.005" and its line end when the file is cut two bytes
    // short: still a number, 0, and not the one that was meant.
    const backup = readBackup('angle.kp = 6\nrates.roll.kp = 0.00')
    expect(backup.values.get('rates.roll.kp')).toBe('0.00')
    expect(backup.unended).toBe('rates.roll.kp')
  })

  it('names none when the text ends with a line end, or with a line that gives no value', () => {
    for (const text of [
      '',
      'angle.kp = 6\n',
      'angle.kp = 6\r\n',
      'angle.kp = 6\n\n  ',
      'angle.kp = 6\n# the end',
      'angle.kp = 6\nnot a line',
    ]) {
      expect(readBackup(text).unended, JSON.stringify(text)).toBeNull()
    }
  })

  it('reads back everything backupText writes', () => {
    const settings = new PretendFlightController().settings
    const backup = readBackup(backupText(HELLO, settings))

    expect(backup.unreadable).toEqual([])
    expect(backup.unended).toBeNull()
    expect(backup.values.size).toBe(settings.length)
    for (const setting of settings) {
      const text = backup.values.get(setting.name)
      expect(Math.fround(Number(text))).toBe(setting.value)
    }
  })
})

describe('restoreReport', () => {
  const NAMES = ['angle.kp', 'angle.max_tilt_deg', 'rates.roll.kp']

  it('says how many settings were loaded, and that nothing is sent yet', () => {
    const backup = readBackup('angle.kp = 7\nangle.max_tilt_deg = 60\n')
    expect(restoreReport('tuned.txt', backup, NAMES)).toBe(
      'Loaded 2 settings from tuned.txt. Nothing is sent until you press Write.',
    )
  })

  it('names the settings the flight controller does not have, and the lines that could not be read', () => {
    const backup = readBackup('angle.kp = 7\nold.setting = 3\nnot a line\n')
    expect(restoreReport('old.txt', backup, NAMES)).toBe(
      'Loaded 1 setting from old.txt. Nothing is sent until you press Write. ' +
        "The flight controller has no old.setting. These lines couldn't be read: not a line.",
    )
  })

  it('names five of each at most, and counts the rest', () => {
    const lines = []
    for (let i = 1; i <= 8; i++) lines.push(`old.${i} = ${i}`)
    for (let i = 1; i <= 7; i++) lines.push(`junk ${i}`)
    const report = restoreReport(
      'old.txt',
      readBackup(['angle.kp = 7', ...lines].join('\n') + '\n'),
      NAMES,
    )

    expect(report).toContain(
      'The flight controller has no old.1, old.2, old.3, old.4, old.5 and 3 more.',
    )
    expect(report).toContain(
      "These lines couldn't be read: junk 1; junk 2; junk 3; junk 4; junk 5 and 2 more.",
    )
  })

  it('shows only the start of a long line or name', () => {
    const long = 'x'.repeat(500)
    const report = restoreReport(
      'old.txt',
      readBackup(`angle.kp = 7\n${long}\n${long} = 1\n`),
      NAMES,
    )

    expect(report).toContain(`couldn't be read: ${'x'.repeat(40)}….`)
    expect(report).toContain(`has no ${'x'.repeat(40)}….`)
    expect(report.length).toBeLessThan(300)
  })

  it('stays short for a file that is no backup at all, and asks whether it is one', () => {
    // The shape of a Betaflight "dump": 300 lines, none of them ours.
    const dump = []
    for (let i = 0; i < 200; i++)
      dump.push(`set betaflight_setting_${i} = ${i}`)
    for (let i = 0; i < 100; i++) dump.push(`resource MOTOR ${i} B0${i % 10}`)
    const report = restoreReport(
      'dump.txt',
      readBackup(dump.join('\n') + '\n'),
      NAMES,
    )

    expect(report).toMatch(/^Loaded 0 settings from dump\.txt\. /)
    expect(report).toContain('and 195 more.')
    expect(report).toContain('and 95 more.')
    expect(report).toContain(
      'Is it a file that “Save settings to a file” made?',
    )
    // With no value in any box there is nothing for Write to send.
    expect(report).not.toContain('press Write')
    expect(report.length).toBeLessThan(600)
  })

  it('says to check the value on a last line that was never ended', () => {
    const backup = readBackup('angle.kp = 6\nrates.roll.kp = 0.00')
    expect(restoreReport('cut.txt', backup, NAMES)).toBe(
      'Loaded 2 settings from cut.txt. Nothing is sent until you press Write. ' +
        'The file stops straight after its value for rates.roll.kp, with no line end. ' +
        'If the file was cut short, that value may be too: check it.',
    )
  })

  it('says nothing of an unended last line whose value went into no box', () => {
    const backup = readBackup('angle.kp = 6\nold.setting = 0.00')
    expect(restoreReport('cut.txt', backup, NAMES)).toBe(
      'Loaded 1 setting from cut.txt. Nothing is sent until you press Write. ' +
        'The flight controller has no old.setting.',
    )
  })
})

describe('the Lucid H7’s Betaflight tune', () => {
  // firmware/bsp/lucid_h7/betaflight-tune.txt, which the page restores like a backup. The
  // firmware's tests check its numbers; these check the page reads all of it.
  it('reads every line, and names only settings the flight controller has', () => {
    const backup = readBackup(tune)
    expect(backup.unreadable).toEqual([])
    expect(backup.unended).toBeNull()
    expect(backup.values.size).toBe(33)
    const names = new PretendFlightController().settings.map((s) => s.name)
    for (const [name, value] of backup.values) {
      expect(names).toContain(name)
      expect(Number.isFinite(Number(value))).toBe(true)
    }
  })
})
