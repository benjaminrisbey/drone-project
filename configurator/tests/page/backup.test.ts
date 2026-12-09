import { describe, expect, it } from 'vitest'
import { backupText, readBackup } from '../../src/page/backup.ts'
import type { Hello, Setting } from '../../src/link/messages.ts'
import { PretendFlightController } from '../../src/link/pretend.ts'

const HELLO: Hello = {
  listVersion: 1,
  settingCount: 2,
  firmwareVersion: '0.1.0',
  board: 'NUCLEO-F411RE',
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
      '# Drone settings from NUCLEO-F411RE, firmware 0.1.0\n' +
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

  it('reads back everything backupText writes', () => {
    const settings = new PretendFlightController().settings
    const backup = readBackup(backupText(HELLO, settings))

    expect(backup.unreadable).toEqual([])
    expect(backup.values.size).toBe(settings.length)
    for (const setting of settings) {
      const text = backup.values.get(setting.name)
      expect(Math.fround(Number(text))).toBe(setting.value)
    }
  })
})
