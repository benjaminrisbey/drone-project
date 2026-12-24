// Settings as a text file to keep: one `name = value` line for each.

import type { Hello, Setting } from '../link/messages.ts'
import { showValue } from './values.ts'

interface Backup {
  /** The value's text for each setting the file names. */
  values: Map<string, string>
  /** Lines that aren't `name = value`. */
  unreadable: string[]
  /**
   * The name on the file's last line, if that line gives a value and the text stops straight
   * after it, with no line end. A file this page wrote ends every line, so the value may have
   * lost its own end: `kp = 0.00` of `kp = 0.005` is still a number. Null otherwise.
   */
  unended: string | null
}

/** How many names, or lines, a report gives before it only counts the rest. */
const NAMED_AT_MOST = 5
/** How much of one line that couldn't be read a report shows. */
const LINE_AT_MOST = 40

/** The file's text for these settings. */
export function backupText(hello: Hello, settings: Setting[]): string {
  const lines = [
    `# Drone settings from ${hello.board}, firmware ${hello.firmwareVersion}`,
    ...settings.map(
      (setting) => `${setting.name} = ${showValue(setting.value)}`,
    ),
  ]
  return lines.join('\n') + '\n'
}

/** Reads a backup file's text. Lines that start with # and empty lines are skipped. */
export function readBackup(text: string): Backup {
  const backup: Backup = { values: new Map(), unreadable: [], unended: null }
  const lines = text.split('\n')
  lines.forEach((rawLine, index) => {
    const line = rawLine.trim()
    if (line === '' || line.startsWith('#')) return
    const [name, value, ...more] = line.split('=').map((part) => part.trim())
    if (!name || !value || more.length > 0) {
      backup.unreadable.push(line)
      return
    }
    backup.values.set(name, value)
    // The text after the last line end, if any, is a line that was never ended.
    if (index === lines.length - 1) backup.unended = name
  })
  return backup
}

/**
 * What to tell the user once a backup file's values are in the boxes, for a flight controller
 * with settings of these names. Every list in it is kept short, however long the file: a file
 * that is no backup at all can hold hundreds of lines, and the note it goes in is in the
 * page's header, which stays in view.
 */
export function restoreReport(
  fileName: string,
  backup: Backup,
  settingNames: string[],
): string {
  const loaded = settingNames.filter((name) => backup.values.has(name))
  const unknown = [...backup.values.keys()].filter(
    (name) => !settingNames.includes(name),
  )
  const report = [`Loaded ${count(loaded.length, 'setting')} from ${fileName}.`]
  if (loaded.length > 0) report.push('Nothing is sent until you press Write.')
  if (unknown.length > 0) {
    report.push(`The flight controller has no ${someOf(unknown, ', ')}.`)
  }
  if (backup.unreadable.length > 0) {
    report.push(
      `These lines couldn't be read: ${someOf(backup.unreadable, '; ')}.`,
    )
  }
  if (loaded.length === 0) {
    report.push('Is it a file that “Save settings to a file” made?')
  } else if (backup.unended !== null && loaded.includes(backup.unended)) {
    report.push(
      `The file stops straight after its value for ${backup.unended}, with no line end. ` +
        'If the file was cut short, that value may be too: check it.',
    )
  }
  return report.join(' ')
}

/** The first few of these, each cut to a line's length, and how many more there are. */
function someOf(things: string[], between: string): string {
  const shown = things.slice(0, NAMED_AT_MOST).map(shortened).join(between)
  const more = things.length - NAMED_AT_MOST
  return more > 0 ? `${shown} and ${more} more` : shown
}

function shortened(text: string): string {
  return text.length > LINE_AT_MOST ? `${text.slice(0, LINE_AT_MOST)}…` : text
}

/** "1 setting", "2 settings". */
function count(howMany: number, thing: string): string {
  return `${howMany} ${thing}${howMany === 1 ? '' : 's'}`
}
