// Settings as a text file to keep: one `name = value` line for each.

import type { Hello, Setting } from '../link/messages.ts'
import { showValue } from './values.ts'

interface Backup {
  /** The value's text for each setting the file names. */
  values: Map<string, string>
  /** Lines that aren't `name = value`. */
  unreadable: string[]
}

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
  const backup: Backup = { values: new Map(), unreadable: [] }
  for (const rawLine of text.split('\n')) {
    const line = rawLine.trim()
    if (line === '' || line.startsWith('#')) continue
    const [name, value, ...more] = line.split('=').map((part) => part.trim())
    if (!name || !value || more.length > 0) {
      backup.unreadable.push(line)
    } else {
      backup.values.set(name, value)
    }
  }
  return backup
}
