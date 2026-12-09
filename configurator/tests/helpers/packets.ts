// The example packets the firmware's tests check too, for the tests here.

import file from '../../../firmware/tests/settings_link/packets.txt?raw'

/** Each named packet's bytes. */
const packets = new Map<string, Uint8Array>()
for (const line of file.split('\n')) {
  if (line.trim() === '' || line.startsWith('#')) continue
  const [name = '', hex = ''] = line.split(':')
  const bytes = hex
    .trim()
    .split(' ')
    .map((byte) => parseInt(byte, 16))
  packets.set(name, Uint8Array.from(bytes))
}

export const packetNames = [...packets.keys()]

/** The whole packet with this name. */
export function examplePacket(name: string): Uint8Array {
  const bytes = packets.get(name)
  if (!bytes) throw new Error(`packets.txt has no packet called "${name}"`)
  return bytes
}

/** Only the data the packet carries: what is left without its header and checksum. */
export function exampleData(name: string): Uint8Array {
  return examplePacket(name).subarray(8, -1)
}
