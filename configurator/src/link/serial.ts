// A USB serial port as the link's transport, through the browser's Web Serial. Chrome and Edge
// have it.

import type { Transport } from './link.ts'

/** The parts of Web Serial this page uses. TypeScript's own library doesn't describe it. */
export interface SerialPort {
  open(options: { baudRate: number }): Promise<void>
  close(): Promise<void>
  readonly readable: ReadableStream<Uint8Array>
  readonly writable: WritableStream<Uint8Array>
}

export interface Serial {
  requestPort(): Promise<SerialPort>
}

/** A serial port's speed. A flight controller's own USB port, the Lucid's among them, ignores it. */
const BAUD_RATE = 115200

/** Lets the user pick a port from the browser's own list, and opens it. Needs a click first. */
export async function openSerial(serial: Serial): Promise<Transport> {
  const port = await serial.requestPort()
  await port.open({ baudRate: BAUD_RATE })
  return serialTransport(port)
}

/** An open port as a transport. */
export function serialTransport(port: SerialPort): Transport {
  const reader = port.readable.getReader()
  const writer = port.writable.getWriter()
  let listener: (bytes: Uint8Array) => void = () => {}

  // Runs until the port is closed, or until a read fails.
  const reading = (async () => {
    try {
      for (;;) {
        const { value, done } = await reader.read()
        if (done) break
        listener(value)
      }
    } catch {
      // Unplugged, or a line error the port could have carried on after. Either way the
      // reading stops here: the link sees that nothing answers, and the page closes it.
    } finally {
      reader.releaseLock()
    }
  })()

  return {
    write: (bytes) => writer.write(bytes),
    onBytes(next) {
      listener = next
    },
    async close() {
      // Each step can fail on a port that has already gone, and there is nothing to do about it.
      await reader.cancel().catch(() => {})
      await reading
      writer.releaseLock()
      await port.close().catch(() => {})
    },
  }
}
