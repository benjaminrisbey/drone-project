import { describe, expect, it } from 'vitest'
import {
  openSerial,
  serialTransport,
  type SerialPort,
} from '../../src/link/serial.ts'

/** A serial port the test holds both ends of. */
function testPort() {
  let fromBoard!: ReadableStreamDefaultController<Uint8Array>
  const readable = new ReadableStream<Uint8Array>({
    start(controller) {
      fromBoard = controller
    },
  })
  const written: Uint8Array[] = []
  const writable = new WritableStream<Uint8Array>({
    write(bytes) {
      written.push(bytes)
    },
  })
  const state = { baudRate: 0, closed: false }
  const port: SerialPort = {
    readable,
    writable,
    async open({ baudRate }) {
      state.baudRate = baudRate
    },
    async close() {
      // As in the browser, a port can't be closed while either stream is still held.
      if (readable.locked || writable.locked) throw new TypeError('still held')
      state.closed = true
    },
  }
  return { port, state, written, fromBoard }
}

/** Lets the reading loop take what has arrived. */
function settle(): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, 0))
}

describe('openSerial', () => {
  it('opens the port the user picks, at 115200 baud', async () => {
    const { port, state } = testPort()
    const transport = await openSerial({ requestPort: async () => port })

    expect(state.baudRate).toBe(115200)
    await transport.close()
  })

  it('passes on the browser’s error when no port is picked', async () => {
    const noChoice = new Error('No port selected by the user.')
    const serial = { requestPort: () => Promise.reject(noChoice) }

    await expect(openSerial(serial)).rejects.toBe(noChoice)
  })
})

describe('serialTransport', () => {
  it('gives the listener the bytes that arrive', async () => {
    const { port, fromBoard } = testPort()
    const transport = serialTransport(port)
    const heard: number[][] = []
    transport.onBytes((bytes) => heard.push([...bytes]))

    fromBoard.enqueue(Uint8Array.of(0x24, 0x58))
    fromBoard.enqueue(Uint8Array.of(0x3e))
    await settle()

    expect(heard).toEqual([[0x24, 0x58], [0x3e]])
    await transport.close()
  })

  it('writes bytes to the port', async () => {
    const { port, written } = testPort()
    const transport = serialTransport(port)

    await transport.write(Uint8Array.of(1, 2, 3))
    expect(written.map((bytes) => [...bytes])).toEqual([[1, 2, 3]])
    await transport.close()
  })

  it('lets go of both streams and closes the port', async () => {
    const { port, state } = testPort()
    const transport = serialTransport(port)

    await transport.close()
    expect(state.closed).toBe(true)
  })

  it('tells the link when the port is unplugged, once', async () => {
    const { port, fromBoard } = testPort()
    const transport = serialTransport(port)
    let lost = 0
    transport.onLost?.(() => lost++)

    fromBoard.enqueue(Uint8Array.of(1))
    await settle()
    expect(lost).toBe(0)

    fromBoard.error(new Error('The device has been lost.'))
    await settle()
    expect(lost).toBe(1)

    await transport.close()
    expect(lost).toBe(1)
  })

  it('tells a link that starts listening only after the port has gone', async () => {
    const { port, fromBoard } = testPort()
    const transport = serialTransport(port)
    fromBoard.error(new Error('The device has been lost.'))
    await settle()

    let lost = 0
    transport.onLost?.(() => lost++)
    expect(lost).toBe(1)
    await transport.close()
  })

  it('tells the link when the port’s reading ends without an error, too', async () => {
    const { port, fromBoard } = testPort()
    const transport = serialTransport(port)
    let lost = 0
    transport.onLost?.(() => lost++)

    fromBoard.close()
    await settle()
    expect(lost).toBe(1)
    await transport.close()
  })

  it('does not call the port lost when the page closes it', async () => {
    const { port, state } = testPort()
    const transport = serialTransport(port)
    let lost = 0
    transport.onLost?.(() => lost++)

    await transport.close()
    await settle()
    expect(state.closed).toBe(true)
    expect(lost).toBe(0)
  })

  it('still closes after the port is unplugged', async () => {
    const { port, state, fromBoard } = testPort()
    const transport = serialTransport(port)

    fromBoard.error(new Error('The device has been lost.'))
    await settle()

    await expect(transport.close()).resolves.toBeUndefined()
    expect(state.closed).toBe(true)
  })
})
