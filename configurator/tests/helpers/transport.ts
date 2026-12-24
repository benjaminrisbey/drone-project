// A transport for tests, on which the test plays the flight controller by hand.

import type { Transport } from '../../src/link/link.ts'
import { encodePacket, NO_DATA, type Direction } from '../../src/link/msp.ts'

export class TestTransport implements Transport {
  /** Every packet the link sent. */
  written: Uint8Array[] = []
  closed = false
  /** Set to make writing fail, as on a port that has gone. */
  broken = false
  private listener: (bytes: Uint8Array) => void = () => {}
  private lostListener: () => void = () => {}

  write(bytes: Uint8Array): Promise<void> {
    if (this.broken) return Promise.reject(new Error('the port has gone'))
    this.written.push(bytes)
    return Promise.resolve()
  }

  onBytes(listener: (bytes: Uint8Array) => void): void {
    this.listener = listener
  }

  onLost(listener: () => void): void {
    this.lostListener = listener
  }

  close(): Promise<void> {
    this.closed = true
    return Promise.resolve()
  }

  /** The transport goes by itself, as a USB port does when its cable is pulled. */
  lose(): void {
    this.lostListener()
  }

  /** Bytes arrive from the flight controller. */
  receive(bytes: Uint8Array): void {
    this.listener(bytes)
  }

  /** A whole packet arrives from the flight controller. */
  answer(
    direction: Direction,
    message: number,
    data: Uint8Array = NO_DATA,
  ): void {
    this.receive(encodePacket({ direction, message, data }))
  }
}
