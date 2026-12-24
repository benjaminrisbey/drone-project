// Asking the flight controller one thing at a time, by the rules on the wiki's "The settings
// link" page.

import { encodePacket, NO_DATA, PacketReader, type Packet } from './msp.ts'

/** Whatever carries the bytes: a USB serial port, or the pretend flight controller. */
export interface Transport {
  write(bytes: Uint8Array): Promise<void>
  /** Sets the one function that is given each piece of bytes that arrives. */
  onBytes(listener: (bytes: Uint8Array) => void): void
  /**
   * Sets the one function that is told when the transport has gone by itself and nothing more
   * will arrive, as when a USB cable is pulled. One that can't tell leaves this out.
   */
  onLost?(listener: () => void): void
  close(): Promise<void>
}

type LinkFailure = 'refused' | 'no answer'

/** The flight controller refused a request, or didn't answer it at all. */
export class LinkError extends Error {
  readonly failure: LinkFailure

  constructor(failure: LinkFailure) {
    super(`the flight controller: ${failure}`)
    this.failure = failure
  }
}

/** How long a reply may take. */
export const REPLY_TIMEOUT_MS = 250
/** A request with no answer is sent once more. After that the link counts as broken. */
const TRIES = 2

interface AskOptions {
  /** For a request that takes longer than most. */
  timeoutMs?: number
  /** Tells this request's reply from a late reply to an earlier one. Without it, any will do. */
  isReply?: (data: Uint8Array) => boolean
}

export class Link {
  private readonly transport: Transport
  private reader = new PacketReader()
  /** Given each packet that arrives while a request is waiting for its answer. */
  private waiting: ((packet: Packet) => void) | null = null
  /** The newest ask. The next one starts when it has finished. */
  private newest: Promise<unknown> = Promise.resolve()
  /** A request went unanswered, or the transport was lost. Every ask from then on fails at once. */
  private broken = false
  /** Ends the wait for the answer to the request that is out, as if its time were up. */
  private endWait: () => void = () => {}

  constructor(transport: Transport) {
    this.transport = transport
    transport.onBytes((bytes) => {
      for (const packet of this.reader.read(bytes)) this.waiting?.(packet)
    })
    // No answer can come any more, to the request that is out or to any after it. Waiting its
    // time out, and then a second try's, would only hold the page still for that long.
    transport.onLost?.(() => {
      this.broken = true
      this.endWait()
    })
  }

  /**
   * Sends a request and resolves with its reply's data. Rejects with a LinkError if the
   * flight controller refuses, or hasn't answered after two tries, or the transport is lost
   * first. An ask made while another is waiting takes its turn.
   */
  ask(
    message: number,
    data: Uint8Array = NO_DATA,
    options: AskOptions = {},
  ): Promise<Uint8Array> {
    const answer = this.newest.then(() => this.askNow(message, data, options))
    // A refused ask mustn't stop the ones after it.
    this.newest = answer.catch(() => {})
    return answer
  }

  close(): Promise<void> {
    return this.transport.close()
  }

  private async askNow(
    message: number,
    data: Uint8Array,
    options: AskOptions,
  ): Promise<Uint8Array> {
    const { timeoutMs = REPLY_TIMEOUT_MS, isReply = () => true } = options
    const request = encodePacket({ direction: '<', message, data })
    const isAnswer = (packet: Packet) =>
      packet.message === message &&
      (packet.direction === '!' ||
        (packet.direction === '>' && isReply(packet.data)))

    for (let attempt = 0; attempt < TRIES && !this.broken; attempt++) {
      const answer = await this.sendAndWait(request, isAnswer, timeoutMs)
      if (answer === null) continue
      if (answer.direction === '!') throw new LinkError('refused')
      return answer.data
    }
    this.broken = true
    throw new LinkError('no answer')
  }

  /** Sends the request once. Resolves with its answer, or with null when the time is up. */
  private sendAndWait(
    request: Uint8Array,
    isAnswer: (packet: Packet) => boolean,
    timeoutMs: number,
  ): Promise<Packet | null> {
    // Half a packet left over from before mustn't swallow this request's answer.
    this.reader = new PacketReader()
    return new Promise((resolve) => {
      const finish = (answer: Packet | null) => {
        clearTimeout(timer)
        this.waiting = null
        this.endWait = () => {}
        resolve(answer)
      }
      const timer = setTimeout(() => finish(null), timeoutMs)
      this.waiting = (packet) => {
        if (isAnswer(packet)) finish(packet)
      }
      this.endWait = () => finish(null)
      // A port that has gone can't be written to. That shows up as no answer.
      this.transport.write(request).catch(() => {})
    })
  }
}
