import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { Link, REPLY_TIMEOUT_MS } from '../../src/link/link.ts'
import { encodePacket, NO_DATA } from '../../src/link/msp.ts'
import { TestTransport } from '../helpers/transport.ts'

const LIVE = 0x5001
const SETTING = 0x5010

/** Lets the link get as far as it can without time passing. */
function settle(): Promise<unknown> {
  return vi.advanceTimersByTimeAsync(0)
}

/** The data the ask has resolved with by now, or 'still waiting'. */
async function soFar(
  asking: Promise<Uint8Array>,
): Promise<number[] | 'still waiting'> {
  let result: number[] | 'still waiting' = 'still waiting'
  asking.then(
    (data) => {
      result = [...data]
    },
    () => {},
  )
  await settle()
  return result
}

let transport: TestTransport
let link: Link

beforeEach(() => {
  vi.useFakeTimers()
  transport = new TestTransport()
  link = new Link(transport)
})

afterEach(() => {
  vi.useRealTimers()
})

describe('Link.ask', () => {
  it('sends the request as one packet', async () => {
    void link.ask(SETTING, Uint8Array.of(3, 0)).catch(() => {})
    await settle()

    expect(transport.written).toEqual([
      encodePacket({
        direction: '<',
        message: SETTING,
        data: Uint8Array.of(3, 0),
      }),
    ])
  })

  it('resolves with the reply’s data', async () => {
    const asking = link.ask(LIVE)
    await settle()
    transport.answer('>', LIVE, Uint8Array.of(1, 2, 3))

    expect([...(await asking)]).toEqual([1, 2, 3])
  })

  it('rejects when the flight controller refuses', async () => {
    const asking = link.ask(LIVE)
    await settle()
    transport.answer('!', LIVE)

    await expect(asking).rejects.toMatchObject({ failure: 'refused' })
  })

  it('asks once more after 250 ms, then gives up', async () => {
    const failed = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await settle()
    expect(transport.written).toHaveLength(1)

    await vi.advanceTimersByTimeAsync(REPLY_TIMEOUT_MS - 1)
    expect(transport.written).toHaveLength(1)
    await vi.advanceTimersByTimeAsync(1)
    expect(transport.written).toHaveLength(2)

    await vi.advanceTimersByTimeAsync(REPLY_TIMEOUT_MS)
    await failed
    expect(transport.written).toHaveLength(2)
  })

  it('takes the answer to the second try', async () => {
    const asking = link.ask(LIVE)
    await vi.advanceTimersByTimeAsync(REPLY_TIMEOUT_MS)
    transport.answer('>', LIVE, Uint8Array.of(9))

    expect([...(await asking)]).toEqual([9])
  })

  it('waits longer when told to', async () => {
    const asking = link.ask(LIVE, NO_DATA, { timeoutMs: 3000 })
    await vi.advanceTimersByTimeAsync(2999)
    expect(transport.written).toHaveLength(1)
    transport.answer('>', LIVE)

    await expect(asking).resolves.toEqual(NO_DATA)
  })

  it('ignores an answer to a different message', async () => {
    const asking = link.ask(LIVE)
    await settle()
    transport.answer('>', SETTING, Uint8Array.of(7))
    transport.answer('!', SETTING)
    transport.answer('>', LIVE, Uint8Array.of(1))

    expect([...(await asking)]).toEqual([1])
  })

  it('ignores a request coming the other way', async () => {
    const failed = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await settle()
    transport.answer('<', LIVE)

    await vi.advanceTimersByTimeAsync(2 * REPLY_TIMEOUT_MS)
    await failed
  })

  it('ignores a reply that isReply turns down, such as a late one', async () => {
    const isAboutSetting4 = (data: Uint8Array) => data[0] === 4
    const asking = link.ask(SETTING, Uint8Array.of(4, 0), {
      isReply: isAboutSetting4,
    })
    await settle()
    transport.answer('>', SETTING, Uint8Array.of(3, 0, 99))
    transport.answer('>', SETTING, Uint8Array.of(4, 0, 55))

    expect([...(await asking)]).toEqual([4, 0, 55])
  })

  it('takes a refusal whatever isReply says, as a refusal has no data', async () => {
    const asking = link.ask(SETTING, Uint8Array.of(4, 0), {
      isReply: () => false,
    })
    await settle()
    transport.answer('!', SETTING)

    await expect(asking).rejects.toMatchObject({ failure: 'refused' })
  })

  it('sends one request at a time, in the order asked', async () => {
    const first = link.ask(LIVE)
    const second = link.ask(SETTING, Uint8Array.of(0, 0))
    await settle()
    expect(transport.written).toHaveLength(1)

    transport.answer('>', LIVE, Uint8Array.of(1))
    await first
    await settle()
    expect(transport.written).toHaveLength(2)

    transport.answer('>', SETTING, Uint8Array.of(2))
    expect([...(await second)]).toEqual([2])
  })

  it('carries on with the next ask after a refusal', async () => {
    const refused = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'refused',
    })
    const second = link.ask(SETTING)
    await settle()
    transport.answer('!', LIVE)
    await refused
    await settle()

    transport.answer('>', SETTING, Uint8Array.of(5))
    expect([...(await second)]).toEqual([5])
  })

  it('counts as broken once a request has gone unanswered: later asks fail at once', async () => {
    const failed = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await vi.advanceTimersByTimeAsync(2 * REPLY_TIMEOUT_MS)
    await failed
    expect(transport.written).toHaveLength(2)

    await expect(link.ask(SETTING)).rejects.toMatchObject({
      failure: 'no answer',
    })
    expect(transport.written).toHaveLength(2)
  })

  it('gives each request its full time, however quickly the one before was answered', async () => {
    const first = link.ask(LIVE)
    await settle()
    transport.answer('>', LIVE)
    await first

    // Sent 100 ms after the first, and answered after the first's time would have run out.
    await vi.advanceTimersByTimeAsync(100)
    const second = link.ask(SETTING)
    await vi.advanceTimersByTimeAsync(REPLY_TIMEOUT_MS - 90)
    transport.answer('>', SETTING, Uint8Array.of(6))

    expect(await soFar(second)).toEqual([6])
  })

  it('is not held up by half a packet left over from before', async () => {
    // The start of a packet that says 128 bytes follow, which never come.
    transport.receive(
      Uint8Array.of(0x24, 0x58, 0x3e, 0, 0x01, 0x50, 128, 0, 1, 2, 3),
    )
    const asking = link.ask(LIVE)
    await settle()
    transport.answer('>', LIVE, Uint8Array.of(7))

    expect(await soFar(asking)).toEqual([7])
  })

  it('counts a port that can’t be written to as no answer', async () => {
    transport.broken = true
    const failed = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await vi.advanceTimersByTimeAsync(2 * REPLY_TIMEOUT_MS)
    await failed
  })

  it('gives up at once when the transport is lost, without waiting its time out or trying again', async () => {
    const failed = expect(
      link.ask(LIVE, NO_DATA, { timeoutMs: 12_000 }),
    ).rejects.toMatchObject({ failure: 'no answer' })
    await settle()
    expect(transport.written).toHaveLength(1)

    transport.lose()
    // No time passes: the wait is over now, not in 12 s, and not in 24.
    await settle()
    await failed
    expect(transport.written).toHaveLength(1)
    expect(vi.getTimerCount()).toBe(0)
  })

  it('fails the asks that were waiting their turn as well, and every later one, when the transport is lost', async () => {
    const first = expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    const second = expect(link.ask(SETTING)).rejects.toMatchObject({
      failure: 'no answer',
    })
    await settle()
    transport.lose()
    await settle()
    await first
    await second

    await expect(link.ask(LIVE)).rejects.toMatchObject({
      failure: 'no answer',
    })
    // Only the request that was out when it went: nothing is sent into a transport that has gone.
    expect(transport.written).toHaveLength(1)
  })

  it('fails every ask at once when the transport was lost with no request out', async () => {
    const answered = link.ask(LIVE)
    await settle()
    transport.answer('>', LIVE)
    await answered

    transport.lose()
    await expect(link.ask(SETTING)).rejects.toMatchObject({
      failure: 'no answer',
    })
    expect(transport.written).toHaveLength(1)
  })

  it('works with a transport that can’t tell when it is lost', async () => {
    const plain = new TestTransport()
    const withoutOnLost = {
      write: (bytes: Uint8Array) => plain.write(bytes),
      onBytes: (listener: (bytes: Uint8Array) => void) =>
        plain.onBytes(listener),
      close: () => plain.close(),
    }
    const asking = new Link(withoutOnLost).ask(LIVE)
    await settle()
    plain.answer('>', LIVE, Uint8Array.of(3))

    expect([...(await asking)]).toEqual([3])
  })

  it('reads an answer that arrives in pieces', async () => {
    const asking = link.ask(LIVE)
    await settle()
    const reply = encodePacket({
      direction: '>',
      message: LIVE,
      data: Uint8Array.of(4, 5),
    })
    transport.receive(reply.subarray(0, 5))
    transport.receive(reply.subarray(5))

    expect([...(await asking)]).toEqual([4, 5])
  })
})

describe('Link.close', () => {
  it('closes the transport', async () => {
    await link.close()
    expect(transport.closed).toBe(true)
  })
})
