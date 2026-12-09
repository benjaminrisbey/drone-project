// @vitest-environment jsdom
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { byId, make, saveTextFile } from '../../src/page/dom.ts'

beforeEach(() => {
  document.body.innerHTML = '<button id="write">Write</button><p id="note"></p>'
})

afterEach(() => {
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

describe('byId', () => {
  it('finds the element with the id', () => {
    expect(byId('write', HTMLButtonElement).textContent).toBe('Write')
    expect(byId('note', HTMLElement).tagName).toBe('P')
  })

  it('throws and names the id when index.html has no such element', () => {
    expect(() => byId('save', HTMLButtonElement)).toThrow(
      'index.html needs a HTMLButtonElement with id="save"',
    )
  })

  it('throws when the element is of another kind', () => {
    expect(() => byId('note', HTMLButtonElement)).toThrow('id="note"')
  })
})

describe('make', () => {
  it('makes an element of the kind asked for, with the text given', () => {
    const cell = make('td', '55 deg')
    expect(cell.tagName).toBe('TD')
    expect(cell.textContent).toBe('55 deg')
  })

  it('makes an empty element when no text is given', () => {
    expect(make('span').textContent).toBe('')
  })

  it('takes the text as text, not as HTML', () => {
    expect(make('td', '<b>bold</b>').children).toHaveLength(0)
  })
})

describe('saveTextFile', () => {
  it('clicks a download link to the text, under the file name given', async () => {
    // jsdom has neither of these, so the test stands in for the browser.
    const blobs: Blob[] = []
    const createObjectURL = vi.fn((blob: Blob) => {
      blobs.push(blob)
      return 'blob:settings'
    })
    const revokeObjectURL = vi.fn()
    vi.stubGlobal('URL', { createObjectURL, revokeObjectURL })
    const clicked: HTMLAnchorElement[] = []
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (
      this: HTMLAnchorElement,
    ) {
      clicked.push(this)
    })

    saveTextFile('drone-settings.txt', 'angle.kp = 6\n')

    expect(clicked).toHaveLength(1)
    expect(clicked[0]?.download).toBe('drone-settings.txt')
    expect(clicked[0]?.getAttribute('href')).toBe('blob:settings')
    expect(blobs[0]?.type).toBe('text/plain')
    expect(blobs[0]?.size).toBe('angle.kp = 6\n'.length)
    expect(revokeObjectURL).toHaveBeenCalledWith('blob:settings')
  })
})
