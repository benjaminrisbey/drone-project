// Starts the page in the browser.

import { byId, publishHeight, saveTextFile } from './page/dom.ts'
import { startPage } from './page/page.ts'
import { PretendFlightController } from './link/pretend.ts'
import { openSerial, type Serial } from './link/serial.ts'

// Only some browsers have Web Serial, and TypeScript's own library doesn't describe it.
const serial = (navigator as Navigator & { serial?: Serial }).serial

// One for as long as the page is open, so it still holds its settings after a disconnect.
const pretend = new PretendFlightController()

startPage({
  openUsb: serial ? () => openSerial(serial) : null,
  openPretend: () => pretend,
  saveTextFile,
})

// The style sheet keeps the side column in view just below the header, which stays at the top
// of the window, and the header's height changes with the note in it.
publishHeight(byId('header', HTMLElement), '--header-height')
