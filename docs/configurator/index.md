# The settings page

A web page that shows every setting the flight controller has, and changes them over USB. It is
plain HTML and TypeScript with no libraries in the page, and how it looks is a job still to be
done. The code is in
[`configurator/`](https://github.com/benjaminrisbey/drone-project/tree/main/configurator).

Until the firmware has its side of [the settings link](../firmware/3-settings-link.md), the page
talks to a pretend flight controller.

## Running it

```bash
cd configurator
npm install
npm run dev
```

Open the address it prints and press **Use a pretend flight controller**. **Connect over USB**
needs Chrome or Edge, because only they can open a serial port.

| Command | What it does |
|---|---|
| `npm run dev` | Serves the page, and reloads it as you edit |
| `npm test` | Runs the tests |
| `npm run build` | Checks the types and builds the page into `dist/` |
| `npm run format` | Formats the code with Prettier |

## What it does

- **It asks the flight controller for its settings** and makes a box for each.
- **Nothing is sent until you press Write.** The Changes list shows each value now beside the
  new one first, and Write sends exactly that list.
- **After writing, it reads everything back** and shows what the flight controller holds.
- **A written setting is lost at power-off** until you press Save. The page warns for as long
  as the flight controller says it holds unsaved settings.
- **Save and the backup file take what the flight controller holds,** so they wait until what
  you have typed is written or discarded.
- **While the drone is armed or in failsafe, the settings are locked.** The firmware refuses
  changes then anyway: the page is never the safety check.
- **If an answer is lost, or the flight controller restarts, the page closes the link,**
  because it can no longer be sure what the flight controller holds. Connecting again shows
  it.
- **A backup file** is one `name = value` line for each setting. Loading one only fills in the
  boxes.
- **If the firmware crashed before this start, the page says so** as it connects: what went
  wrong, where in the program, and the command that names the line in the code
  ([Faults](../firmware/3-settings-link.md#faults)).

## The motor test

It spins each motor a little, so you can check that it is in its place and turns the right
way. **Take the propellers off first.** It uses
[MOTORS](../firmware/3-settings-link.md#the-motor-test).

- **It is locked until you tick "The propellers are off",** and while the drone is armed or
  in failsafe, or a write, save or reset is running. Each connection starts with the box
  unticked.
- **Each slider is one motor, from 0 to 15 %.** The firmware holds any motor at most at 15 %
  anyway. Beside each slider is what the firmware says that motor is being sent.
- **The motors stop by themselves.** The page asks again every 0.1 s while a slider is above
  0, and the firmware stops a motor half a second after the last request. So closing the page,
  pulling the cable or a crash in the browser all stop them.
- **Stop all motors, unticking the box, a write, arming or disconnecting** put every slider
  back to 0.
- **The firmware decides.** It refuses the test unless it is disarmed, and the page says so.

## Where things are

| Path | What's in it |
|---|---|
| `index.html` | The page |
| `src/main.ts` | Starts the page in the browser |
| `src/page/` | What is on the page, and what each button does |
| `src/link/` | Talking to the flight controller: over USB, or to the pretend one |
| `src/styles/` | How the page looks |
| `tests/` | The tests, in the same folders as the code they test |

| File | What's in it |
|---|---|
| `src/page/page.ts` | What each button does, and what is shown when |
| `src/page/settings-form.ts`, `src/page/live-view.ts` | The settings' boxes, and the live readings |
| `src/page/values.ts`, `src/page/backup.ts` | Values as text, and the backup file |
| `src/page/fault.ts` | A fault report from the firmware, as a sentence |
| `src/page/dom.ts` | Small helpers for the page's elements |
| `src/link/flight-controller.ts` | One function for each thing the page asks the flight controller |
| `src/link/link.ts` | Asking one thing at a time, with the time limit and the second try |
| `src/link/messages.ts`, `src/link/msp.ts`, `src/link/bytes.ts` | The messages, the packets, and the fields in them |
| `src/link/serial.ts` | The USB serial port |
| `src/link/pretend.ts` | The pretend flight controller |

Each file's tests are in the same place under `tests/`, in a file ending `.test.ts`: the tests
for `src/link/msp.ts` are in `tests/link/msp.test.ts`. `main.ts` has none, as it only starts
the page. `tests/helpers/` holds what the tests share.

`tests/firmware.test.ts` is different: it runs the page's code against the firmware's own code,
and `npm test` skips it. [`scripts/check-settings-link.sh`](../firmware/3-settings-link.md#testing-both-sides)
builds what it needs and runs it.

## Changing it

- **The look:** change `index.html` and `src/styles/` freely. `src/page/page.ts` finds elements
  by their `id`, so keep those. A missing one is named in the browser's console.
- **No libraries in the page,** and no framework. The packages in `package.json` only build and
  test it.
- **A test with every piece.** Code that works something out is kept apart from code that
  touches the page, so it can be tested on its own.
- **A new message or field** starts on [The settings link](../firmware/3-settings-link.md),
  then goes in `firmware/tests/settings_link/packets.txt`, then in the code on both sides.
  Then run `scripts/check-settings-link.sh`.
