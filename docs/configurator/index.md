# The settings page

A web page that shows every setting the flight controller has, and changes them over USB. It is
plain HTML and TypeScript with no libraries in the page, and how it looks is a job still to be
done. The code is in
[`configurator/`](https://github.com/benjaminrisbey/drone-project/tree/main/configurator).

It talks to our firmware over [the settings link](../firmware/3-settings-link.md), or, with
nothing plugged in, to a [pretend flight controller](#the-pretend-flight-controller).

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
| `npm run format:check` | Fails if Prettier would change anything: CI runs it, and the pre-commit hooks don't |

## Connecting

**Connect over USB** asks the browser for a serial port: the Lucid's own, which calls itself
`TBS-LUCID-H7`. The page
then asks HELLO, and the status line shows the board's name and the firmware's version. It
stops, and says why, when:

- **The browser has no Web Serial:** the USB button is turned off, with a note.
- **No port was chosen** in the browser's list.
- **Nothing answered on that port,** or **what answered doesn't know our messages.** Is it
  running our firmware?
- **The firmware speaks another version of the message list** (HELLO's first field). The page
  knows only its own, and won't guess.

On Linux, opening the port needs permission: on most distributions, membership of the
`dialout` group (`uucp` on Arch). For the Lucid's own port there is a rule that gives it to
whoever is at the computer instead, `scripts/udev/70-drone-project.rules`.

## What it does

- **It asks the flight controller for its settings** and makes a box for each, grouped by the
  start of their names (`rates.roll`, `angle`, ...), with its limits, unit and default beside
  it. They are text boxes, so that only typing changes one: in a number box an arrow key or a
  turn of the mouse wheel steps the value by 1, which takes a gain of 0.00144 to 0. Decimals
  take a point (`0.5`); the page won't guess at a comma.
- **Nothing is sent until you press Write.** The Changes list shows each value now beside the
  new one first, and Write sends exactly that list. A box that isn't a number, or is outside its
  limits, stops Write until it's fixed. **Discard** puts every box back to what the flight
  controller holds.
- **After writing, it reads everything back** and shows what the flight controller holds. If
  the firmware moved a value to a limit, the page says what it kept.
- **A written setting is lost at power-off** until you press Save. The page warns for as long
  as the flight controller says it holds unsaved settings.
- **Reset all to defaults** asks first, then puts every setting back at its default in the
  flight controller's memory. Like a write, it needs Save to last.
- **Save and the backup file take what the flight controller holds,** so they wait until what
  you have typed is written or discarded.
- **Save waits for the flight controller's answer,** which comes when the settings are stored:
  a second or two, and 15 s at the very most. A save that is refused doesn't say why, so the
  page looks at a live reading. Armed or in failsafe, it says that. Disarmed, the flight
  controller was busy or its flash failed: it still holds the settings until the power goes
  off, and the page says to save again, and to keep them in a backup file if that fails too.
- **Measure level** has the flight controller measure what its accelerometer is off by
  ([CALIBRATE](../firmware/3-settings-link.md#the-accelerometers-level)). Stand the quad level
  and leave it still, then press it: a second later the page shows the three offsets it
  measured and angle mode's two trims back at 0, or says that the quad moved or wasn't level
  and that nothing was changed. Like a write, it needs Save to last, and it waits until what
  you have typed is written or discarded.
- **While the drone is armed or in failsafe, the settings are locked.** The firmware refuses
  changes then anyway: the page is never the safety check.
- **If a request gets no answer twice, or the flight controller restarts,** the page closes the
  link, because it can no longer be sure what the flight controller holds. Connecting again
  shows it.
- **If the USB port goes,** as when the cable is pulled, the browser says so and the page
  closes the link at once, whatever it was waiting for.
- **A backup file,** `drone-settings.txt`, is a `#` line naming the board and firmware, then
  one `name = value` line for each setting. Loading one only fills in the boxes, and lists any
  name the flight controller doesn't have and any line it couldn't read. It can't be loaded
  while armed.
- **The wrong file does no harm.** The page names five unknown settings and five unreadable
  lines at most and counts the rest, asks whether the file is a backup when none of its lines
  is a setting, and doesn't read a file bigger than 1 MB at all. A file that stops straight
  after a value, with no line end, may have been cut short, and that value with it (`0.00` of
  `0.005` is still a number), so the page says which to check.
- **The live view** shows LIVE's readings ([Live data](../firmware/3-settings-link.md#live-data)),
  asked for ten times a second: the state and why it won't arm, the radio link, the mode,
  whether the sensors are faulty, where the flight log is (ready, being written, or why there
  is none), the attitude, the gyro, the rates aimed for, the motors, the battery, the slowest
  step, the missed steps, the motor outputs' two counts, the radio's channels and how long
  it's been running. The battery reads 0 on a board that can't measure it and while its
  readings have stopped, and about 2.6 V on the Lucid with only the USB cable in
  ([why](../firmware/5-lucid-h7.md#step-7-the-battery)).
- **If the firmware crashed before this start, the page says so** as it connects: what went
  wrong, where in the program, and the command that names the line in the code
  ([Faults](../firmware/3-settings-link.md#faults)).
- **If part of the flight controller didn't start, the page says so** as it connects: which
  parts, and whether it will arm. It also says if the saved settings couldn't all be used,
  because they were damaged or were saved by a firmware with a different list of settings, and
  whether the defaults are in use for all of them or only some. Damaged, it won't arm until
  settings have been saved again, and the page says that too. And it says if the watchdog
  restarted the firmware, or the supply fell too low
  ([What didn't start](../firmware/3-settings-link.md#what-didnt-start)).

## The motor test

It spins each motor a little, so you can check that it is in its place and turns the right
way. **Take the propellers off first.** It uses
[MOTORS](../firmware/3-settings-link.md#the-motor-test).

- **It is locked until you tick "The propellers are off",** and while the drone is armed or
  in failsafe, a write, save or reset is running, or the page is hidden. Each connection
  starts with the box unticked.
- **Reset's question stops it.** The browser holds the page still while the question is up, so
  no requests go out and the firmware stops the motors by itself. The page puts the sliders
  back to 0 first, so that answering Cancel doesn't start the motors again.
- **Each slider is one motor, from 0 to 15 %.** The firmware holds any motor at most at 15 %
  anyway. Beside each slider is what the firmware says that motor is being sent.
- **The motors stop by themselves.** The page asks again every 0.1 s while a slider is above
  0, and the firmware stops a motor half a second after the last request. So closing the page,
  pulling the cable or a crash in the browser all stop them.
- **It runs only while the page is showing.** When the browser hides the page, as when you
  switch to another tab or minimise the window, the page puts every slider back to 0, sends
  the motors 0 at once and says why. Move a slider to start again. The browser decides what
  hidden is: a page still on the screen is showing, even while you type in another window.
- **A hidden page would make the motor pulse.** The page waits between requests with a timer,
  and a browser lets a hidden page's timers run only once a second. With the firmware's
  half-second hold, a request a second turns the motor for half a second and stops it for half
  a second, over and over. Measured in Chromium 159: a request every 0.1 s while the page
  showed, and one every 1.0 s behind another tab
  ([what was seen](../firmware/5-lucid-h7.md#the-motors-one-at-a-time)).
- **Anything that locks the test puts every slider back to 0:** unticking the box, a write,
  save or reset, arming or failsafe, the page being hidden. So do **Stop all motors** and
  disconnecting.
- **The firmware decides.** It refuses the test unless it is disarmed, and the page says so.

### A motor that turns the wrong way

Under the sliders each motor has two buttons, **Normal** and **Reversed**: the two ways its ESC
can turn it. Pressing one has the firmware tell that motor's ESC, and tell it to keep it
([DIRECTION](../firmware/3-settings-link.md#a-motors-direction)).

- **Which of the two is clockwise depends on how the motor's wires are soldered,** and the ESC
  never says which is set. So the page can't show it: press one, then spin the motor with its
  slider to see.
- **It takes two seconds,** with every motor stopped, because an ESC takes this only once its
  motor has come to rest. The page holds everything still for 2.5 s, sliders at 0, and then
  says the motor was told. That isn't the ESC's word: if the motor turns as it did before,
  press again.
- **They are locked whenever the sliders are.** The propellers stay off for this too.
- **The ESC keeps it** when the power goes off. Nothing about it is in the flight controller's
  settings, so **Save on the flight controller** has no part in it.
- **The firmware decides** here too. It refuses while armed, and on a board that doesn't drive
  its motors with DShot, and the page says so.

## The pretend flight controller

**Use a pretend flight controller** answers the same messages the firmware does, from
`src/link/pretend.ts`, and the tests talk to it too. It isn't the firmware:

- **It has the firmware's settings and defaults, but made-up limits.** The real limits are
  whatever the firmware sends.
- **It never arms, has no radio link, never reports a fault and always starts well,** so the
  lock, the fault notice and the start-up notice can't be seen with it. Its live readings are a quad rocking gently on the bench.
- **It has no motors,** so a direction it is told changes nothing you can see.
- **It has no accelerometer,** so Measure level always measures the same three offsets, at
  once.
- **It keeps its settings over a disconnect,** as if it stayed powered, but not over reloading
  the page.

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
| `src/page/start-up.ts` | What didn't start, and what became of the saved settings, as sentences |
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
- **The header stays at the top of the window,** so it must stay small: the note in it scrolls
  past four lines. `src/main.ts` keeps the header's height in the CSS variable
  `--header-height`, which places the side column just below it.
- **A notice that comes and goes** is shown and hidden inside an element with `role="status"`
  that is always there, so that a screen reader says it when it appears.
- **No libraries in the page,** and no framework. The packages in `package.json` only build and
  test it.
- **A test with every piece.** Code that works something out is kept apart from code that
  touches the page, so it can be tested on its own.
- **A new message or field** starts on [The settings link](../firmware/3-settings-link.md),
  then goes in `firmware/tests/settings_link/packets.txt`, then in the code on both sides.
  Then run `scripts/check-settings-link.sh`.
- **A change an older page would misread,** such as a field moved, or a new state or "why it
  won't arm" number (the page stops on one it doesn't know), also changes the list's version on
  both sides: `kSettingsListVersion` in the firmware and `LIST_VERSION` in `messages.ts`.
