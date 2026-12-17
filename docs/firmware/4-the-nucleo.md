# The Nucleo on the breadboard

ST's Nucleo-F411RE (an STM32F411, 100 MHz, with an ST-Link debugger built in) is where the
firmware is developed, before it goes on the drone. Its board folder is
`firmware/bsp/nucleo_f411re/`.

## Wiring

| What | Nucleo pin | Notes |
|---|---|---|
| Green LED (LD2) | PA5 | On the board |
| Settings link | PA2, PA3 (USART2) | On the board: the ST-Link's USB serial port, 115 200 baud |
| Receiver's RX | PA9 (D8, USART1 TX) | The RP3 needs 5 V; its signals are 3.3 V |
| Receiver's TX | PA10 (D2, USART1 RX) | 420 000 baud |
| IMU SCK, MISO, MOSI | PB13, PB14, PB15 (SPI2) | The ICM-42688 is a 3.3 V chip |
| IMU CS | PB12 | |
| IMU INT1 | PC7 (D9) | The data-ready signal that paces the loop |
| Motors 1 to 4 | PA6 (D12), PA7 (D11), PB0 (A3), PB1 | TIM3's channels 1 to 4 |

All grounds joined. From the ESC's cable, connect only a motor's signal wire and ground: the
same cable carries battery voltage.

The IMU's axes are set in `board.hpp` (`kImuAxes`) for a chip lying flat, face up, with its X
arrow pointing forward. That's a guess until the IMU arrives: check it with the self-test (flat
and still, the accelerometer must read 0, 0, -1 g) and the settings page (rolling right must give
a positive roll rate).

## Inside the chip

| What | Uses |
|---|---|
| Motors | TIM3, channels 1 to 4, with DMA1 stream 2 (channel 5, TIM3's update) writing each slot's four widths. `kMotorProtocol` in `board.hpp` picks DShot600, DShot300 or PWM at 400 Hz |
| Microseconds | TIM5, a 32-bit timer; the millisecond tick follows it |
| The self-test's measurements | TIM2 |
| Flash | 512 KiB: the program gets the first 384 KiB, and sector 7, the last 128 KiB at `0x08060000`, keeps the settings |

## The self-test

A second program for the board, `drone_selftest`, checks the drivers against the chip itself,
with nothing wired up. One command flashes it, runs it and prints its report:

```bash
cmake --build --preset firmware-nucleo-debug --target selftest
```

```text
Self-test, NUCLEO-F411RE, firmware 0.1.0
clock: 100000000 Hz, from the ST-Link's 8 MHz clock; 100 ticks took 100000 us  [PASS]
DShot on the pins: M1 0x0000, M2 0x5104, M3 0x9BEC, M4 0xFFEE: read back from the pins, slowed 10000 times  [PASS]
DShot command on the pins: M1 0x0000, M2 0x0110, M3 0x0000, M4 0x0000: read back from the pins, slowed 10000 times  [PASS]
DShot600: 20000 frames, 0 us apart: time high within 0 .. 0 ticks of the bits sent; a frame takes 102 us  [PASS]
...
fault handler: the board restarted; the record says PC 0x08004E3C (where the fault was made), in the main loop, CFSR 0x00010000, HFSR 0x40000000  [PASS]
13 passed, 0 failed.
```

Flash the firmware again afterwards (`--target flash`). The command runs
`scripts/run-selftest.sh`, which talks to `/dev/ttyACM0` unless `DRONE_SERIAL_PORT` names another
port (on a Mac, something like `/dev/cu.usbmodem…`), and fails if a check fails or the report
doesn't finish.

To run it by hand instead, flash it with `--target flash-selftest`, open the board's serial port
at 115 200 baud and press Enter. While it waits, it says it's ready every 3 s and flashes the
LED briefly once a second, unlike the firmware's blink. The board restarts once near the end, in
the fault handler check; the report carries on after it.

!!! warning "ESC unplugged, or propellers off"
    The test makes throttle signals, but with the pins switched away from the timer, so they stay
    inside the chip. What reaches the motor pins is "stop" (a DShot frame of 0, and PWM's
    1000 µs), and two frames slowed 10 000 times, which no ESC accepts. Don't rely on that.

| Check | What it proves | How |
|---|---|---|
| Clock | The chip runs at 100 MHz from the ST-Link's crystal, and the millisecond count keeps time | Reads the clock registers, and times 100 ticks |
| DShot on the pins | The right frame comes out of the right pin, first bit first, and the line ends low | Sends one frame 10 000 times slower and reads the pins |
| DShot command on the pins | A [command](../protocols/2-dshot.md#commands) for one motor's ESC ("turn the reversed way", for motor 2) comes out of that motor's pin, and "stop" out of the other three | The same, with the frame that changing [a motor's direction](3-settings-link.md#a-motors-direction) sends |
| DShot600, DShot300 | Every frame at real speed is high for as long as its bits add up to, within a timer tick a bit, with random throttle on all four motors | A second timer counts only while a motor's output is high |
| DShot600, paced | The same with frames 0.9 ms apart, close to the loop's 1 ms, not back to back | The same second timer |
| PWM | Pulses of 1000 to 2000 µs, every 2500 µs | The same second timer |
| Motors stop now | What the fault handler does first: every motor pin goes low and stays low, even as DShot frames go on being started | Reads the pins while PWM runs, after `stop_now()`, and while 20 frames are sent |
| Receiver port | CRSF frames at 420 000 baud arrive whole, and the link counts as lost after 300 ms of silence (its limit is 250 ms) | The port listens to its own transmit line |
| IMU | With the IMU wired: its identity, and 1 g and no rotation at rest. With none: the SPI bus clocks bytes in | Reads it, or reads the bus with the pin pulled each way |
| IMU interrupt | The data-ready pin interrupts: 1000 times a second with the IMU, or on three edges made without it | Counts interrupts |
| Settings flash | The linker script keeps a whole 128 KiB sector for the settings. It also prints whether that holds saved settings, which doesn't change the result | Reads it; nothing is written |
| Fault handler | A [crash](index.md#when-the-program-crashes) restarts the board and leaves a record of where it happened and why | Runs an instruction the chip doesn't have, then reads the record after the restart. Its counts so far wait in RAM that start-up doesn't clear, as the record does |

The settings link itself is checked from the other end: connect
[the settings page](../configurator/index.md) over USB, change a setting, save, unplug and plug
in again.

### What the self-test found

The first version of the DShot output left its timer running between frames. On the pins,
slowed down, every frame was right. At real speed about one frame in fifteen was wrong: the DMA
could start rewriting the four pulse widths just before a period ended, and the motors got half
of one slot's widths and half of the next. An ESC throws such a frame away, so the motor would
still have turned, on fewer commands than we sent.

The output now stops the timer while it sets a frame up (`motors.cpp`), and the self-test sends
30 000 frames without one wrong.

## Checking the receiver and the motor test

Two more scripts in `scripts/bench/` check things over the settings link, with the firmware
itself on the board, not the self-test:

| Script | What it checks |
|---|---|
| `rc_check.py /dev/ttyACM0 120` | The real receiver. Move every stick to both ends, flip the ARM and mode switches, and switch the radio off and on: it stops when it has seen each channel move and the link drop and come back, or says what it didn't see when the 120 s are up |
| `fault_motors.py /dev/ttyACM0 fault` | Prints what the fault handler wrote down, register by register ([Faults](3-settings-link.md#faults)) |
| `fault_motors.py /dev/ttyACM0 motors --props-off` | The motor test's rules: more than 15 % is held at 15 %, a request holds for half a second, and the motors stop by themselves. `motors-save` checks that saving ends a test |

!!! warning "The motor checks spin the motors"
    With an ESC connected, `motors` and `motors-save` turn the motors at up to 15 %. Propellers
    off, or nothing on the motor pins. They refuse to start without `--props-off`.

## Spinning one motor

To spin one of the drone's motors from the Nucleo, before the Lucid: connect only that motor's
signal wire and ground, power the drone through the smoke stopper, and take the propellers off.
Then use the settings page's motor test: it sends that motor up to 15 % with the quad disarmed,
and needs neither the IMU nor the radio. It stops by itself half a second after the page stops
asking.
