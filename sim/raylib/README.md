# The raylib simulator

A plain window for trying the flight controller out: flat ground and a few hoops, seen from the
quad's own camera (FPV) as you fly it with the radio, and the numbers the controller works with on
screen. It's a tool for tuning and checking `flight_core`, not a game. The good-looking simulator
is the Unreal one, in [`../unreal/`](../unreal/).

It runs on any laptop. The physics and the step loop aren't in this folder: they're `sim_core`, in
[`../core/`](../core/), the same code Unreal and the tests run. This folder only reads the radio,
handles the keys and draws.

## Running it

Build as in the [README](../../README.md#building-and-testing), then:

```bash
./build/host-debug/sim/raylib/drone_sim
```

The window opens on the quad's camera, sitting on the take-off pad, disarmed. The camera is tilted
up 25 degrees, as a racing quad's is, so with the quad level you see mostly sky.

## The radio

The sim reads the radio as a joystick. You can't fly without one: with no radio, the link counts as
lost, and the quad won't arm.

- **RadioMaster Boxer over USB:** plug it in and pick **Joystick** when it asks how to connect. Use
  a model whose USB joystick sends roll, pitch, throttle and yaw on axes 0 to 3, ARM (switch SA) on
  axis 4 and MODE (switch SB) on axis 5.
- **The same radio over Bluetooth,** through its ExpressLRS module's BLE Joystick mode, works too.
- **Another radio:** add a line for it to `kBoxerMapping` in
  [`input/joystick.cpp`](input/joystick.cpp), with its GUID, that puts its axes in the Boxer's
  USB order (as the Bluetooth line does). Leave `kLayout` alone: both of the Boxer's lines share
  it. raylib only reads joysticks it has a mapping for.

A laptop's own keyboard, touchpad or touch screen can count as joysticks too, ahead of the radio.
The sim looks at the first 16 the computer lists, which is all there can be, and picks the one
named as the radio. (With a raylib that came with the computer, not the one this project builds,
it is the first 4.)

To fly:

- **Arm:** ARM switch off, then on, with the throttle down. The text says what's stopping it if it
  won't.
- **MODE switch:** down is angle (the sticks set a tilt, and the quad levels itself when you let
  go); the middle and up are acro (the sticks set rotation rates). The same as Betaflight is set
  up on the real quad.
- **Losing the radio link** levels the quad for a second, then stops the motors: `flight_core`'s
  failsafe.

## Keys

| Key | What it does |
|---|---|
| **R** | Start again: the quad back on the pad, disarmed |
| **P** | Pause, and carry on |
| **Esc** | Quit |

## What's on screen

Every part is in a box with a light outline, and every line has a short grey note saying what it
is. Down the left, by type:

- **STATUS:** armed or not, the mode, the radio (usb, ble or none); steps per second (8000 when the
  sim keeps up), frames per second and the time since the last reset; and one message, the most
  urgent first: a hit that would have crashed a real quad (here the quad bounces off and flies on),
  a lost radio link, or why it won't arm.
- **ATTITUDE,** in degrees, one column per axis: **true**, the quad's real angle; **estimate**, what
  the controller works out from its gyro and accelerometer; **asked**, the tilt angle mode is
  levelling to (dashes in acro).
- **ROTATION,** in degrees a second: **aim**, the rate the rate loop wants, and **gyro**, what it
  measures. The closer gyro follows aim, the better the tune.
- **PID:** each term of the rate loop's correction for each axis, added up and sent to the motors;
  about +-1 is all the motors can give. **P** answers the error now, **I** error that lasts, **D**
  damps fast changes, and **F** pushes as the sticks move.
- **MOTORS AND FLIGHT:** the four motor commands, 0 (off) to 1 (full) in Betaflight's order (1 rear
  right, 2 front right, 3 rear left, 4 front left); height, speed and climb.

And at the bottom middle, the sticks, as the FPV simulators show them. The left box is the throttle
(up and down) and yaw (side to side), the right box pitch and roll, as on a mode 2 radio. Each dot
is where the stick is, before the controller's rates curve.

## The level

Six white hoops in a loop, the first 8 m straight ahead of the pad, turning right, on a grey floor
marked out in metre squares by thin lighter lines, which show how fast and how high you're flying.
The hoops are solid: the quad bounces off them, as off the ground. The ground goes on for ever, so
there's no edge: if you fly away, press R. The quad itself isn't drawn, since you're looking out of
it; the physics still knows its size, so it hits things where it should. The hoops are made in
code, in [`scene/test_level.cpp`](scene/test_level.cpp).

## Trying other settings

The controller's gains, rates and limits are `fc::Config`, in
[`flight_core/include/fc/flight_controller.hpp`](../../flight_core/include/fc/flight_controller.hpp)
and the headers it includes. Change a default there, rebuild, and fly. The sim uses the same
settings the firmware will.

## Files

`main.cpp` opens the window, handles the keys and runs each frame: read the radio, run the
simulation's steps, draw the scene, draw the HUD. The rest is in a folder for each of those parts.

| File | What it does |
|---|---|
| `input/joystick.hpp/.cpp` | Finds the radio among the joysticks and reads it: where the sticks are, and what the controller gets |
| `scene/scene.hpp/.cpp` | The quad's camera, the sky, the tiled ground and the hoops |
| `scene/test_level.hpp/.cpp` | Where the hoops are, and their triangles for the physics |
| `scene/frames.hpp` | Our axes (north, east, down) to raylib's (x east, y up, z south) |
| `hud/hud.hpp/.cpp` | Puts the HUD's parts on screen, and the keys at the bottom left |
| `hud/numbers.hpp/.cpp` | The boxes of numbers down the left |
| `hud/sticks.hpp/.cpp` | The two stick boxes at the bottom middle |
| `hud/style.hpp/.cpp`, `hud/axes.hpp` | What the HUD's parts share: text with a shadow, notes, outlined boxes, sizes, colours, the axes' names |
