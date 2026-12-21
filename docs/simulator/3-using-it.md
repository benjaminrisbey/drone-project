# Using it in code

A window drives the simulation through a `SimRunner`; a test can step it itself.

```cpp
#include <sim/sim_runner.hpp>

sim::SimRunner runner;       // the quad on the pad, disarmed
runner.set_surfaces(&world); // the map, if there is one

// Every frame. rc: the sticks, from sim::rc_input_from_axes().
const sim::SimSnapshot snap =
    runner.advance(frame_time_s, rc, {.reset = r_pressed}); // sim::SimCommands
draw(snap);
```

In CMake, link `drone::sim_core`.

## Each frame

`advance()` carries out the keys (`SimCommands`: pause, then reset), runs the
[steps](#the-fixed-step) the frame's time covers, all with the same sticks, and puts a quad that
has left the map back on the pad. It returns a `SimSnapshot` to draw, with `SimEvents`: the
frame's hardest [hard hit](2-what-it-hits.md#hard-hits), if any, and whether the quad
[left the map](2-what-it-hits.md#edges).

- **Pass a key only in the frame it was pressed,** or a held key resets every frame.
- **Windows read only snapshots and the settings,** never the `SimState`, so the steps could
  later run on their own thread.
- **A runner can't be copied or moved:** its link holds on to the controller inside it.

## The fixed step

`StepClock` (`step_clock.hpp`) hands each frame the whole steps (125 µs each, 8,000 a second) its time pays for; the
leftover waits for the next frame. A frame counts for at most 0.25 s, so a slow frame or a
breakpoint can't pile up steps. Paused, frames run no steps.

## The map and the settings

- **`set_surfaces()`:** what the quad can hit besides the flat ground
  ([a map of your own](2-what-it-hits.md#a-map-of-your-own)). The runner only points at them:
  keep them alive.
- **`set_bounds()`:** the map's [edges](2-what-it-hits.md#edges), or none.
- **`set_ground_z()`:** the flat ground in metres *down* from the pad
  ([z points down](../flight-controller/1-conventions.md#axes)), 0 unless set.
- **`set_noise_enabled()`:** the [IMU's noise](1-the-quad.md#the-imu), on by default.
- **`set_config()`:** tunes the controller in flight, as
  [`FlightController::set_config()`](../flight-controller/3-settings.md#changing-them) does.

A reset keeps these and the pause, and powers the controller up afresh: it calibrates its gyro
again, and an ARM switch left on must be
[switched off and on](../flight-controller/4-arming-and-failsafe.md#arming).

## The radio

`rc_input_from_axes()` (`radio.hpp`) turns a joystick's axes, each -1 to +1 and positive as for
the [sticks](../flight-controller/1-conventions.md#sticks), into `fc::RcInput`. Throttle too
runs -1 (down) to +1, coming out 0 to 1. Roll, pitch and yaw go on as they are, as the firmware
passes the real radio's: their feel is [the rates](../flight-controller/3-settings.md#the-rates)
in the flight controller, Betaflight's defaults (70° a second per unit of stick at the centre,
670 at full stick). Change the stick feel there. ARM is on above 0. MODE flies angle mode at -0.6 and
below, so with the switch down, and [acro](../flight-controller/index.md#the-two-modes) in the
middle and up, as Betaflight is set up on the real quad. Above +0.5 it also sets `rth_switch`,
which nothing uses yet. The firmware reads its MODE channel through the same function,
`fc::mode_from_switch()`, so the simulator and the quad can't disagree.

`AxisLayout` says which axis is which. A missing axis reads 0, the centre: half throttle (so the
quad won't arm) and ARM off. A missing MODE reads down instead: angle mode.

**`rc_input_from_axes()` always sets `link_ok` true:** it can't tell whether a radio is there.
With none, the caller must send false, as both windows do: the quad then won't arm, and in
flight goes into [failsafe](../flight-controller/4-arming-and-failsafe.md#failsafe).

**The sticks reach the controller in frames,** as a real radio's do, and the controller
[smooths them and works out its feedforward](../flight-controller/3-settings.md#the-sticks) by
how often they come. `sim::step()` counts a new frame (`fc::RcInput::frame`) 150 times a second
of simulated time: `SimState::radio_hz`, a common rate for the links quads are flown with.
`SimRunner::advance()` counts one each time it is called instead, since a window reads its
joystick once for each picture it draws: 60 a second on a 60 Hz screen, which the controller
smooths more heavily, as it would a slow radio.

## The link to the flight controller

A step reaches the controller only through an `FcLink` (`fc_link.hpp`): the IMU sample and sticks
in, the motor commands and the controller's state out. Today it's an `InProcessLink` to the
controller inside the `SimState`; it's there so the far end could later be our firmware on a
board.

## In tests

The flight tests skip the runner and call `sim::step(s, rc, dt)`, which flies the `SimState`'s own
controller. A step returns its hard hit, if any, and knows nothing of edges or pausing.

```cpp
#include "flight_helpers.hpp"

sim::SimState s; // s = sim::SimState{} starts again, and clears the map and settings too
fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle);
rc.roll = 0.5F;
flight_test::run(s, rc, 1.5F); // 1.5 s on these sticks
```

[`flight_helpers.hpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/tests/flight_helpers.hpp)
has `idle()`, `run()`, `hover_throttle()` and `take_off()`, which arms and leaves the quad
hovering at 20 m. The acro step-response flight, a stick flicked over in 40 ms, is in
[`acro_step.hpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/tests/acro_step.hpp)
because [Unreal's](5-unreal.md#tests) automation test flies it too. How to run the tests is on
[Changing it](7-changing-it.md#tests).

`RateCounter` (`rate_counter.hpp`) turns steps per frame into the steps per second the raylib
window shows.
