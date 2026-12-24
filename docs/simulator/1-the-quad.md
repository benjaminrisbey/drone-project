# The simulated quad

`sim_core` models one quad: a rigid body that four motors push, gravity pulls and the air slows,
read by a simulated IMU as bad as a real one. Axes, signs and motor order are on
[Frames, units and signs](../flight-controller/1-conventions.md).

## The numbers

`QuadParams`, in `quad.hpp`, holds estimates for our 5-inch quad on 6S, from its parts list.
Everything flies these defaults. To correct them, weigh the built quad for `mass_kg`, read the
motors' mean output in a steady hover from a Betaflight log, set `max_thrust_n` to
mass_kg × 9.81 / 4 / hover², then rework the hand-worked numbers in the
[tests](https://github.com/benjaminrisbey/drone-project/tree/main/sim/tests) and on this page.
Inertia, drag and motor lag stay sums on paper: treat them as rough.

## The motors

A command, 0 to 1, sets the rotor speed the ESC aims for, and the rotor gets 63 % of the way there
in 30 ms. Each prop then pushes

```text
thrust = max_thrust_n × speed × (speed − inflow / 60 m/s)
```

never below 0, with `speed` the rotor's and `inflow` the air flowing in along its axis (positive
climbing).

- **In still air, thrust goes with speed squared,** so it lags the rotor: 63 % of the speed is
  only 40 % of the thrust. Hover lands at about 31 % throttle, not 10 %, leaving the stick room
  either side.
- **Climbing costs thrust:** flat out, straight up, the quad tops out at 39.5 m/s.
- **Sinking adds a little thrust,** but no more past 3 m/s, where a real prop starts losing thrust
  in its own downwash.

A rotor also has inertia, `rotor_inertia_kgm2`: bell and prop together, 6 × 10⁻⁶ kg m². Speeding
one up takes a torque, and the body gets the same torque the other way:

```text
yaw torque = −spin × rotor inertia × change in rotor speed, per second
```

- **This is most of the quad's quick yaw.** A yaw demand speeds two rotors up and slows two
  down, and all four reactions turn the body the same way, at once. The props' drag turns it
  the same way too, but only once the rotors have got there. Above about 1 Hz the reaction is
  the larger.
- **A yaw demand of 0.1 turns the body at about 79° a second this way** once the rotors have
  followed, before drag adds anything.

## The body

`step_body()`, in `quad.hpp`, adds up gravity, thrust and two kinds of drag:

- **Thrust** pushes along body `-z` at each motor. Each prop's drag also twists the body against
  its spin, and so does each change in a rotor's speed ([the motors](#the-motors)): the two
  ways the quad yaws.
- **The frame's drag** grows with speed squared, and limits a fast quad.
- **The props' drag,** against sideways motion, grows with speed and the square root of thrust,
  and slows a slow quad: at 2 m/s forwards and hover thrust, it's 25 times the frame's.

Each step (125 µs) updates velocity and turn rate, then position and attitude from the new values
(semi-implicit Euler, steadier than plain Euler).

A position is a `float`, and far from the pad a float is coarse: 100 m out it changes in steps
of 7.6 µm, more than a slow quad moves in one step. So what the position can't take of a step
is kept and added to the next (`move()`, `QuadState::position_carry_m`). Without it a quad
drifting at 2 cm/s there didn't move at all.

## The flat ground

- **Coming down faster than 0.5 m/s,** whatever the thrust, the quad bounces as off a wall
  ([on contact](2-what-it-hits.md#on-contact), [hard hits](2-what-it-hits.md#hard-hits)).
- **Otherwise, with less thrust than weight,** it sits still and level at its heading, the
  accelerometer reading 1 g up. Landing tilted, it's set level: it can't tip over.
- **With more,** the ground only stops it sinking.

## The IMU

`ImuModel`, in `imu_model.hpp`, spoils the true turn rate and specific force (what a perfect
accelerometer reads):

- **A gyro bias** of up to ±1.5° a second on each axis, which the controller's start-up
  [calibration](../flight-controller/index.md#one-step) takes off, then slowly wandering.
- **Noise** that grows with the props' mean speed: a standard deviation of 0.05° a second and
  0.005 g with them stopped, plus up to 5° a second and 0.1 g at full speed. It is drawn afresh
  1,000 times a second and held for the eight steps between: drawn at every step it would be
  spread over eight times the band, and the controller's filters would take most of it out, as
  if a gyro got quieter for being read more often. The tests check that it is as big after the
  rate loop's filter as it was when the simulation stepped at 1 kHz.
- **Rounding and clipping** like our board's IMU: 16-bit, ±2,000° a second and ±16 g.
- **A noise switch:** off, the readings are true, neither rounded nor clipped. Tests use it
  ([settings](3-using-it.md#the-map-and-the-settings)); neither window does.
- **Repeatable random numbers,** our own in `random.hpp` ([why](7-changing-it.md)). Each run and
  reset starts from seed 1: the same bias and, in one build, the same flight for the same inputs.

## What it leaves out

- **Wind and ground effect:** the air is still, even near the ground.
- **Battery sag:** full thrust never fades.
- **Drag on turning:** in the air, only the controller slows a spin.
- **Delays:** a command starts moving its rotor in the same step, 125 µs after the reading. On a real quad the gyro's
  own filter and the ESC add a few milliseconds, and gains with no room for that oscillate.
  The tests add the delay themselves where it matters
  ([the rate loop's gains](../flight-controller/3-settings.md#the-rate-loop)).
- **The rotors' gyroscopic pull:** two turn each way, so it nearly cancels.
- **Vibration tones:** the noise has no peak at the props' speed, and nothing above 500 Hz,
  where a real quad's motors make most of theirs.
- **An accelerometer bias.**
