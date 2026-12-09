# Frames, units and signs

Read this before touching the control code. A wrong sign is the easiest bug to write here, and
on a real quad it means a flip on take-off.

## Axes

| | Convention |
|---|---|
| World frame | North, East, Down: `x` north, `y` east, `z` down, so height is `-z` |
| Body frame | Forward, Right, Down: `x` out of the nose, `y` out of the right side, `z` down |
| + roll | right side down |
| + pitch | nose up |
| + yaw | clockwise, seen from above |
| Gyro | `x`, `y` and `z` are the roll, pitch and yaw rates, positive the same ways |
| Accelerometer | at rest and level it reads (0, 0, -1) g: the ground pushing **up** |
| Attitude | a quaternion, `w` first, that turns a body-frame vector into a world-frame one |

## Sticks

| Stick | Range | + is |
|---|---|---|
| Roll | -1 to +1 | right |
| Pitch | -1 to +1 | forward |
| Yaw | -1 to +1 | right |
| Throttle | 0 to 1 | up |

The pitch stick is the odd one out. Pushed forward it reads +1, but that asks for the nose to go
**down**, which is negative pitch. `stick_demand()` in `sticks.hpp` flips it, and nothing else
does.

## Units

- **Degrees at the edges:** gyro readings and stick rates in degrees a second, angles in degrees.
- **Radians inside the maths:** the quaternions and the attitude estimate.
- **The accelerometer in g,** time steps in seconds, timestamps in microseconds.
- **`float` throughout:** the microcontroller's maths hardware is single precision.
- **A name carries its unit:** `_deg`, `_rad`, `_dps` (degrees a second), `_rps` (radians a
  second), `_g`, `_hz`, `_s`, `_us`.

## Motors

The motors are in Betaflight's order, with its default "props in" directions: the front props
sweep inwards over the frame.

```text
   front
  4     2
    \ /
    / \
  3     1
   rear
```

| Motor | Where | Spins, seen from above | Roll | Pitch | Yaw |
|---|---|---|---|---|---|
| 1 | rear right | clockwise | -1 | -1 | -1 |
| 2 | front right | anticlockwise | -1 | +1 | +1 |
| 3 | rear left | anticlockwise | +1 | -1 | +1 |
| 4 | front left | clockwise | +1 | +1 | -1 |

The last three columns are the mixer's signs: which way each motor's command moves for a
positive correction. Rolling right, for example, speeds up the two left motors. Betaflight's own
table has the pitch column the other way round, because there positive pitch is nose down.

The mixer and the simulator's physics both read this layout from `quad_layout.hpp`, so they
can't disagree about where a motor is or which way it spins.
