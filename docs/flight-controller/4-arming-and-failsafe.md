# Arming and failsafe

The motors only spin on purpose, and they stop when the radio link is lost.

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> Armed: ARM switched on, all else ready
    Armed --> Disarmed: ARM off
    Armed --> Failsafe: radio link lost
    Failsafe --> Armed: link back within 1 s, ARM still on
    Failsafe --> Disarmed: 1 s passes, or link back with ARM off
    Armed --> Disarmed: runaway takeoff
```

## Arming

To arm, switch ARM on while all of these are true:

- the radio link is up;
- the gyro has calibrated, which takes a second of sitting still after power-up (carried, or
  with a hand still on the plug, it waits);
- the IMU's last reading was good;
- the quad is within 25° of level, so it never arms on its side or upside down;
- the throttle is below 5 %.

The switch has to be turned on *while* they're true. An ARM switch that was already on at
power-up, or was turned on while something blocked it, doesn't count: switch it off and on
again. That way the quad never arms by itself later, when the throttle comes down or the
calibration finishes.

While disarmed, `state().arm_block` says what's in the way:

| `arm_block` | What it means |
|---|---|
| `NoLink` | The radio link is down |
| `NotCalibrated` | The gyro is still calibrating: keep the quad still |
| `SensorFault` | The IMU's last reading was bad ([below](#a-bad-sensor-reading)) |
| `Tilted` | More than `arming.max_tilt_deg` from level: set it down level, then switch ARM off and on |
| `SwitchOff` | Nothing is wrong: lower the throttle and switch ARM on |
| `ThrottleHigh` | ARM is on but the throttle is up: lower it, then switch ARM off and on |
| `SwitchNotCycled` | ARM was on before everything was ready: switch it off and on |
| `RunawayTakeoff` | [Runaway takeoff prevention](#runaway-takeoff-prevention) disarmed it: switch ARM off |

Once armed, every motor turns at least at the idle, `motor_idle` in the
[settings](3-settings.md#motors), even with the throttle down, as on Betaflight. So an armed quad
is never silent, and no motor ever has to start again from standstill in flight. Even with the
idle set to 0, an armed motor is never told 0, which an ESC takes as "stop": it gets the least
above it, DShot's lowest throttle, as on Betaflight.

**On the ground, angle mode levels gently.** Armed on a slope, angle mode at full force would
level the quad against the ground: 10° of slope runs one side's motors at 66 % with the throttle
down. So until the throttle first reaches `angle.takeoff_throttle`, 25 %, angle mode levels with
only a share of its force, in proportion to the throttle: none with it down, half at 12.5 %.
From then until it disarms, it levels in full, at any throttle. The rate loop works from 5 %
([below](#armed-on-the-ground)), so a quad that lifts off sooner still flies, and still levels,
more gently. Acro is unchanged.

## Armed, on the ground

Until the throttle is first raised to 5 %, the idle is all the motors get: the same command on
all four, whatever the gyro reads and whatever the other sticks say. `state().throttle_raised`
says which side of that the quad is on.

- **Why:** a quad standing on the ground can't answer a correction, so correcting there only
  winds the motors up. With no propellers it is worse: the yaw loop is answered by the rotors'
  own inertia alone, which once
  [ran the motors away](../firmware/5-lucid-h7.md#armed-with-no-propellers) on the bench.
- **From the first time the throttle reaches 5 %, the loops correct,** and go on correcting
  with the throttle back down, to nothing, until the quad is disarmed
  ([air mode](index.md#worth-knowing)). So after landing, disarm.
- **The 5 % is `arming.throttle_low`,** the same line the throttle must be under to arm.
- **Disarming starts it again:** the next time it is armed, the motors idle until the throttle
  is raised.
- **Nothing the throttle did before arming carries in.** The sticks are
  [smoothed](3-settings.md#the-sticks), and a throttle cut a moment before ARM is switched on
  is still on its way down in the smoothing. So the smoothing starts again at arming, from
  where the sticks are then: a throttle that was up a moment ago can't spin the motors up, or
  count as a take-off.

## Disarming

Switching ARM off stops the motors at once, at any throttle. While disarmed all four motor
commands are 0 and the rate loop is reset, so nothing carries over into the next flight.

## Runaway takeoff prevention

A quad with a motor in the wrong place or turning the wrong way, or with its IMU turned in the
frame, doesn't lift off when the throttle comes up: it tips and races off, and every correction
makes it worse. Betaflight disarms it then, and so does ours, with Betaflight's numbers
(`runaway.hpp`, `runaway` in `fc::Config`):

- **It disarms** when the rate loop's push on any axis (P + I + D, before its limit) has been
  past 0.6 for 75 ms without a break, with the quad turning faster than 15°/s in roll or pitch
  or 50°/s in yaw. Held still on the bench, propellers off, the push can grow as large as it
  likes, but the quad doesn't turn, so it doesn't count. After it, `arm_block` is
  `RunawayTakeoff` until ARM is switched off.
- **It stands down** once the quad has flown steadily for half a second in all: the throttle
  at 40 % or more, or at 20 % with a stick at least 15 % from the centre, and the push under
  0.1 on every axis. A quarter of a second is enough at 75 % throttle. Then it stays down until
  the controller starts again (on the quad, at power-up), so hard flying never sets it off.

Hovering at under 40 % throttle with the sticks centred doesn't count as flying steadily, as on
Betaflight: move the sticks a little after take-off.

The 0.6 is Betaflight's, set for its gains. At our [default gains](3-settings.md#the-rate-loop)
a push that big needs the quad turning at about 375°/s in roll or pitch, with the I term at its
limit; on Betaflight's tune, about 140°/s. A quad racing off gets past either in a moment, but
it trips sooner on Betaflight's.

## Failsafe

When the radio link is lost while armed:

1. The sticks are ignored. The quad flies in angle mode, level, with the throttle down: the
   motors at the idle, as in Betaflight's first stage of failsafe. It doesn't fly on at the
   throttle it had, which could be full, so a link lost while climbing hard doesn't carry it
   on up.
2. If the link comes back within 1 s with ARM still on, the pilot has control again.
3. If not, the motors stop and the quad is disarmed. ARM has to be switched off and on to fly
   again.

Lost [on the ground](#armed-on-the-ground), before the throttle was ever raised, the loops stay
off too: the motors just idle for that second.

**How hard it levels goes by the highest throttle since arming.** Angle mode's levelling
[starts gently](#arming), by the throttle, until the throttle first reaches
`angle.takeoff_throttle`, 25 %. Failsafe's own throttle is down, so by that it would never
level a quad whose whole flight stayed under 25 %. It goes by the highest throttle the flight
has had instead: in full once that reached 25 %, and in proportion below it, so 80 % of the
force for a quad that hovers at 20 %. A quad still on the ground gets no more than it had
under the pilot's hand. Keep `angle.takeoff_throttle` below the throttle your quad hovers at,
and a quad in the air always levels in full.

The 1 s is `arming.failsafe_hold_s` in the [settings](3-settings.md#arming). On the
firmware the link counts as lost after 250 ms without the radio, which is about when Betaflight
stops holding the radio's last values too.

**While the link is down, the ARM switch isn't trusted,** because the receiver's values are
stale. Switching ARM off during failsafe doesn't disarm; the link coming back with ARM off does.
And a switch seen "on" during an outage doesn't arm: a lost link never arms or disarms anything
by itself, except through failsafe.

## A bad sensor reading

An IMU reading with a NaN or an infinity in it is thrown away. For up to 20 ms
(`sensor_hold_s`) the controller flies on the last good reading instead, as Betaflight flies on
its last, so a glitch doesn't jolt the quad. A fault that lasts longer stops the motors, and a
sensor that keeps failing keeps them stopped.

- **The quad stays armed.** The motors start again with the next good reading, with no need
  to switch ARM off and on.
- **Once the motors have stopped, the rate loop is reset,** so the I terms start again from 0.
- **The radio side still runs:** switching ARM off disarms, and the failsafe timer counts.
- **It won't arm** while the last reading was bad (`SensorFault`).
- **A bad reading never reaches the calibration,** the gyro filter or the estimate.
- `state().imu_fault` says it happened.
