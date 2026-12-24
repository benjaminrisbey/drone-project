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
| `SensorFault` | The IMU's last reading was bad ([below](#a-bad-sensor-reading)) |
| `NotCalibrated` | The gyro is still calibrating: keep the quad still |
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

- **It looks** when the rate loop's push on any axis (P + I + D, before its limit) has been
  past 0.6 for 75 ms without a break, with the quad turning faster than 15°/s in roll or pitch
  or 50°/s in yaw. Held still on the bench, propellers off, the push can grow as large as it
  likes, but the quad doesn't turn, so it doesn't count.
- **What the quad has done about the push decides it** ([why](#a-hard-stick-move-isnt-a-runaway)).
  The axes that count are those pushed past 0.6 for at least half of the 75 ms, and what counts
  is how far each one's rate moved while it was pushed:
    - every one by 10°/s or more the way it was pushed (`runaway.answer_dps`): the quad is
      answering, and is let off. The clock starts again, and a push that goes on has to go on
      being answered;
    - any one by 25°/s or more the other way (`runaway.against_dps`): a runaway, and it
      disarms;
    - otherwise it has hardly moved: it gets one more 75 ms, once, and then disarms unless it
      has answered.

    After a disarm, `arm_block` is `RunawayTakeoff` until ARM is switched off.
- **It stands down** once the quad has flown steadily for half a second in all: the throttle
  at 40 % or more, or at 20 % with a stick at least 15 % from the centre, and the push under
  0.1 on every axis. A quarter of a second is enough at 75 % throttle. Then it stays down until
  the controller starts again (on the quad, at power-up), and nothing sets it off after that.

Hovering at under 40 % throttle with the sticks centred doesn't count as flying steadily, as on
Betaflight: move the sticks a little after take-off. Until then it is still on watch.

The 0.6 is Betaflight's, set for its gains, which are our
[default gains](3-settings.md#the-rate-loop) too. A push that big needs the quad about 140°/s
away from the rate asked of it in roll or pitch with the I term at its limit, and about 400°/s
on P alone. A quad racing off gets past either in a moment.

### A hard stick move isn't a runaway

Betaflight disarms when the 75 ms are up, whatever the quad is doing. Going by which way it
turns is ours. A sound quad answering a hard stick move pushes as hard as a runaway does. Roll
and pitch get there in less than 75 ms. Yaw, the slow axis, doesn't: in the simulator, under
Betaflight's rule alone, a full yaw flick from a gentle hover (one that hadn't yet stood the
check down) switched the motors off in the air, half a second in.

What tells the two apart is which way the quad goes:

- **A sound quad's rate moves the way it is pushed.** That is what the push is for.
- **A runaway's moves the other way,** which is why it runs away, or the push lands on another
  axis, as with the IMU a quarter turn round in the frame. Then the axis being pushed isn't the
  one that answers, and nothing is let off.
- **A quad that has hardly moved could be either.** After a full reversal the motors take a few
  hundredths of a second to come round, and at their limit they have nothing left for one axis
  while they serve another. So it gets the 75 ms once more, to show which it is.

In the simulator on 23 December 2026, with the check on watch the whole time
(`sim/tests/test_runaway_in_flight.cpp` flies a part of this in every build):

- **A sound quad stays armed.** Full yaw flicks and reversals, in acro and angle mode, at 12 %
  to 90 % throttle: none of 28 flights was disarmed, where Betaflight's rule disarms 22 of
  them. Every stick thrown about at random for 8 s: none of 80, where Betaflight's rule disarms
  all 80.
- **So does one that answers more slowly than ours.** The real quad's yaw hasn't been measured,
  so the same flights were made with the commands reaching the motors 3 and 5 ms late, with
  two and three times the inertia about yaw, with half the yaw torque, and with the quad half
  as heavy again: 1 of the 480 random flights was disarmed, and none of the flicks. With motors
  half as quick it was 2 of 80. Only with motors that slow on a quad that heavy, 5 ms late, was
  it often: 22 of 80.
- **A quad put together wrong is still caught.** Every pair of motors swapped, the motors one
  place round, every motor turning the wrong way, and the IMU turned 90°, 180° or 270° or read
  backwards on an axis: 832 take-offs on our quad and on each of the slower ones, and every one
  that Betaflight's rule disarms is still disarmed, which on our quad is all of them. With the
  sticks left alone it is on the same step as under Betaflight's rule, on all but the heavier
  quad, where it can be one 75 ms later. With the pilot fighting it, it can be 75 ms later on
  our quad and up to 0.4 s later on the slowest. On average it is 1 to 6 ms later.

`runaway.answer_dps` 0 lets nothing off and gives no more time, which is Betaflight's rule. On
the bench, propellers off, the check still trips on a quad turned by hand with a stick held
over: at once if it is turned the other way from the stick, and a moment later than it used to
if it is turned steadily, since a steady turn is "hardly moved" and gets its 75 ms more. None
of this has been flown on the real quad yet.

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
- **It won't arm** while the last reading was bad (`SensorFault`). That is the reason shown
  even before the gyro is calibrated: the calibration counts only good readings, so with a
  sensor that gives none it never ends, and "calibrating" would ask the pilot to keep still
  a quad that needs its sensor seen to.
- **A bad reading never reaches the calibration,** the gyro filter or the estimate.
- `state().imu_fault` says it happened.
