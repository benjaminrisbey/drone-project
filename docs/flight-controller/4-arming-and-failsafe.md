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
```

## Arming

To arm, switch ARM on while all of these are true:

- the radio link is up;
- the gyro has calibrated, which takes a second of sitting still after power-up (carried, or
  with a hand still on the plug, it waits);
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
| `SwitchOff` | Nothing is wrong: lower the throttle and switch ARM on |
| `ThrottleHigh` | ARM is on but the throttle is up: lower it, then switch ARM off and on |
| `SwitchNotCycled` | ARM was on before everything was ready: switch it off and on |

Once armed, every motor turns at least at the idle, `motor_idle` in the
[settings](3-settings.md#motors), even with the throttle down, as on Betaflight. So an armed quad
is never silent, and no motor ever has to start again from standstill in flight.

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

## Disarming

Switching ARM off stops the motors at once, at any throttle. While disarmed all four motor
commands are 0 and the rate loop is reset, so nothing carries over into the next flight.

## Failsafe

When the radio link is lost while armed:

1. The sticks are ignored. The quad flies in angle mode, level, on the last throttle it had
   while the link was up.
2. If the link comes back within 1 s with ARM still on, the pilot has control again.
3. If not, the motors stop and the quad is disarmed. ARM has to be switched off and on to fly
   again.

Lost [on the ground](#armed-on-the-ground), before the throttle was ever raised, the motors stay
at the idle for that second: a throttle the receiver last reported doesn't count as raising it.

The 1 s is `arming.failsafe_hold_s` in the [settings](3-settings.md#arming).

**While the link is down, the ARM switch isn't trusted,** because the receiver's values are
stale. Switching ARM off during failsafe doesn't disarm; the link coming back with ARM off does.
And a switch seen "on" during an outage doesn't arm: a lost link never arms or disarms anything
by itself, except through failsafe.

## A bad sensor reading

An IMU reading with a NaN or an infinity in it is thrown away, and the motors get 0 for that
step. A sensor that keeps failing keeps them stopped.

- **The quad stays armed.** The motors start again with the next good reading, with no need
  to switch ARM off and on.
- **The rate loop is reset,** so the I terms start again from 0.
- **The radio side still runs:** switching ARM off disarms, and the failsafe timer counts.
- **A bad reading never reaches the calibration,** the gyro filter or the estimate.
- `state().imu_fault` says it happened.
