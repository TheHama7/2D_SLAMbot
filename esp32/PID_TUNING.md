# Wheel speed PID: how it works and how to tune it

The ESP32 now runs a **closed-loop speed controller per wheel** (`main/MotorPID.h`) at 50 Hz.
The RPi still sends `"<rpmL>,<rpmR>"`, but these are now real **target wheel RPM**, not raw PWM.

```
cmd RPM ──► ramp (accel limit) ──► target ──►(+)── PI + feed-forward ──► deadband comp ──► PWM ──► TB6612 ──► motor
                                              ▲(−)                                                         │
                                              └──── low-pass ◄── RPM = Δticks / 462 / dt × 60 ◄── encoder ◄─┘
```

| Part | Why |
|---|---|
| **Ramp** (`RAMP`, default 300 RPM/s) | Limits acceleration. This is what makes starts and stops smooth instead of jerky. |
| **Feed-forward** `kff·target` | Gives roughly the right PWM straight away, so PI only has to correct the remainder. |
| **PI** | Removes the remaining error from load, battery voltage and floor friction. Both wheels track their targets, so the robot drives straight. |
| **D on measurement** (`kd`, default 0) | Optional. Acting on the measurement avoids a "kick" when the setpoint changes. |
| **Anti-windup** | The integrator freezes while the output is saturated, and is clamped. Prevents overshoot after hitting full PWM. |
| **Deadband compensation** (`DEADBAND_PWM`, 40) | The motors don't turn below a certain PWM, so a non-zero output gets this amount added. |
| **Stop logic** | Target 0 and nearly stopped → PWM 0 and integrator reset. No creeping. |
| **Failsafe** | No command for 500 ms → wheels ramp to 0 (independent of the RPi watchdog). |

Offline simulation (motor model + encoder quantisation), default gains vs the old open-loop firmware:

| Test | Old open-loop | New PID |
|---|---|---|
| Command 100 RPM | settles at ~71 RPM | ~100 RPM, ~8 % overshoot |
| 100 RPM + load added | drops to ~43 RPM | holds ~98 RPM |
| Slow 20 RPM | ~15 RPM | 20 RPM |

These are model numbers. **Tune on the real robot** using the steps below.

## Serial commands (use a serial monitor at 115200, ROS stopped)
| Command | Effect |
|---|---|
| `60,60` | Target 60 RPM on both wheels (PID) |
| `PWM,150,150` | Open-loop PWM (bypasses the PID, for calibration) |
| `PID,1.0,2.5,0,0.85` | Set kp, ki, kd, kff live (no reflash) |
| `RAMP,300` | Acceleration limit in RPM/s |
| `TUNE,1` | Stream `TUNE,tgtL,measL,pwmL,tgtR,measR,pwmR` at 50 Hz (`TUNE,0` = off). The Arduino Serial Plotter can graph it. |

Commands time out after 500 ms. When typing by hand, resend often, or temporarily raise `CMD_TIMEOUT_MS`.

## Tuning procedure (wheels off the ground first, then on the floor)
1. **Deadband:** `TUNE,1`, then send `PWM,20,20`, `PWM,30,30`, … until both wheels just start turning. Set `DEADBAND_PWM` to about that value.
2. **Feed-forward:** send `PWM,255,255` and read the measured RPM (= no-load max). Then
   `kff ≈ (255 − DEADBAND_PWM) / max_RPM`. Set the bridge's `max_rpm` to about 80 % of max_RPM.
3. **PI:** send `PID,0.5,0,0,<kff>`, then step `0,0` → `80,80` → `0,0` while watching TUNE.
   - Raise `kp` until the response is quick without oscillating.
   - Add `ki` (start at 1.0) until the steady-state error disappears. Too high a `ki` gives overshoot and slow oscillation.
4. **Ramp:** lower `RAMP` for smoother motion, raise it for snappier response. Too high lets the wheels slip, and slipping wheels corrupt the SLAM odometry.
5. Put the final values into `PIDGains` defaults in `MotorPID.h` and reflash.

## Talking points for the courses
- Cascaded structure: ramp generator → feed-forward + PI → actuator nonlinearity compensation.
- Speed estimation from quadrature encoder ticks: resolution vs sample time trade-off, low-pass filtering.
- Anti-windup (conditional integration), derivative-on-measurement, deadband, fixed-rate control loop, ISR-safe shared data (spinlock), failsafe timeout.
