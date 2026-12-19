# Control Design Notes

## 1. Longitudinal visual servoing (parallel follower)

### Plant and error definition

The camera faces sideways at a person walking a line parallel to the
robot's track. The perception layer produces the normalized horizontal
position of the person's bounding-box center, and the control error is its
offset from the frame center:

```
e_x = x_center / W − 0.5        ∈ [−0.5, +0.5]
```

Driving forward/backward moves the camera along the person, which moves
the person across the frame — so the robot's own velocity closes the loop
on `e_x`.

### Control law

```
if |e_x| ≤ deadband:   v = 0
else:                  v = clip(Kp · e_x, −MAX, +MAX)
                       if 0 < |v| < MIN:  v = sign(v) · MIN
```

Implemented values (tuned on hardware):

| Parameter | Value | Rationale |
|---|---|---|
| Kp | 600 | 400 oscillated too little authority at small errors; 800 lagged into overshoot |
| deadband | 0.05 | calm stopping zone; raise to 0.08 if hunting |
| MAX | 170 PWM | thermal/electrical headroom on L298N |
| MIN | 110 PWM | static-friction floor (see calculations §3) |

### Why P-only suffices here

The controlled variable is a **position** error while the actuator commands
**velocity** — the plant itself integrates the control action. A pure
integrator plant under P-control gives a first-order closed loop with no
steady-state error for a stationary target; adding I would mostly add
overshoot at the low sample rate of the vision loop (~10–15 FPS).

### Robustness elements

- **Watchdog (ESP32):** motors stop if no command arrives within the
  timeout — a crashed vision process can never run the robot away.
- **Slew-rate limiting (ESP32):** bounds di/dt into the drivers; part of
  the brownout fix (calculations §6).
- **Largest-box target selection:** the closest person wins when several
  are detected.

## 2. Pan-axis servo tracking

The pan servo is a **position** actuator, so the incremental law

```
θ ← clip(θ − Kp_pan · e_x, 0°, 180°)
```

makes the servo angle the integral of the error — again an integrating
loop under P-control, converging smoothly without steady-state error.

Tuning procedure (documented in the V2 video):

1. Start with small Kp: slow, laggy tracking (stable but sluggish).
2. Increase until the first overshoot/jitter appears.
3. Back off ~30 % → smooth lock-on.

## 3. Encoder PID wheel-speed loop

Unlike the vision loops, wheel speed regulation needs **I** action: load
torque (friction, battery sag) enters as a constant disturbance, and
P-only would leave a proportional steady-state speed error.

```
u = Kp·e + Ki·∫e dt + Kd·de/dt,   e = rpm_target − rpm_measured
```

Implementation details that matter on hardware
(see `firmware/encoder_pid/`):

- 100 ms sampling window (pulse counting via interrupts)
- integrator anti-windup clamp
- output clamp to the PWM range before applying
- CSV telemetry each sample → step-response plots for tuning evidence

Tuning order: Kp until fast but slightly oscillatory → Ki to remove
steady-state error → Kd only if overshoot must be damped further.

## 4. Producing the evidence plots

1. Run the follower (`vision/parallel_follower.py`) — it logs
   `run_log.csv` (t, error, speed) automatically.
2. `python analysis/plot_control_response.py run_log.csv`
3. Commit the resulting PNG here in `analysis/` and embed it in the README.

The plot to look for: error converging into the deadband after each
disturbance (person moves), with the speed command mirroring it — that
single figure documents the entire closed loop.
