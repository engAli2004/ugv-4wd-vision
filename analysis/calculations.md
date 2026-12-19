# Drivetrain & Power Calculations

All numbers correspond to the hardware in [`hardware/wiring.md`](../hardware/wiring.md):
4× 12 V / 190 RPM geared DC motors, 130 mm wheels, 2× L298N, ~12 V battery.

## 1. Theoretical top speed

Wheel circumference:

```
C = π · D = π · 0.130 m = 0.408 m
```

At the no-load rated speed of 190 RPM:

```
v_max = (190 / 60) · 0.408 = 1.29 m/s  (≈ 4.7 km/h)
```

## 2. Effective motor voltage through the L298N

The L298N is a BJT (Darlington) H-bridge: it drops ≈ 1.8–2.6 V across its
output transistors under load. With the battery resting at ~11.7 V:

```
V_motor ≈ 11.7 − 2.5 ≈ 9.2 V
```

DC motor speed scales approximately linearly with voltage:

```
n ≈ 190 · (9.2 / 12) ≈ 146 RPM  →  v ≈ 0.99 m/s realistic top speed
```

Available torque headroom shrinks correspondingly, which is the root cause
of the pivot failure analyzed in §4. The planned BTS7960 upgrade (MOSFET
bridge, < 0.2 V drop at these currents) recovers essentially the full
battery voltage — roughly **+25 % motor voltage, and so about +25 % stall torque** (11.5 V vs 9.2 V).

## 3. PWM dead zone (why the MIN_SPEED floor exists)

With 8-bit PWM, a command of 110/255 = 43 % duty gives a mean motor voltage
of about:

```
V_mean ≈ 0.43 · 9.2 ≈ 4.0 V
```

Below this, static friction of four gearboxes plus tire scrub exceeds the
generated torque: the motors hum but do not turn (measured with a stepped
PWM test). The controller therefore clips any nonzero command to
`|PWM| ≥ 110` — motion demands either enough torque or none at all.

## 4. Skid-steer pivot torque demand

A skid-steer robot has no steering geometry: to pivot in place, the tires
must **scrub sideways** across the floor. Approximating the robot as four
wheels at the corners of a wheelbase L and track W, each carrying m·g/4,
the torque each wheel must generate to sustain a pivot is roughly:

```
T_wheel ≈ μ_scrub · (m·g/4) · r_wheel · k_geom
```

where `μ_scrub` is the lateral (scrub) friction coefficient — typically
several times the rolling-resistance coefficient — and `k_geom ≈ √(1 + (L/W)²)`
accounts for the wheel's lever arm about the turn center. In practice this
puts the pivot torque demand at **3–5× the straight-driving demand**.

Observed on hardware, consistent with the model:

- straight driving at PWM 170: smooth
- pivot at PWM 170 and even 230: stall + loud humming (motors voltage-starved
  behind the L298N drop of §2), followed by rail sag

Interim mitigation: arc turns (outer side fast, inner side slow) instead of
in-place pivots. Permanent fix: BTS7960 drivers (§2).

## 5. Power budget (5 V logic rail)

| Load | Current |
|---|---|
| ESP32 (Wi-Fi bursts) | ~0.5 A peak |
| MG996R servo (each) | ~0.8 A running, **~2.5 A stall** |
| Logic (drivers, sensors) | < 0.1 A |

The 300 W buck converter (≈ 35 A capability at 5 V) is not the constraint —
**distribution is**: servo stall transients must not share thin wiring with
the ESP32's supply. Rule applied throughout the build: control logic and
high-transient loads never share a supply path.

## 6. Brownout analysis (the capacitor fix)

Symptom: ESP32 resets the instant motors launch.
Isolation: powering the ESP32 from USB while motors ran from the battery
removed the resets → fault isolated to the shared 5 V path.
Cause: motor inrush (stall current for the first tens of ms) sags the rail
below the ESP32's ~2.8 V brownout threshold through wiring resistance.
Fix (two layers):

1. **1000 µF bulk capacitance** at the ESP32 supply input — rides through
   millisecond-scale sags.
2. **Supply isolation + slew-rate limiting** in firmware — bounds di/dt so
   the inrush never happens as a step in the first place.
