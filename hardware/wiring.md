# Wiring Guide

## ESP32 → L298N drivers (one driver per side, channels bridged)

Both channels of each L298N are paired to drive the two motors of one
side together: ENA+ENB bridged (one PWM), IN1+IN3 bridged, IN2+IN4
bridged. Solder the bridges — a loose bridge caused the
"forward-but-not-backward" fault in the debugging chronicle.

| ESP32 GPIO | Function | Connects to |
|---|---|---|
| 25 | Left PWM enable | Left L298N ENA + ENB (bridged) |
| 26 | Left direction A | Left L298N IN1 + IN3 (bridged) |
| 27 | Left direction B | Left L298N IN2 + IN4 (bridged) |
| 33 | Right PWM enable | Right L298N ENA + ENB (bridged) |
| 32 | Right direction A | Right L298N IN1 + IN3 (bridged) |
| 13 | Right direction B | Right L298N IN2 + IN4 (bridged) |

PWM configuration: 1 kHz, 8-bit (`ledcAttach(pin, 1000, 8)`).

## Encoders

| ESP32 GPIO | Function |
|---|---|
| 34 (input-only) | Left encoder channel A |
| 35 (input-only) | Right encoder channel A |

ESP32 GPIO is **not 5 V tolerant** — verify the encoder outputs are 3.3 V
(or open-collector with pull-up to 3.3 V) before connecting.

## Pan-tilt servos

| ESP32 GPIO | Function |
|---|---|
| 18 | Pan servo signal (MG996R) |
| 19 | Tilt servo signal (MG996R) |

Servo **power** comes from a dedicated 5–6 V supply (stall ≈ 2.5 A each),
never from the ESP32's rail. Signal grounds must be common.

## Power tree

```
12 V battery ──┬── Left L298N  VS  (direct, thick wires)
               ├── Right L298N VS  (direct, thick wires)
               └── 300 W buck converter ── 5 V logic rail
                                            ├── ESP32 VIN (+1000 µF bulk cap at VIN/GND)
                                            └── (servos: separate tap / own buck)

Ground: star topology — all grounds meet at one point at the battery/buck,
no daisy-chaining logic ground through the motor drivers.
```

Rules distilled from the brownout debugging:

1. Motor current never flows through logic wiring.
2. Bulk capacitance (1000 µF) sits physically at the ESP32 supply input.
3. One program owns the serial port; one supply path owns each load class.

## Diagrams

- `architecture.png` — full system block diagram
- `power_tree.png` — power distribution diagram
