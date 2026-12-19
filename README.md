
# 4WD Vision-Guided UGV 

**A four-wheel-drive unmanned ground vehicle designed, built, debugged, and programmed end-to-end by one engineer** — from SolidWorks CAD and 3D-printed PLA mechanics, through ESP32 real-time firmware (watchdog, slew-rate limiting, an encoder PID speed loop), to a working closed-loop visual servoing pipeline: **YOLOv8 person detection → pixel error → proportional control → differential drive and pan-tilt tracking.**





##  Demos

| # | Video | What it demonstrates |
|---|-------|----------------------|
| 1 | **Parallel person following** —  https://github.com/user-attachments/assets/d4f88d22-e417-42fc-a941-3f8f90fe10eb| Full closed loop: YOLOv8 detects the person, the pixel error drives the motors — the robot paces a walking person in real time |
| 2 | **Pan tracking + gain tuning** — https://github.com/user-attachments/assets/45b6370f-ac70-4665-b32f-0e720e8dc21b | The camera locks onto and follows the person; includes the Kp tuning process (overshoot vs smooth convergence) |
| 3 | **Mobility demo** — https://github.com/user-attachments/assets/a4313347-5f5c-408d-aaf9-4f49f45f5820 | Launches, reverses, S-curves, arc turns — slew-limited ESP32 firmware |
| 4 | **Pan-tilt tracking** — https://github.com/user-attachments/assets/eac17518-aa59-43fa-96b2-fa9cf5a2b6d8| Two-axis visual servoing: pan and tilt servos keep the person centred |



<img width="4032" height="3024" alt="WhatsApp Image 2026-07-22 at 13 44 23" src="https://github.com/user-attachments/assets/48c3e351-23de-4cfa-a5ae-a87628cfdf57" />

 <img width="1284" height="790" alt="image" src="https://github.com/user-attachments/assets/c0ee8acc-7a90-4b96-ade4-313e8de3a9b5" />


---

##  What this project demonstrates

| Domain | Evidence |
|---|---|
| **Mechanical design** | Custom chassis in SolidWorks, FDM 3D-printed in PLA, 4WD skid-steer with 130 mm wheels and a 2-axis pan-tilt camera mount |
| **Control engineering** | Visual-servoing P-controller with deadband and friction-floor compensation; incremental servo tracking law; encoder-based **PID wheel-speed loop** (reference implementation; encoder counts and gains to be tuned on the final build); vision gains tuned on hardware with documented methodology |
| **Embedded / real-time software** | ESP32 firmware: serial command protocol, safety watchdog, slew-rate limiting, 1 kHz PWM, interrupt-based encoder counting |
| **Computer vision & AI** | YOLOv8n + OpenCV pipeline; person-class detection, largest-box target selection, normalized error extraction feeding actuation |
| **Power electronics & debugging** | Root-cause analysis of brownout failures; bulk capacitance sizing, supply isolation, star grounding; driver voltage-drop analysis (L298N) and upgrade plan |
| **Engineering method** | Every failure documented with symptom → isolation → root cause → fix ([below](#-the-debugging-chronicle)) |

---

##  System architecture

```mermaid
flowchart LR
    subgraph P["PERCEPTION — laptop (off-board)"]
        CAM["Camera"] --> YOLO["YOLOv8n<br>person detection"]
        YOLO --> ERR["Pixel error<br>e = x_c / W − 0.5"]
        ERR --> CTRL["P-controller<br>deadband + min-PWM floor"]
    end
    CTRL -- "USB serial: S&lt;speed&gt;" --> PARSE
    subgraph C["REAL-TIME CONTROL — ESP32 (on-board)"]
        PARSE["Command parser<br>+ safety watchdog"] --> SLEW["Slew-rate limiter"]
        SLEW --> PWM["PWM 1 kHz / 8-bit"]
        ENC["Wheel encoders"] --> PID["PID wheel-speed loop"]
        PID --> PWM
        PWM --> DRV["2× L298N drivers"]
    end
    DRV --> MOT["4× 12 V geared motors"]
    PARSE --> SRV["2× MG996R pan-tilt servos"]
```

**Power distribution** (rules learned from the brownout debugging — see chronicle):

```mermaid
flowchart TB
    BAT["12 V battery"] -->|direct, thick wires| DRV2["2× L298N motor supply"]
    BAT --> BUCK["300 W buck converter → 5 V"]
    BUCK --> LOGIC["ESP32 + 1000 µF bulk capacitance"]
    BAT -.->|star ground: all grounds meet at one point| LOGIC
```

> Golden rule enforced everywhere: **motor current never flows through logic wiring.**

---

##  Specifications

| Subsystem | Spec |
|---|---|
| Chassis | Custom SolidWorks design, FDM 3D-printed PLA, 4WD skid-steer |
| Drivetrain | 4× 12 V / 190 RPM geared DC motors **with encoders**, 130 mm wheels → 1.29 m/s theoretical top speed |
| Motor drivers | 2× L298N, one per side with bridged channels (BTS7960 upgrade planned) |
| Controller | ESP32 — 1 kHz / 8-bit PWM, encoder PID, serial protocol, watchdog, slew limiting |
| Pan-tilt | 2× MG996R high-torque servos, P-controlled tracking |
| Perception | YOLOv8n + OpenCV, person class, largest-box target selection, ~10–15 FPS |
| Power | 12 V battery → drivers direct; 300 W buck → 5 V logic (+1000 µF); star ground |

---

##  Control engineering

### 1. Longitudinal visual servoing (parallel following)

The camera faces sideways at a person walking a parallel line. The normalized error of the bounding-box center from the frame center,

$$e_x = \frac{x_{center}}{W} - 0.5$$

drives the proportional law $v = K_p \cdot e_x$, hardened with three elements discovered on hardware:

- **Deadband (±0.05)** — a calm stopping zone that prevents hunting around the setpoint
- **Minimum-PWM floor (110/255)** — below ≈43% duty the motors hum but don't turn: static friction + driver losses define a dead zone, so nonzero commands are clipped up to the floor
- **Slew-rate limiting (ESP32)** — bounds current steps into the drivers and battery

*Why P-only works here:* the robot's velocity integrates into position — the plant is an integrator — so P-control alone settles with no steady-state error for a standing person. For a person walking at constant speed $v_p$ the loop settles to a constant lag, $e_{ss} = v_p / K_p$ (in normalised image units), which the ±0.05 deadband partly absorbs. Integral action would remove that lag but adds overshoot risk at the vision loop's ~10–15 FPS rate.

### 2. Pan-axis tracking

The servo is a position actuator, so the **incremental** law $\theta \leftarrow \theta - K_p e_x$ (clamped to 0–180°) makes the angle the integral of the error — smooth convergence without steady-state error. The tuning video shows the documented procedure: raise $K_p$ until the first overshoot/jitter, back off ~30%.

### 3. Encoder PID wheel-speed control

Speed regulation *does* need integral action — load torque (floor friction, battery sag) is a constant disturbance that P-only would leave uncorrected:

$$u = K_p e + K_i \int e\,dt + K_d \frac{de}{dt}, \qquad e = \omega_{target} - \omega_{measured}$$

Implementation ([`firmware/encoder_pid`](firmware/encoder_pid/encoder_pid.ino)): interrupt-based pulse counting, 100 ms sampling, integrator anti-windup clamp, output clamping, CSV telemetry for step-response evidence. This loop is a reference implementation: the pulses-per-revolution value and the gains still have to be tuned and validated on the final build.

### 4. Safety

A **watchdog** on the ESP32 stops all motors if the command stream goes silent — a crashed vision process can never run the robot away.

---

##  The debugging chronicle

Real systems fail. The engineering is in how failures are isolated.

| Problem | How it was isolated | Root cause → fix |
|---|---|---|
| **ESP32 resets the instant motors launch** | Split supplies: ESP32 on USB, motors on battery → resets vanished → fault is in the shared 5 V path | Motor inrush sags the rail below the ESP32's brownout threshold → **1000 µF bulk capacitance + isolated logic supply + firmware slew limiting** |
| **One wheel drives forward but not backward** | Motor tested directly on the battery: both directions fine → fault is upstream | Broken control-pin bridge left one H-bridge input floating → coast on reverse → **re-bridged (soldered)** |
| **Drives straight fine, cannot pivot — loud humming** | Torque analysis of skid-steer geometry | In-place pivots demand 3–5× rolling torque (lateral tire scrub) while the L298N eats ~2.5 V of drive voltage → **interim: arc turns; permanent: BTS7960 MOSFET drivers** |
| **Vision runs perfectly, robot never moves** | Layer-by-layer isolation: manual serial test reproduced the failure independent of vision | Serial port held by another program + pyserial DTR/RTS auto-resetting the MCU → **port discipline + DTR/RTS disabled before open** |
| **Small commands stall instead of creep** | Stepped PWM test located the friction threshold | Static friction + driver losses → **minimum-PWM floor in the controller** |

**Supporting analysis** (details in [`analysis/calculations.md`](analysis/calculations.md) and [`analysis/control_design.md`](analysis/control_design.md)):

- Top speed: $v = \frac{190}{60} \cdot \pi \cdot 0.130 = 1.29$ m/s theoretical → ~0.99 m/s behind the L298N drop
- L298N (Darlington bridge) drops ≈2.5 V → motors see ~9.2 V of a 11.7 V battery; a MOSFET driver such as the BTS7960 (drop well under 1 V) would give roughly +25% voltage, and so about +25% stall torque
- PWM floor: 110/255 duty ≈ 4.0 V mean at the motor — the measured static-friction threshold


## Repository layout

| Folder | Contents |
|---|---|
| [`firmware/serial_follower`](firmware/serial_follower/serial_follower.ino) | ESP32: serial speed commands, watchdog, slew-rate limiting (used with the person follower) |
| [`firmware/pan_tilt`](firmware/pan_tilt/pan_tilt.ino) | ESP32: pan and tilt servo commands |
| [`firmware/demo_drive`](firmware/demo_drive/demo_drive.ino) | ESP32: choreographed mobility demo (launch, reverse, S-curves, arcs) |
| [`firmware/driver_bench_test`](firmware/driver_bench_test/driver_bench_test.ino) | ESP32: wiring test of both drivers, one side at a time |
| [`firmware/encoder_pid`](firmware/encoder_pid/encoder_pid.ino) | ESP32: encoder PID wheel-speed loop (reference implementation) |
| [`vision/parallel_follower.py`](vision/parallel_follower.py) | YOLOv8n person detection → P-control → speed commands; logs every run to CSV |
| [`vision/pan_tilt_tracker.py`](vision/pan_tilt_tracker.py) | YOLOv8n person detection → incremental pan/tilt servo tracking |
| [`analysis/`](analysis/) | Drivetrain, power and brownout calculations; control design notes; plot script for logged runs |
| [`hardware/`](hardware/) | Wiring guide, system architecture and power-tree diagrams |
| [`cad/`](cad/) | SolidWorks parts and assemblies (`UGV_FullDesign` and the slimmer `UGV_FullDesignSlim`) and STL files of the printed parts |

**Run the follower:** flash `firmware/serial_follower`, close the Arduino Serial Monitor, set `PORT` in `vision/parallel_follower.py`, then `pip install ultralytics opencv-python pyserial` and `python vision/parallel_follower.py`.


## License
MIT. See [LICENSE](LICENSE).

## Author

**Ali Nasser Aldine** — Mechatronics engineering student, USJ-ESIB · [GitHub @engAli2004](https://github.com/engAli2004)

*Personal project, 2026. Every part of this robot — mechanics, electronics, firmware, and vision — was designed, built, and debugged by me.*
