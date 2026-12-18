# Self-Balancing Robot — Mechanical Design, Inverted Pendulum Dynamics and PID Control

**Organization:** Club RoboGenius — ENSA Fès (Université Sidi Mohamed Ben Abdellah)  
**Project Developer:** Marwane Haddane  
**Club Website:** [robogenius.dev](https://robogenius.dev)  
**Developer GitHub:** [github.com/Marwane-Haddane](https://github.com/Marwane-Haddane)  
**RoboGenius GitHub:** [github.com/Robo-Genius](https://github.com/Robo-Genius)  
**Project Repository:** https://github.com/Marwane-Haddane/self-balancing-robot

<p align="center"><img src="media/photos/prototype-front.jpg" width="420" alt="Actual self-balancing robot prototype"></p>

<p align="center"><img src="https://img.shields.io/badge/Arduino-Uno-00979D?logo=arduino" alt="Arduino Uno"> <img src="https://img.shields.io/badge/Control-PID-087F99" alt="PID control"> <img src="https://img.shields.io/badge/CAD-SolidWorks-334155" alt="SolidWorks"></p>

[Hardware](#5-hardware-components-and-bill-of-materials-bom) · [Firmware](#10-software-architecture-two-distinct-firmware-branches) · [Demonstrations](#13-prototype-photographs-and-videos) · [References](docs/references.md)

[Clean technical report](docs/report/RoboGenius_SBR_Clean_Report.pdf) · [Clean presentation](docs/presentation/RoboGenius_SBR_Clean_Presentation.pptx) · [Licensing status](LICENSING.md)

> **Note on Visuals:** The project cover and refined diagrams represent the **proposed refined prototype** (tidy cable management and rigidly mounted MPU6050) built on the exact geometry of the physical prototype. Real prototype photographs are clearly labeled in Section 13.

---

## 1. Project Overview and Objectives

A two-wheeled self-balancing robot is a classic mechatronic platform because it is **inherently unstable**: its center of mass sits above the single wheel axis, so any perturbation causes it to tip over under gravity. Maintaining upright posture requires continuous real-time sensing, computation, and bidirectional wheel actuation.

This RoboGenius project documents the mechanical design, electronics integration, embedded software, and PID control architecture of a real two-wheeled self-balancing robot developed at ENSA Fès. It is structured as a reproducible educational resource for robotics workshops, engineering students, technical demonstrations, and future club iterations.

## 2. Inspiration and References

The baseline control and Arduino architecture was inspired by an YouTube tutorial ([youtu.be/pbJbpHjC3v0](https://youtu.be/pbJbpHjC3v0)) and supported by a dedicated engineering study notebook ([Google Notebook](https://notebook.google.com/notebook/4dae3726-014d-4fbd-a153-0f7a7171face?pli=1)). The mechanical frame was custom-modeled in SolidWorks and 3D-printed specifically for this prototype.

## 3. Mechanical Design and SolidWorks Models

The robot uses a custom black 3D-printed rectangular three-tier chassis designed in SolidWorks (`mechanical-cad/solidworks/chassis.SLDPRT` and exported mesh `mechanical-cad/stl/chassis.stl`). Inspecting the STL mesh confirms 464 triangles with an overall bounding box of **120.0 mm (width) × 60.0 mm (depth) × 170.0 mm (height)**.

- **Upper Level:** Houses the Arduino Uno microcontroller and the MPU6050 IMU (intended to be rigidly bolted flat to the chassis in the refined build).
- **Middle Level:** Houses the L298N dual H-bridge motor driver.
- **Lower Level:** Houses the 2-cell lithium-ion battery holder directly above the drive axis.
- **Drive Base:** Integrated side cutouts mount two yellow geared BO DC motors and two black rubber wheels with yellow hubs.

![Mechanical Architecture & Component Integration](docs/images/mechanical-architecture.png)

*Placeholder:* `[Insert dimensioned SolidWorks orthogonal drawings and print settings (infill %, layer height, filament type) once finalized.]`

## 4. Inverted Pendulum Dynamics

Mechanically, the robot behaves as a wheeled inverted pendulum. When the chassis tilts by a pitch angle $\theta$ from the vertical reference axis, gravity acting at the center of mass (CoM, located at distance $d$ from the wheel axle) generates a destabilizing gravitational torque:

$$\tau_g = m g d \sin(\theta)$$

where $m$ is total robot mass and $g \approx 9.81\ \text{m/s}^2$. To recover from a forward tilt, the controller must accelerate the wheels **forward**—in the same direction as the fall—driving the wheel base underneath the falling center of mass and generating an inertial restoring torque.

![The Physics Behind Self-Balancing](docs/images/inverted-pendulum.png)

### Scientific Accuracy Clarifications
- **Center of Mass Height:** Lowering the center of mass does **not** universally slow the falling dynamics of an inverted pendulum. Angular acceleration scales with $\frac{m g d}{J}\sin(\theta)$, where $J$ is the rotational moment of inertia about the axle. Raising mass increases both $d$ and $J$ (with $J$ growing quadratically with distance), which can actually slow the natural falling rate—just as balancing a tall broomstick is easier than balancing a short pencil.
- **No Passive Stability:** The system has zero passive stability and cannot guarantee recovery from arbitrary disturbances once tilt exceeds motor torque, battery current, or wheel traction limits.

## 5. Hardware Components and Bill of Materials (BOM)

| Item | Component | Qty | Role / Notes | Verification Status |
| :--- | :--- | :---: | :--- | :--- |
| 1 | Arduino Uno (ATmega328P) | 1 | Main microcontroller running I2C, interrupt handling, and PID loop | Verified (prototype photo) |
| 2 | MPU6050 6-Axis IMU Breakout | 1 | 3-axis accelerometer + 3-axis gyroscope with on-chip DMP | Verified (prototype photo) |
| 3 | L298N Dual H-Bridge Module | 1 | Bidirectional PWM motor driver for primary DMP build | Verified (prototype photo) |
| 4 | Yellow Geared BO DC Motors | 2 | Drive actuators | Gear ratio & stall torque `[TBD]` |
| 5 | Rubber Wheels with Yellow Hubs | 2 | Ground traction | Close-up photo & diameter `[TBD]` |
| 6 | 3.7V Lithium-Ion Cells | 2 | Power source (printed sleeve: "6800 mWh 3.7V DIAMANT") | Actual capacity & discharge rate `[Unverified]` |
| 7 | 2-Cell Battery Holder | 1 | Series cell mount on lower chassis tier | Verified (prototype photo) |
| 8 | Custom 3D-Printed Chassis | 1 | SolidWorks `mechanical-cad/solidworks/chassis.SLDPRT` / `mechanical-cad/stl/chassis.stl` (120 × 60 × 170 mm) | Verified (STL mesh & photos) |
| 9 | L293D Motor Shield V1 | 1 | Used **only** in the alternative complementary-filter build (`SBR.ino`) | Verified in `SBR.ino` |

## 6. Electrical Architecture

### Verified Signal Pin Mapping (`Self_Balancing_Robot.ino`)

| Peripheral | Pin / Signal | Arduino Uno Pin | Notes |
| :--- | :--- | :---: | :--- |
| L298N Motor A | `ENA` (PWM) / `IN1` / `IN2` | `D11` / `D5` / `D4` | Left/Channel-A speed and direction |
| L298N Motor B | `ENB` (PWM) / `IN3` / `IN4` | `D10` / `D7` / `D6` | Right/Channel-B speed and direction |
| MPU6050 I2C | `SDA` / `SCL` | `A4` / `A5` | 250 kHz nominal I2C (`TWBR = 24` at 16 MHz) |
| MPU6050 Interrupt | `INT` | `D2` (`INT0`) | Hardware interrupt on `RISING` edge |

### Pending Power & Schematic Verification
- **Wiring Diagram Placeholder:** `[Insert verified KiCad or Fritzing schematic after inspecting physical power routing.]`
- **Unconfirmed Electrical Parameters:** Loaded battery pack voltage, L298N onboard 5V regulator jumper state, Arduino `Vin` vs. `5V` supply path, power switch/fuse placement, and MPU6050 breakout supply voltage (3.3V vs. 5V).
- **EMI Clarification:** Vertical separation across chassis tiers helps organize wiring, but physical separation alone does **not** eliminate electromagnetic interference (EMI) from brushed DC motors; twisted motor leads, common-ground discipline, and decoupling capacitors remain necessary.

## 7. MPU6050 and DMP Sensor Fusion

The MPU6050 combines a 3-axis MEMS accelerometer (measuring specific force and providing a gravity reference under suitable motion conditions) with a 3-axis MEMS gyroscope (measuring instantaneous angular velocity). In the primary firmware (`Self_Balancing_Robot.ino`), the chip's internal **Digital Motion Processor (DMP)** fuses both signals into orientation quaternions and buffers packets in a 1024-byte FIFO.

![From Motion Sensing to Motor Control](docs/images/sensor-fusion.png)

When a packet is ready, the MPU6050 asserts its `INT` pin (`D2`), prompting the Arduino Uno to read the FIFO over nominal 250 kHz I2C and extract Yaw, Pitch, and Roll (`ypr[1]`).

- **Realistic Limits:** Offloading quaternion fusion to the DMP reduces CPU burden on the 8-bit ATmega328P, but it does **not** guarantee zero drift, perfect accuracy, or strictly deterministic timing. Vibration, temperature drift, and uncalibrated zero offsets still affect pitch estimates.

## 8. PID Control Theory

The controller computes an instantaneous pitch error $e(t) = r(t) - \theta(t)$ and sums three corrective actions:

$$u(t) = K_p e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}$$

![Closed-Loop PID Control System](docs/images/pid-control-loop.png)

- **Proportional ($K_p$):** Generates immediate corrective torque proportional to current tilt error.
- **Integral ($K_i$):** Accumulates persistent small errors (such as mass asymmetry or floor incline) to remove steady-state lean, though excessive $K_i$ induces overshoot and integral windup.
- **Derivative ($K_d$):** Reacts to the rate of angle change to damp rapid swings and reduce oscillation.

![Understanding PID Through Robotics](docs/images/pid-explained.png)

*Note: All conceptual response curves in `pid-explained.png` are **illustrative — not experimental data**.*

```mermaid
flowchart LR
 R[Setpoint 180 degrees] --> E[Error calculation]
 E --> P[PID controller]
 P --> M[L298N and motors]
 M --> B[Robot pitch]
 B --> S[MPU6050 DMP]
 S -->|Negative feedback| E
```

## 9. Actual Firmware Configuration (DMP Build)

| Parameter | Value in `Self_Balancing_Robot.ino` | Value in Project Notes / Docs | Engineering Meaning |
| :--- | :---: | :---: | :--- |
| Proportional Gain (`Kp`) | `60` | `60` | Prototype-specific reactivity (not universally optimal) |
| Integral Gain (`Ki`) | `270` | `270` | Strong steady-state offset correction |
| Derivative Gain (`Kd`) | `2.2` | `2.2` | Damping term to curb overshoot |
| Software Balance Setpoint | `180.0` (`originalSetpoint`) | `180.0°` | Shifted coordinate: `input = ypr[1] * 180/M_PI + 180` |
| PID Sample Time | `10 ms` (`pid.SetSampleTime(10)`) | `10 ms` (nominal `100 Hz`) | Target interval; I2C/FIFO overhead prevents strict 100 Hz |
| Output Limits | `-255` to `+255` | `-255` to `+255` | Signed motor command saturation |
| `MIN_ABS_SPEED` | `30` | `30` | Minimum PWM floor to overcome motor deadband |
| Motor Speed Factors (L / R) | `0.8` / `0.8` | `0.8` / `0.8` | Left/right scaling in `LMotorController` |
| MPU6050 Offsets | `0, 0, 0, 0` | Pending calibration | Gyro X/Y/Z and Accel Z offsets currently zeroed in source |

> **Coordinate Note:** The `180°` balance setpoint is a **software-shifted coordinate** (`pitch_deg + 180`), not a physical 181° inclination from vertical.

## 10. Software Architecture (Two Distinct Firmware Branches)

The project archive contains **two separate Arduino sketches** targeting different motor drivers and sensor-fusion strategies. Keep them strictly separate when reproducing the build:

1. **Primary DMP Firmware (`Self_Balancing_Robot.ino` — L298N):**
   - Uses `PID_v1.h`, `LMotorController.h`, `I2Cdev.h`, and `MPU6050_6Axis_MotionApps20.h`.
   - Runs `pid.Compute()` and `motorController.move(output, MIN_ABS_SPEED)` inside the `while (!mpuInterrupt && fifoCount < packetSize)` wait loop, then reads FIFO packets and updates `input = ypr[1] * 180/M_PI + 180;` when `mpuIntStatus & 0x02` is set.
   - *Known Gaps:* Sensor offsets are set to `0`; no fall-angle cutoff or I2C read-timeout cutoff is implemented yet.
2. **Alternative Complementary-Filter Firmware (`firmware-code/complementary-l293d/SBR.ino` — L293D Motor Shield V1):**
   - Uses `Wire.h`, `AFMotor.h` (`M1`, `M2`), and `math.h` (no DMP library).
   - Computes pitch via a complementary filter: `angle = 0.98 * (angle + gyroRate * dt) + 0.02 * accAngle;`.
   - Uses `Kp = 12.0`, `Ki = 140`, `Kd = 0`, `minPWM = 70`, `fallAngle = 30.0°`.
   - Adds `i2cBusRecovery()`, 500-sample startup calibration (`calibrateMPU()`), 3-strike I2C read-failure motor cutoff, 30° fall cutoff, and 100 ms Serial telemetry at 115200 baud.

*Verification Note:* Neither sketch is claimed to have been independently compiled or quantitatively benchmarked in this documentation pass beyond the supplied prototype videos.

## 11. Assembly Instructions

1. **3D-Print the Chassis:** Slice and print `mechanical-cad/stl/chassis.stl` with rigid settings so the three shelves do not flex under wheel torque.
2. **Mount Drive Base:** Secure the two yellow BO geared motors in the lower side cutouts and press-fit the rubber wheels onto the shafts.
3. **Install Power & Driver:** Mount the 2-cell battery holder on the lower tier and the L298N module on the middle tier.
4. **Mount Controller & IMU:** Secure the Arduino Uno on the upper tier. **Important refinement:** rigidly bolt the MPU6050 flat to the chassis aligned with the pitch axis rather than leaving it suspended on jumper wires.
5. **Wire & Verify:** Follow the verified signal pin table in Section 6, verify common ground and supply voltages with a multimeter before powering on, and route harnesses neatly away from the wheels.

## 12. Calibration and PID Tuning

1. **Sensor Offsets:** Run an MPU6050 offset calibration sketch while the robot is held rigidly upright and stationary, then replace the zeroed offsets in `Self_Balancing_Robot.ino`.
2. **Balance Setpoint:** Read the pitch angle (`input`) while holding the robot at its mechanical balance point (center of mass directly over the axle) and set `originalSetpoint` accordingly (typically near `180°–181°`).
3. **Iterative PID Tuning:** Start with `Ki = 0, Kd = 0` and increase `Kp` until the robot reacts briskly and oscillates around vertical; add `Kd` to damp oscillations; introduce `Ki` gradually to eliminate persistent lean without causing slow hunting or windup.

## 13. Prototype Photographs and Videos

- **Assembled Physical Prototype:** `media/photos/prototype-front.jpg` (black 3D-printed 3-tier chassis, yellow BO motors, unbundled jumper wires, suspended MPU6050).
- **Complete Mechatronic Map:**

![A Complete Mechatronic System](docs/images/system-architecture.png)

- **Demonstration Videos (Placeholders for Hosted Links):**
  - **Black 3D-Printed Chassis Balancing Test (22.6 s):** [Download demonstration 01](media/videos/demonstration-01.mp4).
  - **White-Chassis Tethered Test (32.9 s):** [Download demonstration 02](media/videos/demonstration-02.mp4).

## 14. Experimental Observations and Limitations

Qualitative review of the two supplied videos shows the prototype maintaining upright balance on indoor tiled flooring with continuous small corrective wheel motions. No quantitative telemetry was logged during those runs; the table below provides structured placeholders for future RoboGenius bench testing:

| Performance Metric | Measured Value | Test Condition / Notes |
| :--- | :---: | :--- |
| Maximum Recoverable Inclination | `[TBD °]` | Static release test on flat tile |
| Settling Time (after impulse) | `[TBD s]` | Controlled horizontal tap |
| Peak Overshoot | `[TBD °]` | Logged via Serial/Bluetooth telemetry |
| Steady-State Pitch Error | `[TBD °]` | Mean deviation over 10 s balance |
| Disturbance Rejection | `[TBD]` | Qualitative/quantitative push response |
| Motor PWM Command Response | `[TBD]` | Peak and RMS PWM duty cycle |

## 15. Future Improvements (Proposed Roadmap)

The following items are **proposed next steps** (not yet implemented in the current physical prototype):
- Rigid mechanical mounting of the MPU6050 and clean harnessed cable management.
- Porting `SBR.ino`'s 30° fall cutoff, I2C bus recovery, and sensor-timeout motor cutoff into the primary DMP firmware.
- Adding real-time Serial or Bluetooth telemetry for live PID plotting and quantitative benchmarking.
- Integrating wheel quadrature encoders to close a velocity/position outer loop and prevent floor drift.
- Exploring state-space / Linear Quadratic Regulator (LQR) control for multi-state stabilization (note: LQR alone optimizes balance/position control and does **not** provide obstacle avoidance without dedicated perception sensors).

## 16. Open-Source Contribution to RoboGenius

This documentation, CAD package, firmware archive, presentation deck, and illustration suite are contributed to **Club RoboGenius — ENSA Fès** to support technical workshops, student onboarding, and robotics competitions. See [references](docs/references.md) for full third-party library credits and source links.
