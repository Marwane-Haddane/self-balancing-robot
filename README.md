<div align="center">

<img src="docs/images/project-cover.png" alt="RoboGenius Self-Balancing Robot" width="100%" />

# Self-Balancing Robot

**Two-wheeled inverted pendulum dynamics, MPU6050 DMP sensor fusion, and closed-loop PID control — built for Club RoboGenius at ENSA Fès.**

[![Club RoboGenius](https://img.shields.io/badge/Club-RoboGenius%20ENSA%20F%C3%A8s-0EA5E9?style=for-the-badge&logo=robotics&logoColor=white)](https://robogenius.dev)
[![Platform](https://img.shields.io/badge/MCU-Arduino%20Uno-00979D?style=for-the-badge&logo=arduino&logoColor=white)](firmware-code/dmp-l298n/Self_Balancing_Robot.ino)
[![IMU](https://img.shields.io/badge/IMU-MPU6050%20DMP-1E293B?style=for-the-badge)](docs/pid-control.md)
[![CAD](https://img.shields.io/badge/CAD-SolidWorks%20%2B%20STL-E11D48?style=for-the-badge)](mechanical-cad/stl/chassis.stl)
[![Open Source](https://img.shields.io/badge/Open%20Source-Educational-10B981?style=for-the-badge)](docs/references.md)

[Live Demos](#-live-prototype-demos) · [How It Balances](#-the-physics-and-sensing-loop) · [PID Control](#-closed-loop-pid-architecture) · [Hardware & Pinout](#-hardware-and-wiring) · [CAD & Firmware](#-repository-map) · [Presentation & Report](#-presentations-and-technical-report)

</div>

---

A two-wheeled robot cannot stand still on its own. The moment it leans by even a fraction of a degree, gravity pulls its center of mass downward and accelerates the fall. Keeping it upright requires a continuous real-time loop: measure tilt with a 6-axis IMU, compute a corrective PID command on an 8-bit Arduino Uno, and drive both wheels underneath the falling mass before torque or traction limits are exceeded.

This repository documents the full open-source engineering build created by **[Marwane Haddane](https://github.com/Marwane-Haddane)** for **[Club RoboGenius — ENSA Fès](https://robogenius.dev)** (Université Sidi Mohamed Ben Abdellah): custom SolidWorks 3D-printed chassis, verified Arduino firmware, technical illustrations, 20-slide club presentation, and 17-page engineering report.

---

## Live Prototype Demos

Two real floor-test recordings of the physical hardware balancing under active closed-loop feedback (no synthetic renders or fabricated bench telemetry):

<table>
  <tr>
    <td align="center" width="50%">
      <img src="media/gifs/demo-black-chassis.gif" alt="Black 3D-printed chassis balancing demo" width="100%" /><br/>
      <strong>Black 3D-Printed 3-Tier Chassis</strong><br/>
      <sub>Autonomous floor balancing test · <a href="media/videos/demonstration-01.mp4">Full 22.6 s MP4</a></sub>
    </td>
    <td align="center" width="50%">
      <img src="media/gifs/demo-white-chassis.gif" alt="White test chassis balancing demo" width="100%" /><br/>
      <strong>White Development Test Chassis</strong><br/>
      <sub>USB-tethered tuning & recovery test · <a href="media/videos/demonstration-02.mp4">Full 32.9 s MP4</a></sub>
    </td>
  </tr>
</table>

---

## What It Reads, and How It Stabilizes

<p align="center">
  <img src="docs/images/animated-telemetry-loop.svg" alt="Animated telemetry and control flow diagram" width="100%" />
</p>

- **The physical structure.** A custom three-tier black chassis modeled in SolidWorks ([`chassis.SLDPRT`](mechanical-cad/solidworks/chassis.SLDPRT)) and 3D-printed at `120.0 × 60.0 × 170.0 mm` ([`chassis.stl`](mechanical-cad/stl/chassis.stl)). Heavy 2× Li-Ion cells sit on the lower deck, the L298N motor driver on the middle deck, the Arduino Uno on the upper deck, and the **MPU6050 IMU rigidly mounted flat on top** aligned with the pitch axis.
- **The sensing path.** The MPU6050 runs its on-chip **Digital Motion Processor (DMP)** to fuse 3-axis accelerometer and 3-axis gyroscope data into orientation quaternions stored in a 1024-byte FIFO buffer. When a packet is ready, the `INT` pin (`D2`) triggers an interrupt and the Arduino Uno reads the packet over `400 kHz` I2C (`A4`/`A5`).
- **The control loop.** Pitch is extracted into a shifted software coordinate (`input = ypr[1] * 180 / M_PI + 180`), compared against the balance setpoint, and fed into `PID_v1` configured at a `10 ms` sample time (`[-255, +255]` output limits, `MIN_ABS_SPEED = 30`).

---

## The Physics and Sensing Loop

<p align="center">
  <img src="docs/images/animated-balance-physics.svg" alt="Animated inverted pendulum stabilization physics" width="100%" />
</p>

Because the center of mass sits a distance `d` above the wheel axle, any angular perturbation `θ` generates a destabilizing gravitational torque $	au_g = m g d \sin(	heta)$. Accelerating the wheels in the direction of the tilt shifts the base back underneath the center of mass.

> **Engineering realism:** On-chip DMP fusion reduces CPU load on the ATmega328P, but real-world builds do **not** have zero drift, perfect accuracy, or hard real-time 100 Hz guarantees. Recovery is always bounded by motor torque, wheel traction, and battery voltage.

---

## Closed-Loop PID Architecture

<p align="center">
  <img src="docs/images/animated-pid-pipeline.svg" alt="Animated PID block diagram" width="100%" />
</p>

| Parameter | Verified Value | Engineering Role |
| :--- | :--- | :--- |
| **`Kp` / `Ki` / `Kd`** | `60` / `270` / `2.2` | Tuned gains in [`Self_Balancing_Robot.ino`](firmware-code/dmp-l298n/Self_Balancing_Robot.ino) |
| **Balance Setpoint** | `180.0°` (`.ino`) · `181.0°` (bench notes) | Shifted software coordinate (`ypr[1]*180/π + 180`), not physical inclination |
| **PID Sample Time** | `10 ms` (`pid.SetSampleTime(10)`) | Configured nominal loop interval |
| **Output Limits** | `[-255, +255]` | Signed 8-bit PWM magnitude and direction for L298N |
| **Deadband Floor** | `MIN_ABS_SPEED = 30` | Overcomes BO gearbox stiction near zero error |
| **Motor Speed Trim** | `0.8` (`.ino`) · `0.9` (bench notes) | Left/right scaling factors in `LMotorController` |

<details>
<summary><strong>Two Distinct Firmware Architectures (Click to Compare)</strong></summary>

<br/>

This repository keeps both uploaded Arduino sketches **strictly separate** because they target different motor drivers and orientation filters:

| Feature | Primary Build (`dmp-l298n/Self_Balancing_Robot.ino`) | Alternative Build (`complementary-l293d/SBR.ino`) |
| :--- | :--- | :--- |
| **Motor Driver** | L298N Dual H-Bridge (`LMotorController.h`) | Adafruit Motor Shield V1 / L293D (`AFMotor.h`, M1/M2) |
| **Orientation Filter** | MPU6050 on-chip DMP quaternions + `D2` interrupt | Complementary filter: `0.98*(angle + gyro*dt) + 0.02*acc` |
| **PID Gains** | `Kp = 60`, `Ki = 270`, `Kd = 2.2` | `Kp = 12.0`, `Ki = 140`, `Kd = 0` (`minPWM = 70`) |
| **Safety & Calibration** | Gyro/accel offsets currently `0` (calibrate before flight) | 500-sample `calibrateMPU()`, `30°` fall cutoff, I2C recovery |

</details>

---

## Hardware and Wiring

Full Bill of Materials and power-rail caveats live in [`electronics/components.md`](electronics/components.md) and [`electronics/wiring.md`](electronics/wiring.md).

<details>
<summary><strong>Verified Arduino Uno Pin Mapping for Primary L298N Build (Click to Expand)</strong></summary>

<br/>

| Subsystem | Module Pin | Arduino Uno Pin | Signal |
| :--- | :---: | :---: | :--- |
| **L298N Driver** | `ENA` / `ENB` | `D11` / `D10` | Left & right PWM speed |
| **L298N Driver** | `IN1` / `IN2` | `D5` / `D4` | Left motor direction |
| **L298N Driver** | `IN3` / `IN4` | `D7` / `D6` | Right motor direction |
| **MPU6050 IMU** | `SDA` / `SCL` | `A4` / `A5` | 400 kHz I2C bus (`TWBR = 24`) |
| **MPU6050 IMU** | `INT` | `D2` | DMP packet-ready hardware interrupt |

</details>

---

## Technical Illustrations Gallery

<details>
<summary><strong>Browse All 7 High-Resolution RoboGenius Engineering Diagrams (Click to Expand)</strong></summary>

<br/>

| Mechanical Architecture | Physics of Stabilization |
| :---: | :---: |
| <img src="docs/images/mechanical-architecture.png" alt="Mechanical Architecture" width="100%" /> | <img src="docs/images/inverted-pendulum.png" alt="Inverted Pendulum Physics" width="100%" /> |
| **MPU6050 Sensor Fusion** | **Closed-Loop PID System** |
| <img src="docs/images/sensor-fusion.png" alt="Sensor Fusion Pipeline" width="100%" /> | <img src="docs/images/pid-control-loop.png" alt="PID Control Loop" width="100%" /> |
| **Understanding P, I, and D** | **Complete Mechatronic System** |
| <img src="docs/images/pid-explained.png" alt="PID Explained" width="100%" /> | <img src="docs/images/system-architecture.png" alt="Complete System Architecture" width="100%" /> |

</details>

---

## Presentations and Technical Report

- **20-Slide RoboGenius Presentation:** [`RoboGenius_Self_Balancing_Robot_Presentation.pptx`](docs/presentation/RoboGenius_Self_Balancing_Robot_Presentation.pptx) · [`PDF Export`](docs/presentation/RoboGenius_Self_Balancing_Robot_Presentation.pdf)
- **17-Page Technical Report:** [`RoboGenius_Self_Balancing_Robot_Report.docx`](docs/report/RoboGenius_Self_Balancing_Robot_Report.docx) · [`PDF Export`](docs/report/RoboGenius_Self_Balancing_Robot_Report.pdf)
- **Step-by-Step Guides:** [`Assembly Guide`](docs/assembly-guide.md) · [`PID Control Theory`](docs/pid-control.md) · [`Calibration & Tuning`](docs/calibration.md) · [`References & Libraries`](docs/references.md)

---

## Repository Map

<details>
<summary><strong>Explore Folder Structure (Click to Expand)</strong></summary>

```text
self-balancing-robot/
├── README.md
├── firmware-code/
│   ├── dmp-l298n/Self_Balancing_Robot.ino
│   └── complementary-l293d/SBR.ino
├── mechanical-cad/
│   ├── solidworks/chassis.SLDPRT
│   ├── stl/chassis.stl
│   └── images/cad-design.png
├── electronics/
│   ├── components.md
│   ├── wiring.md
│   └── images/
├── docs/
│   ├── assembly-guide.md
│   ├── pid-control.md
│   ├── calibration.md
│   ├── references.md
│   ├── presentation/
│   ├── report/
│   └── images/          # 7 static diagrams + 3 animated SVGs
└── media/
    ├── gifs/            # Looping GitHub demo GIFs
    ├── photos/          # Real physical prototype frames
    └── videos/          # Full MP4 floor tests
```

</details>

---

<div align="center">

Built by **[Marwane Haddane](https://github.com/Marwane-Haddane)** for **[Club RoboGenius — ENSA Fès](https://robogenius.dev)** · [GitHub Org](https://github.com/Robo-Genius)

</div>
