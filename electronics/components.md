# Hardware Components & Bill of Materials

Club RoboGenius — ENSA Fès | Self-Balancing Robot

## Primary Build (MPU6050 DMP + L298N)

| Component | Qty | Role in System | Notes / Verification Status |
| :--- | :---: | :--- | :--- |
| Arduino Uno (ATmega328P) | 1 | Main microcontroller | Runs 10 ms configured PID loop and 400 kHz I2C |
| MPU6050 6-Axis IMU | 1 | Pitch angle & angular rate | On-chip DMP quaternion fusion via I2C + INT (D2) |
| L298N Dual H-Bridge Driver | 1 | Bidirectional motor driver | PWM speed + direction control for two DC motors |
| Yellow Geared DC Motors (BO) | 2 | Wheel actuation | Exact gear ratio & stall current pending bench measurement |
| Rubber Wheels with Yellow Hubs | 2 | Ground traction | Mounted directly to BO motor output shafts |
| 2x 3.7 V Li-Ion Cells + Holder | 1 set | On-board power supply | Cell capacity (mAh) & loaded voltage pending verification |
| Custom 3D-Printed Chassis | 1 | 3-tier structural frame | SolidWorks (`chassis.SLDPRT` / `chassis.stl`), 120 × 60 × 170 mm |

## Alternative Hardware Note (`firmware-code/complementary-l293d/SBR.ino`)

The archive also includes a separate complementary-filter sketch configured for an **Adafruit Motor Shield V1 (L293D)** via `AFMotor.h` (channels `M1` and `M2`). Do not mix L293D shield wiring with the primary L298N build.
