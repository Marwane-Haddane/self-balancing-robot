# Mechanical & Electronics Assembly Guide

Club RoboGenius — ENSA Fès | Self-Balancing Robot

## 1. 3D-Print the Chassis
- Slice and print `mechanical-cad/stl/chassis.stl` (bounding box: `120.0 × 60.0 × 170.0 mm`, `464` triangles).
- Inspect motor cutouts and shelf flatness before mounting electronics.

## 2. Mount Drive Motors & Wheels
- Fasten both yellow geared DC (BO) motors symmetrically to the lower side cutouts.
- Press-fit the rubber wheels onto the output shafts and confirm both spin freely without rubbing the chassis walls.

## 3. Tiered Electronics Placement
- **Lower tier:** Secure the 2-cell Li-Ion battery holder firmly so cells cannot shift during sudden acceleration.
- **Middle tier:** Mount the L298N dual H-bridge driver with clear access to motor screw terminals and power inputs.
- **Upper tier:** Mount the Arduino Uno with USB access preserved for tuning and firmware updates.
- **Top deck (rigid IMU mount):** Bolt or rigidly adhere the MPU6050 flat and level on top of the black chassis, aligned with the robot's pitch axis. Avoid hanging or loose IMU wiring, which introduces false tilt readings and vibration noise.

## 4. Cable Management & Pre-Power Check
- Route motor power leads internally and away from I2C (`A4`/`A5`) signal wires where practical.
- Follow `electronics/wiring.md` and verify continuity and polarity before inserting the Li-Ion cells.
