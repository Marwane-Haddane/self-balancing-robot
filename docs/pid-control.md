# Inverted Pendulum Dynamics & PID Control

Club RoboGenius — ENSA Fès | Self-Balancing Robot

## Physical Instability
A two-wheeled self-balancing robot behaves like an inverted pendulum whose center of mass (CoM) lies a distance `d` above the wheel axle. Any tilt angle `θ` generates a destabilizing gravitational torque:

`τ_g = m · g · d · sin(θ)`

Because equilibrium at `θ = 0°` is unstable, passive stability is impossible. The wheels must continuously accelerate in the direction of the tilt to move the base underneath the falling CoM. Recovery is limited by motor torque, wheel traction, and battery voltage.

## Primary Firmware PID Configuration (`Self_Balancing_Robot.ino`)
- **Controller law:** `u(t) = Kp · e(t) + Ki · ∫e(t)dt + Kd · de(t)/dt`
- **Tuned gains:** `Kp = 60`, `Ki = 270`, `Kd = 2.2`
- **Configured sample time:** `pid.SetSampleTime(10)` (10 ms nominal; not a hard real-time 100 Hz guarantee)
- **Output limits:** `[-255, +255]` (signed 8-bit PWM + direction)
- **Deadband compensation:** `MIN_ABS_SPEED = 30`
- **Software coordinate convention:** `input = ypr[1] * 180 / M_PI + 180;`
  - *Cross-source note:* `Self_Balancing_Robot.ino` sets `originalSetpoint = 180.0` and `motorSpeedFactorLeft/Right = 0.8`, whereas project notes cite `180.0°` and `0.9`. Both refer to the shifted software coordinate rather than physical tilt from vertical.

## Alternative Firmware (`SBR.ino`)
The separate L293D sketch uses a complementary filter (`angle = 0.98 * (angle + gyroRate * dt) + 0.02 * accAngle`), gains `Kp = 12.0`, `Ki = 140`, `Kd = 0`, `minPWM = 70`, and a `30.0°` fall cutoff.
