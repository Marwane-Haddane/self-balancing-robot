# Sensor Calibration & PID Tuning Procedure

Club RoboGenius — ENSA Fès | Self-Balancing Robot

## 1. MPU6050 Offset Calibration
- In `firmware-code/dmp-l298n/Self_Balancing_Robot.ino`, gyroscope and accelerometer offsets are currently set to `0`.
- Before tuning PID gains on a new build, place the robot motionless on a level surface, measure raw gyro/accel biases, and enter your calibrated offsets into the sketch (`setXGyroOffset`, `setYGyroOffset`, `setZGyroOffset`, `setZAccelOffset`).
- Note: `firmware-code/complementary-l293d/SBR.ino` already performs an automatic 500-sample startup calibration (`calibrateMPU()`).

## 2. Finding the Balance Setpoint
- Hold the robot upright at its natural mechanical balance point and observe the shifted pitch angle (`ypr[1] * 180/M_PI + 180`).
- Update `originalSetpoint` (`180.0` in the uploaded `.ino`; `181.0` in prior bench notes) until the robot does not drift persistently forward or backward.

## 3. Iterative Gain Tuning
1. Start with `Ki = 0` and `Kd = 0`, then increase `Kp` until the robot reacts briskly and oscillates steadily around upright.
2. Add `Kd` to damp oscillations and calm rapid pitch swings without amplifying sensor noise.
3. Add `Ki` gradually to remove steady-state lean; excessive `Ki` causes overshoot and slow rocking.
4. Adjust `motorSpeedFactorLeft` and `motorSpeedFactorRight` (`0.8` in `.ino` / `0.9` in notes) if motor asymmetry causes yaw drift.
