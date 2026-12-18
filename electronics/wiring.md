# Wiring & Pin Mapping

Club RoboGenius — ENSA Fès | Self-Balancing Robot

## Primary Build (`firmware-code/dmp-l298n/Self_Balancing_Robot.ino`)

Signal pins below are verified directly from `Self_Balancing_Robot.ino`.

### L298N Dual H-Bridge to Arduino Uno

| L298N Pin | Arduino Uno Pin | Function |
| :---: | :---: | :--- |
| `ENA` | `D11` (PWM) | Left motor speed control |
| `IN1` | `D5` | Left motor direction A |
| `IN2` | `D4` | Left motor direction B |
| `IN3` | `D7` | Right motor direction A |
| `IN4` | `D6` | Right motor direction B |
| `ENB` | `D10` (PWM) | Right motor speed control |

### MPU6050 IMU to Arduino Uno (400 kHz I2C)

| MPU6050 Pin | Arduino Uno Pin | Function |
| :---: | :---: | :--- |
| `SDA` | `A4` | I2C serial data |
| `SCL` | `A5` | I2C serial clock (`TWBR = 24 (250 kHz at 16 MHz)`) |
| `INT` | `D2` (Interrupt 0) | DMP data-ready interrupt (`RISING`) |
| `GND` | `GND` | Common ground |
| `VCC` | `5V` or `3.3V` | Verify onboard regulator of your breakout module before powering |

## Power & Bench Verification Notes

- Always share a common ground between the battery pack, L298N driver, Arduino Uno, and MPU6050.
- Verify the L298N 5 V regulator jumper and loaded battery voltage before connecting to Arduino `VIN`/`5V`.
- Separating power and signal tiers organizes wiring cleanly, but physical tier separation alone does not eliminate electromagnetic interference (EMI); keep motor leads twisted and short.

## Alternative Build (`firmware-code/complementary-l293d/SBR.ino`)

Uses an **L293D Adafruit Motor Shield V1** mounted directly onto the Arduino Uno with motors on `M1` and `M2` and the MPU6050 on standard I2C (`A4`/`A5`).
