# References & Acknowledgments — RoboGenius Self-Balancing Robot

**Organization:** Club RoboGenius — ENSA Fès (Université Sidi Mohamed Ben Abdellah)  
**Project Developer:** Marwane Haddane  
**Club Website:** https://robogenius.dev  
**Club GitHub:** https://github.com/Robo-Genius  
**Developer GitHub:** https://github.com/Marwane-Haddane  

---

## 1. Original Project Inspiration & Research Notes

- **Original Self-Balancing Robot Tutorial (YouTube):**  
  https://youtu.be/pbJbpHjC3v0
- **Additional Project Research Notebook:**  
  https://notebook.google.com/notebook/4dae3726-014d-4fbd-a153-0f7a7171face?pli=1

## 2. Verified Third-Party Arduino Libraries

All libraries listed below were verified directly from the `#include` directives in the project's uploaded Arduino firmware files (`Self_Balancing_Robot.ino` and `firmware-code/complementary-l293d/SBR.ino`).

| Library / Header | Author / Maintainer | Used In | Role in Project |
| :--- | :--- | :--- | :--- |
| `PID_v1.h` | Brett Beauregard (Arduino PID Library) | `Self_Balancing_Robot.ino` | Discrete-time PID computation, sample-time scheduling (`10 ms`), and output clamping (`[-255, +255]`) |
| `I2Cdev.h` | Jeff Rowberg (`i2cdevlib`) | `Self_Balancing_Robot.ino` | Low-level I2C device register abstraction for the MPU6050 |
| `MPU6050_6Axis_MotionApps20.h` | Jeff Rowberg (`i2cdevlib`) | `Self_Balancing_Robot.ino` | MPU6050 Digital Motion Processor (DMP) initialization, FIFO packet readout, quaternion & YPR extraction |
| `LMotorController.h` | Lukasz (`LMotorController` library) | `Self_Balancing_Robot.ino` | Bidirectional PWM + direction control and left/right speed-factor scaling for the L298N dual H-bridge |
| `AFMotor.h` | Adafruit Industries (Motor Shield V1 library) | `firmware-code/complementary-l293d/SBR.ino` | Bidirectional DC motor control for the L293D Motor Shield V1 (`M1`, `M2`) in the alternative complementary-filter sketch |
| `Wire.h` | Arduino Core Team | Both sketches | Hardware I2C bus communication (`SDA = A4`, `SCL = A5`, configured at 400 kHz) |
| `math.h` | AVR-Libc / C Standard Math Library | `firmware-code/complementary-l293d/SBR.ino` | Trigonometric `atan2()`, `sin()`, `cos()`, and `fabs()` calculations for accelerometer pitch and complementary filtering |

## 3. Project Source Files & Media Archive

- **Mechanical CAD:** `mechanical-cad/solidworks/chassis.SLDPRT` (SolidWorks native part), `mechanical-cad/stl/chassis.stl` (3D-printable mesh, 464 triangles, 120 × 60 × 170 mm)
- **Primary Firmware (DMP + L298N):** `Self_Balancing_Robot.ino`
- **Alternative Firmware (Complementary Filter + L293D):** `firmware-code/complementary-l293d/SBR.ino` (extracted from `SBR (1).rar`)
- **Prototype Demonstration Videos:** `WhatsApp Video 2026-12-18 at 2.41.38 PM.mp4` (black 3D-printed chassis, 22.6 s) and `WhatsApp Video 2026-12-18 at 2.54.50 PM.mp4` (white test chassis, 32.9 s)
- **Original Archive Documents (preserved separately):** `Tipe project de stabilization.pdf`, `Tip stabiliter de robot par pid control.pdf`
- **RoboGenius Brand Assets:** `logo.jpg`, `header form.png`, and club details from `https://robogenius.dev`
