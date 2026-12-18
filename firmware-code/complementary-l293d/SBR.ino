#include <Wire.h> 
#include <AFMotor.h> 
#include <math.h> 
// ========================================== 
// MOTOR SHIELD V1 (L293D) 
// ========================================== 
AF_DCMotor motorLeft(1);   // M1 
AF_DCMotor motorRight(2);  // M2 
#define ENABLE_MOTORS true 
// Set to true to spin both wheels at fixed speed (tests the motor path only) 
#define FORCE_MOTOR_TEST false 
// Flip if a wheel spins the wrong way 
#define LEFT_INVERT  false 
#define RIGHT_INVERT false 
#define GYRO_SIGN -1 
// If the robot stops after 1-2 s because Angle exceeds 30 deg, flip this to -1 
#define CONTROL_SIGN 1 
// On-board LED ("L") for feedback without the Serial Monitor 
#define LED_PIN 13 
// ========================================== 
// MPU6050 (address found automatically: 0x68 or 0x69) 
// ========================================== 
byte mpuAddr = 0x68; 
float gyroOffset = 0; 
float uprightAngle = 0; 
float angle = 0; 
float gyroRate = 0; 
// ========================================== 
// PID PARAMETERS 
// ========================================== 
float Kp = 12.0; 
float Ki = 140; 
float Kd = 0; 
float setpoint = 0; 
float integral = 0; 
int maxPWM = 255; 
int minPWM = 70;   // lower until motors just start moving 
float fallAngle = 30.0; 
// ========================================== 
// STATE / TIMING 
// ========================================== 
unsigned long previousTime; 
unsigned long lastPrint = 0; 
bool fallen = false; 
int readFailCount = 0; 
const int maxReadFails = 3; 
 
float normalizeAngle(float a) { 
  while (a > 180) a -= 360; 
  while (a < -180) a += 360; 
  return a; 
} 
 
void blinkLed(int times, int ms) { 
  for (int i = 0; i < times; i++) { 
    digitalWrite(LED_PIN, HIGH); 
    delay(ms); 
    digitalWrite(LED_PIN, LOW); 
    delay(ms); 
  } 
} 
 
// ========================================== 
// I2C BUS RECOVERY 
// If the MPU6050 holds SDA low (after a reset or power dip), 
// clock SCL 9 times and send a STOP so the bus is free again. 
// SDA = A4, SCL = A5 on the Uno. 
// ========================================== 
 
void i2cBusRecovery() { 
  pinMode(A4, INPUT_PULLUP); 
  pinMode(A5, OUTPUT); 
  digitalWrite(A5, HIGH); 
 
  for (int i = 0; i < 9; i++) { 
    digitalWrite(A5, LOW); 
    delayMicroseconds(10); 
    digitalWrite(A5, HIGH); 
    delayMicroseconds(10); 
  } 
 
  // STOP condition: SDA low -> high while SCL is high 
  pinMode(A4, OUTPUT); 
  digitalWrite(A4, LOW); 
  delayMicroseconds(10); 
  digitalWrite(A5, HIGH); 
  delayMicroseconds(10); 
  digitalWrite(A4, HIGH); 
  delayMicroseconds(10); 
 
  pinMode(A4, INPUT); 
  pinMode(A5, INPUT); 
} 
 
// ========================================== 
// MPU REGISTER FUNCTIONS 
// ========================================== 
 
// Returns the I2C address of the MPU6050, or 0 if it is not found 
byte findMPU() { 
  byte addrs[2] = {0x68, 0x69}; 
  for (int i = 0; i < 2; i++) { 
    Wire.beginTransmission(addrs[i]); 
    if (Wire.endTransmission() == 0) 
      return addrs[i]; 
  } 
  return 0; 
} 
 
void writeMPU(byte reg, byte value) { 
  Wire.beginTransmission(mpuAddr); 
  Wire.write(reg); 
  Wire.write(value); 
  Wire.endTransmission(); 
} 
 
int16_t read16() { 
  int16_t hi = Wire.read(); 
  int16_t lo = Wire.read(); 
  return (hi << 8) | lo; 
} 
 
bool readMPU(int16_t &ax, int16_t &ay, int16_t &az, 
             int16_t &gx, int16_t &gy, int16_t &gz) { 
 
  Wire.beginTransmission(mpuAddr); 
  Wire.write(0x3B); 
 
  if (Wire.endTransmission(false) != 0) 
    return false; 
 
  Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)14); 
 
  if (Wire.available() < 14) 
    return false; 
 
  ax = read16(); 
  ay = read16(); 
az = read16(); 
read16();  // temperature, ignored 
gx = read16(); 
gy = read16(); 
gz = read16(); 
return true; 
} 
float getAccelerometerAngle(int16_t ax, int16_t az) { 
return atan2((float)ax, (float)az) * 180.0 / PI; 
} 
// ========================================== 
// CALIBRATION 
// ========================================== 
bool calibrateMPU() { 
const int samples = 500; 
float sinSum = 0; 
float cosSum = 0; 
long gyroSum = 0; 
Serial.println("CALIBRATION"); 
Serial.println("Hold robot upright and completely still"); 
for (int i = 0; i < samples; i++) { 
 
    int16_t ax, ay, az, gx, gy, gz; 
 
    if (!readMPU(ax, ay, az, gx, gy, gz)) 
      return false; 
 
    float a = getAccelerometerAngle(ax, az); 
 
    sinSum += sin(a * PI / 180.0); 
    cosSum += cos(a * PI / 180.0); 
 
    gyroSum += gy; 
 
    delay(5); 
  } 
 
  uprightAngle = atan2(sinSum, cosSum) * 180.0 / PI; 
  gyroOffset = gyroSum / (float)samples; 
 
  Serial.print("Upright angle: "); 
  Serial.println(uprightAngle); 
 
  Serial.print("Gyro Y offset: "); 
  Serial.println(gyroOffset); 
 
  angle = 0; 
 
  return true; 
} 
 
// ========================================== 
// MOTOR CONTROL 
// ========================================== 
 
void setMotor(AF_DCMotor &motor, int command, bool invert) { 
 
  if (invert) 
    command = -command; 
 
  command = constrain(command, -255, 255); 
 
  motor.setSpeed(abs(command)); 
 
  if (command > 0) 
    motor.run(FORWARD); 
  else if (command < 0) 
    motor.run(BACKWARD); 
  else 
    motor.run(RELEASE); 
} 
 
void stopMotors() { 
  motorLeft.run(RELEASE); 
  motorRight.run(RELEASE); 
} 
 
// ========================================== 
// SETUP 
// ========================================== 
 
void setup() { 
 
  pinMode(LED_PIN, OUTPUT); 
 
  Serial.begin(115200); 
 
  stopMotors(); 
 
  Serial.println("BOOT"); 
  blinkLed(2, 150);          // 2 quick blinks = the Arduino just (re)started 
 
  // Free the I2C bus first, in case the sensor is holding SDA low 
  i2cBusRecovery(); 
 
  Wire.begin(); 
  Wire.setClock(400000); 
 
#if defined(WIRE_HAS_TIMEOUT) 
  Wire.setWireTimeout(3000, true);   // never hang forever on the I2C bus 
#endif 
 
  // Look for the MPU6050; if it is missing, blink fast and say so 
  mpuAddr = findMPU(); 
  while (mpuAddr == 0) { 
    stopMotors(); 
    Serial.println("MPU6050 NOT FOUND - check VCC, GND, SDA(A4), SCL(A5)"); 
    blinkLed(6, 60);         // fast blinking = sensor not found 
    delay(700); 
    i2cBusRecovery(); 
    Wire.begin(); 
    mpuAddr = findMPU(); 
  } 
 
  Serial.print("MPU6050 found at 0x"); 
  Serial.println(mpuAddr, HEX); 
 
  writeMPU(0x6B, 0x00);  // wake MPU6050 
  writeMPU(0x1B, 0x00);  // gyro +/-250 deg/s 
  writeMPU(0x1C, 0x00);  // accel +/-2g 
  writeMPU(0x1A, 0x03);  // low-pass filter 
 
  delay(200); 
 
  digitalWrite(LED_PIN, HIGH);   // LED on while calibrating: hold the robot still 
  bool ok = false; 
  for (int i = 0; i < 5 && !ok; i++) { 
    ok = calibrateMPU(); 
    if (!ok) { 
      Serial.println("Retrying MPU..."); 
      delay(500); 
    } 
  } 
  digitalWrite(LED_PIN, LOW); 
 
  if (!ok) { 
    Serial.println("MPU6050 calibration failed - check wiring"); 
    while (true) { 
      stopMotors(); 
      blinkLed(3, 60);       // 3 quick blinks repeating = calibration failed 
      delay(700); 
    } 
  } 
 
  previousTime = micros(); 
 
  Serial.println("========================"); 
  Serial.println("SELF BALANCING SYSTEM"); 
  Serial.println("Sensor calibration done"); 
  Serial.println("========================"); 
 
  blinkLed(3, 250);          // 3 slow blinks = ready 
} 
 
// ========================================== 
// MAIN LOOP 
// ========================================== 
 
void loop() { 
 
#if FORCE_MOTOR_TEST 
  setMotor(motorLeft, 200, LEFT_INVERT); 
  setMotor(motorRight, 200, RIGHT_INVERT); 
  return; 
#endif 
 
  int16_t ax, ay, az; 
  int16_t gx, gy, gz; 
 
  if (!readMPU(ax, ay, az, gx, gy, gz)) { 
    readFailCount++; 
    if (readFailCount > maxReadFails) { 
      stopMotors(); 
      integral = 0; 
      Serial.println("MPU read failed"); 
    } 
    return; 
  } 
  readFailCount = 0; 
 
  unsigned long now = micros(); 
  float dt = (now - previousTime) / 1000000.0; 
  previousTime = now; 
 
  if (dt <= 0 || dt > 0.05) { 
    return; 
  } 
 
  float accAngle = getAccelerometerAngle(ax, az); 
  accAngle = normalizeAngle(accAngle - uprightAngle); 
 
  gyroRate = GYRO_SIGN * (gy - gyroOffset) / 131.0; 
 
  // Complementary filter 
  angle = 0.98 * (angle + gyroRate * dt) + 0.02 * accAngle; 
 
  // PID 
  float error = angle - setpoint; 
 
  integral += error * dt; 
  integral = constrain(integral, -20, 20); 
 
  float output = CONTROL_SIGN * (Kp * error + Ki * integral + Kd * gyroRate); 
 
  int motorCommand = 0; 
  if (fabs(output) > 1.0) { 
    float mag = constrain(fabs(output) + minPWM, 0, maxPWM); 
    motorCommand = (output > 0) ? (int)mag : -(int)mag; 
  } 
 
  // Debug print: always runs, even when fallen 
  if (millis() - lastPrint >= 100) { 
    lastPrint = millis(); 
 
    Serial.print("Angle: "); 
    Serial.print(angle); 
    Serial.print(" | Acc: "); 
    Serial.print(accAngle); 
    Serial.print(" | Gyro: "); 
    Serial.print(gyroRate); 
    Serial.print(" | Out: "); 
    Serial.print(output); 
    Serial.print(" | Cmd: "); 
    Serial.println(motorCommand); 
  } 
 
  // Fall detection (prints once when it triggers) 
  if (fabs(angle) > fallAngle) { 
    stopMotors(); 
    integral = 0; 
    if (!fallen) { 
      fallen = true; 
      Serial.print("FALL CUTOFF at angle "); 
      Serial.println(angle); 
    } 
    return; 
  } 
  fallen = false; 
if (ENABLE_MOTORS) { 
setMotor(motorLeft, motorCommand, LEFT_INVERT); 
setMotor(motorRight, motorCommand, RIGHT_INVERT); 
} else { 
stopMotors(); 
} 
}