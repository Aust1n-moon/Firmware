/*
 * Simple Quadcopter Firmware for Arduino Mega 2560
 * MPU6050 Gyro/Accelerometer + 4 ESC Direct Control
 * No arming required - motors respond directly to throttle
 * 
 * Motor Layout (X-Configuration):
 *     FRONT
 *   1       2
 *     \ X /
 *     / X \
 *   3       4
 *    BACK
 * 
 * ESC 1 (D3 PWM) - Front Left  (Motor 1)
 * ESC 2 (D5 PWM) - Front Right (Motor 2)
 * ESC 3 (D6 PWM) - Rear Left   (Motor 3)
 * ESC 4 (D7 PWM) - Rear Right  (Motor 4)
 */

#include <Wire.h>
#include <Servo.h>

// ============ PIN DEFINITIONS ============
// ESC Pins (PWM)
#define ESC1_PIN 3   // Front Left
#define ESC2_PIN 5   // Front Right
#define ESC3_PIN 6   // Rear Left
#define ESC4_PIN 7   // Rear Right

// Receiver Pins
#define RX_THROTTLE_PIN 18  // INT3
#define RX_ROLL_PIN 19      // INT2
#define RX_PITCH_PIN 20     // INT1
#define RX_YAW_PIN 21       // INT0

// LED Pin
#define LED_PIN 13

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68

// ============ CONFIGURATION ============
#define MIN_THROTTLE 1000
#define MAX_THROTTLE 2000

// PID Constants
#define PID_ROLL_KP 1.3
#define PID_ROLL_KI 0.04
#define PID_ROLL_KD 18.0
#define PID_ROLL_MAX 400

#define PID_PITCH_KP 1.3
#define PID_PITCH_KI 0.04
#define PID_PITCH_KD 18.0
#define PID_PITCH_MAX 400

#define PID_YAW_KP 4.0
#define PID_YAW_KI 0.02
#define PID_YAW_KD 0.0
#define PID_YAW_MAX 400

#define MAX_ANGLE 30.0

// Loop frequency
#define LOOP_FREQ 250
#define LOOP_TIME (1000000 / LOOP_FREQ)

// ============ GLOBAL VARIABLES ============
Servo esc1, esc2, esc3, esc4;

// Receiver values
volatile unsigned long rxThrottleStart = 0;
volatile unsigned long rxRollStart = 0;
volatile unsigned long rxPitchStart = 0;
volatile unsigned long rxYawStart = 0;

volatile int rxThrottle = 1000;
volatile int rxRoll = 1500;
volatile int rxPitch = 1500;
volatile int rxYaw = 1500;

// MPU6050 raw values
int16_t accelX, accelY, accelZ;
int16_t gyroX, gyroY, gyroZ;
int16_t temperature;

// Processed sensor values
float gyroXRate = 0, gyroYRate = 0, gyroZRate = 0;
float angleRoll = 0, anglePitch = 0;
float accelRoll = 0, accelPitch = 0;

// Calibration offsets
float gyroXCal = 0, gyroYCal = 0, gyroZCal = 0;
float accelXCal = 0, accelYCal = 0, accelZCal = 0;

// PID variables
float pidRollSetpoint = 0, pidRollInput = 0, pidRollOutput = 0;
float pidRollErrorSum = 0, pidRollLastError = 0;

float pidPitchSetpoint = 0, pidPitchInput = 0, pidPitchOutput = 0;
float pidPitchErrorSum = 0, pidPitchLastError = 0;

float pidYawSetpoint = 0, pidYawInput = 0, pidYawOutput = 0;
float pidYawErrorSum = 0, pidYawLastError = 0;

// Motor speeds
int motor1Speed = 1000;
int motor2Speed = 1000;
int motor3Speed = 1000;
int motor4Speed = 1000;

// Timing
unsigned long loopTimer;
float deltaTime;

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  Serial.println(F("========================================"));
  Serial.println(F("  Simple Quadcopter Controller"));
  Serial.println(F("  Arduino Mega + MPU6050"));
  Serial.println(F("========================================"));
  
  // Initialize I2C
  Wire.begin();
  Wire.setClock(400000);
  
  // Initialize LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  
  // Initialize ESCs
  Serial.println(F("Initializing ESCs..."));
  esc1.attach(ESC1_PIN, 1000, 2000);
  esc2.attach(ESC2_PIN, 1000, 2000);
  esc3.attach(ESC3_PIN, 1000, 2000);
  esc4.attach(ESC4_PIN, 1000, 2000);
  
  // Set ESCs to minimum
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);
  esc3.writeMicroseconds(1000);
  esc4.writeMicroseconds(1000);
  
  delay(2000);
  
  // Initialize receiver pins
  pinMode(RX_THROTTLE_PIN, INPUT);
  pinMode(RX_ROLL_PIN, INPUT);
  pinMode(RX_PITCH_PIN, INPUT);
  pinMode(RX_YAW_PIN, INPUT);
  
  // Attach interrupts
  attachInterrupt(digitalPinToInterrupt(RX_THROTTLE_PIN), rxThrottleISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RX_ROLL_PIN), rxRollISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RX_PITCH_PIN), rxPitchISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RX_YAW_PIN), rxYawISR, CHANGE);
  
  // Initialize MPU6050
  Serial.println(F("Initializing MPU6050..."));
  initMPU6050();
  delay(100);
  
  // Calibrate sensors
  Serial.println(F("Calibrating - keep level!"));
  for (int i = 5; i > 0; i--) {
    Serial.print(i); Serial.println(F("..."));
    delay(1000);
  }
  
  calibrateSensors();
  Serial.println(F("Calibration complete!"));
  
  // Wait for receiver
  Serial.println(F("Waiting for receiver..."));
  while (rxThrottle < 900 || rxThrottle > 2100) {
    delay(100);
  }
  
  Serial.println(F("Receiver connected!"));
  Serial.println(F("========================================"));
  Serial.println(F("READY TO FLY"));
  Serial.println(F("Motors will respond to throttle stick"));
  Serial.println(F("========================================"));
  
  digitalWrite(LED_PIN, LOW);
  delay(1000);
  
  loopTimer = micros();
}

// ============ MAIN LOOP ============
void loop() {
  // Wait for loop timing
  while (micros() - loopTimer < LOOP_TIME);
  deltaTime = (micros() - loopTimer) / 1000000.0;
  loopTimer = micros();
  
  // Read sensors
  readMPU6050();
  processSensorData();
  
  // Calculate setpoints from receiver
  pidRollSetpoint = map(rxRoll, 1000, 2000, -MAX_ANGLE * 10, MAX_ANGLE * 10) / 10.0;
  pidPitchSetpoint = map(rxPitch, 1000, 2000, -MAX_ANGLE * 10, MAX_ANGLE * 10) / 10.0;
  pidYawSetpoint = map(rxYaw, 1000, 2000, -180, 180);
  
  // PID inputs
  pidRollInput = angleRoll;
  pidPitchInput = anglePitch;
  pidYawInput = gyroZRate;
  
  // Calculate PID
  calculatePID();
  
  // Mix motors
  mixMotors();
  
  // Write to ESCs
  esc1.writeMicroseconds(motor1Speed);
  esc2.writeMicroseconds(motor2Speed);
  esc3.writeMicroseconds(motor3Speed);
  esc4.writeMicroseconds(motor4Speed);
  
  // Telemetry
  static unsigned long telemetryTimer = 0;
  if (millis() - telemetryTimer > 100) {
    telemetryTimer = millis();
    printTelemetry();
  }
}

// ============ MPU6050 FUNCTIONS ============
void initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(100);
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission(true);
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission(true);
  delay(100);
}

void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);
  
  accelX = Wire.read() << 8 | Wire.read();
  accelY = Wire.read() << 8 | Wire.read();
  accelZ = Wire.read() << 8 | Wire.read();
  temperature = Wire.read() << 8 | Wire.read();
  gyroX = Wire.read() << 8 | Wire.read();
  gyroY = Wire.read() << 8 | Wire.read();
  gyroZ = Wire.read() << 8 | Wire.read();
}

void calibrateSensors() {
  int samples = 2000;
  long gyroXSum = 0, gyroYSum = 0, gyroZSum = 0;
  long accelXSum = 0, accelYSum = 0, accelZSum = 0;
  
  for (int i = 0; i < samples; i++) {
    readMPU6050();
    gyroXSum += gyroX;
    gyroYSum += gyroY;
    gyroZSum += gyroZ;
    accelXSum += accelX;
    accelYSum += accelY;
    accelZSum += accelZ;
    delay(3);
    if (i % 100 == 0) Serial.print(F("."));
  }
  Serial.println();
  
  gyroXCal = gyroXSum / (float)samples;
  gyroYCal = gyroYSum / (float)samples;
  gyroZCal = gyroZSum / (float)samples;
  accelXCal = accelXSum / (float)samples;
  accelYCal = accelYSum / (float)samples;
  accelZCal = (accelZSum / (float)samples) - 4096;
}

void processSensorData() {
  gyroXRate = (gyroX - gyroXCal) / 65.5;
  gyroYRate = (gyroY - gyroYCal) / 65.5;
  gyroZRate = (gyroZ - gyroZCal) / 65.5;
  
  float accelXG = (accelX - accelXCal) / 4096.0;
  float accelYG = (accelY - accelYCal) / 4096.0;
  float accelZG = (accelZ - accelZCal) / 4096.0;
  
  accelRoll = atan2(accelYG, sqrt(accelXG * accelXG + accelZG * accelZG)) * 180.0 / PI;
  accelPitch = atan2(-accelXG, sqrt(accelYG * accelYG + accelZG * accelZG)) * 180.0 / PI;
  
  angleRoll = 0.98 * (angleRoll + gyroXRate * deltaTime) + 0.02 * accelRoll;
  anglePitch = 0.98 * (anglePitch + gyroYRate * deltaTime) + 0.02 * accelPitch;
  
  if (angleRoll > 180) angleRoll -= 360;
  if (angleRoll < -180) angleRoll += 360;
  if (anglePitch > 180) anglePitch -= 360;
  if (anglePitch < -180) anglePitch += 360;
}

// ============ PID CONTROLLER ============
void calculatePID() {
  // Roll PID
  float rollError = pidRollSetpoint - pidRollInput;
  pidRollErrorSum += rollError * deltaTime;
  pidRollErrorSum = constrain(pidRollErrorSum, -250, 250);
  float rollDerivative = (rollError - pidRollLastError) / deltaTime;
  
  pidRollOutput = (PID_ROLL_KP * rollError) + 
                  (PID_ROLL_KI * pidRollErrorSum) + 
                  (PID_ROLL_KD * rollDerivative);
  pidRollOutput = constrain(pidRollOutput, -PID_ROLL_MAX, PID_ROLL_MAX);
  pidRollLastError = rollError;
  
  // Pitch PID
  float pitchError = pidPitchSetpoint - pidPitchInput;
  pidPitchErrorSum += pitchError * deltaTime;
  pidPitchErrorSum = constrain(pidPitchErrorSum, -250, 250);
  float pitchDerivative = (pitchError - pidPitchLastError) / deltaTime;
  
  pidPitchOutput = (PID_PITCH_KP * pitchError) + 
                   (PID_PITCH_KI * pidPitchErrorSum) + 
                   (PID_PITCH_KD * pitchDerivative);
  pidPitchOutput = constrain(pidPitchOutput, -PID_PITCH_MAX, PID_PITCH_MAX);
  pidPitchLastError = pitchError;
  
  // Yaw PID
  float yawError = pidYawSetpoint - pidYawInput;
  pidYawErrorSum += yawError * deltaTime;
  pidYawErrorSum = constrain(pidYawErrorSum, -250, 250);
  
  pidYawOutput = (PID_YAW_KP * yawError) + (PID_YAW_KI * pidYawErrorSum);
  pidYawOutput = constrain(pidYawOutput, -PID_YAW_MAX, PID_YAW_MAX);
  pidYawLastError = yawError;
}

// ============ MOTOR MIXING ============
void mixMotors() {
  int throttle = constrain(rxThrottle, MIN_THROTTLE, MAX_THROTTLE);
  
  // X-configuration mixing
  motor1Speed = throttle - pidRollOutput - pidPitchOutput - pidYawOutput;
  motor2Speed = throttle + pidRollOutput - pidPitchOutput + pidYawOutput;
  motor3Speed = throttle - pidRollOutput + pidPitchOutput + pidYawOutput;
  motor4Speed = throttle + pidRollOutput + pidPitchOutput - pidYawOutput;
  
  // Constrain
  motor1Speed = constrain(motor1Speed, MIN_THROTTLE, MAX_THROTTLE);
  motor2Speed = constrain(motor2Speed, MIN_THROTTLE, MAX_THROTTLE);
  motor3Speed = constrain(motor3Speed, MIN_THROTTLE, MAX_THROTTLE);
  motor4Speed = constrain(motor4Speed, MIN_THROTTLE, MAX_THROTTLE);
}

// ============ RECEIVER ISRs ============
void rxThrottleISR() {
  if (digitalRead(RX_THROTTLE_PIN) == HIGH) {
    rxThrottleStart = micros();
  } else {
    rxThrottle = constrain(micros() - rxThrottleStart, 1000, 2000);
  }
}

void rxRollISR() {
  if (digitalRead(RX_ROLL_PIN) == HIGH) {
    rxRollStart = micros();
  } else {
    rxRoll = constrain(micros() - rxRollStart, 1000, 2000);
  }
}

void rxPitchISR() {
  if (digitalRead(RX_PITCH_PIN) == HIGH) {
    rxPitchStart = micros();
  } else {
    rxPitch = constrain(micros() - rxPitchStart, 1000, 2000);
  }
}

void rxYawISR() {
  if (digitalRead(RX_YAW_PIN) == HIGH) {
    rxYawStart = micros();
  } else {
    rxYaw = constrain(micros() - rxYawStart, 1000, 2000);
  }
}

// ============ TELEMETRY ============
void printTelemetry() {
  Serial.print(F("THR:"));
  Serial.print(rxThrottle);
  Serial.print(F(" | R:"));
  Serial.print(angleRoll, 1);
  Serial.print(F(" P:"));
  Serial.print(anglePitch, 1);
  Serial.print(F(" | M1:"));
  Serial.print(motor1Speed);
  Serial.print(F(" M2:"));
  Serial.print(motor2Speed);
  Serial.print(F(" M3:"));
  Serial.print(motor3Speed);
  Serial.print(F(" M4:"));
  Serial.print(motor4Speed);
  Serial.print(F(" | "));
  Serial.print(deltaTime * 1000, 1);
  Serial.println(F("ms"));
}
