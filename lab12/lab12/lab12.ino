/*
 * Self-Balancing Robot — ESP32-S3
 * Lab 12 CEP | UET Lahore
 * Arduino IDE — ESP32 board package v3.x
 * Motor Driver: TB6612FNG
 * Fixed: MPU6050 axis correction
 */

#include <Wire.h>
#include <MPU6050.h>

// ─────────────────────────────────────────────
// MPU6050 I2C PINS
// ─────────────────────────────────────────────
#define I2C_SDA   21
#define I2C_SCL   47

// ─────────────────────────────────────────────
// TB6612FNG PINS
// ─────────────────────────────────────────────
#define PIN_PWMA  11
#define PIN_AIN1  12
#define PIN_AIN2  13
#define PIN_PWMB  14
#define PIN_BIN1  10
#define PIN_BIN2  9
#define PIN_STBY  4

// ─────────────────────────────────────────────
// PWM SETTINGS
// ─────────────────────────────────────────────
#define PWM_FREQ        20000
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PWM_MIN         120

// ─────────────────────────────────────────────
// PID GAINS
// ─────────────────────────────────────────────
float Kp = 15.0;
float Ki = 1;
float Kd = 2.60;

#define SETPOINT      -6.0   // will calibrate after testing
#define MAX_OUTPUT    400.0
#define INT_LIMIT     100.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define LOOP_MS       5

// ─────────────────────────────────────────────
// GLOBALS
// ─────────────────────────────────────────────
MPU6050 mpu;
float angle     = 0.0;
float integral  = 0.0;
float prevError = 0.0;
unsigned long lastTime = 0;
bool mpuOK = false;

// ═════════════════════════════════════════════
// MOTOR FUNCTIONS
// ═════════════════════════════════════════════
void motorsStop() {
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void motorsSet(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;

  if (u > 0) {
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);
  } else if (u < 0) {
    digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH);
  } else {
    digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);
    pwm = 0;
  }
  ledcWrite(PIN_PWMA, pwm);
  ledcWrite(PIN_PWMB, pwm);
}

// ═════════════════════════════════════════════
// SETUP
// ═════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("==========================");
  Serial.println("Self-Balancing Robot START");
  Serial.println("==========================");

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("I2C initialized SDA=21, SCL=47");

  Serial.println("Connecting to MPU6050...");
  mpu.initialize();
  delay(500);

  if (mpu.testConnection()) {
    Serial.println("MPU6050 connected OK!");
    mpuOK = true;
  } else {
    Serial.println("MPU6050 FAILED! Check wiring.");
    mpuOK = false;
  }

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RESOLUTION);
  motorsStop();
  Serial.println("Motors initialized");

  if (mpuOK) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float ax_g = ax / 16384.0;
    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;

    // Try all 3 axis combinations and print them
    // so we can find which one gives correct angle
    Serial.print("Angle ax/az = ");
    Serial.println(atan2(ax_g, az_g) * 180.0 / PI);
    Serial.print("Angle ay/az = ");
    Serial.println(atan2(ay_g, az_g) * 180.0 / PI);
    Serial.print("Angle ax/ay = ");
    Serial.println(atan2(ax_g, ay_g) * 180.0 / PI);

    // Use ay/az as default (most common for sideways mounted MPU)
    angle = atan2(ay_g, az_g) * 180.0 / PI;
    Serial.print("Initial angle (ay/az): ");
    Serial.println(angle);
  }

  Serial.println("Control loop starting...");
  lastTime = millis();
}

// ═════════════════════════════════════════════
// MAIN LOOP
// ═════════════════════════════════════════════
void loop() {
  unsigned long now = millis();
  if (now - lastTime < LOOP_MS) return;

  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  if (!mpuOK) {
    mpu.initialize();
    if (mpu.testConnection()) {
      Serial.println("MPU6050 reconnected!");
      mpuOK = true;
    } else {
      Serial.println("Still waiting for MPU6050...");
      delay(1000);
    }
    return;
  }

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  float ax_g  = ax / 16384.0;
  float ay_g  = ay / 16384.0;
  float az_g  = az / 16384.0;

  // Try ay/az for sideways mounted MPU6050
  // Change to ax_g if angle is still wrong
  float accAngle = atan2(ay_g, az_g) * 180.0 / PI;

  // Use gx for gyro if ay/az is correct axis
  // Change to gy if needed
  float gyro_ds = gx / 131.0;

  // Complementary filter
  angle = ALPHA * (angle + gyro_ds * dt) + (1.0 - ALPHA) * accAngle;

  // Safety cutoff
  if (abs(angle) > FALL_ANGLE) {
    motorsStop();
    integral  = 0.0;
    prevError = 0.0;
    Serial.print("FALLEN! angle=");
    Serial.println(angle);
    delay(500);
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    ay_g = ay / 16384.0;
    az_g = az / 16384.0;
    angle = atan2(ay_g, az_g) * 180.0 / PI;
    lastTime = millis();
    return;
  }

  // PID
  float error = SETPOINT - angle;
  integral += error * dt;
  integral  = constrain(integral, -INT_LIMIT, INT_LIMIT);
  float derivative = (error - prevError) / dt;
  prevError = error;

  float output = Kp * error + Ki * integral + Kd * derivative;
  output = constrain(output, -MAX_OUTPUT, MAX_OUTPUT);

  motorsSet(output);

  // Log every 0.5s
  static unsigned long logTimer = 0;
  if (now - logTimer >= 500) {
    logTimer = now;
    Serial.print("angle="); Serial.print(angle, 2);
    Serial.print("  output="); Serial.print(output, 1);
    Serial.print("  integral="); Serial.println(integral, 2);
  }
}
