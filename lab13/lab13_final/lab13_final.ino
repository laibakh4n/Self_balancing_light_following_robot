/*
 * Self-Balancing Robot with Light Following — ESP32-S3
 * Lab 13 CEP Part 2 | UET Lahore
 *
 * Based on:
 *   - Your working Lab 12 balance code (pins, MPU6050, PID values)
 *   - Friend's light following logic (LDR reading, MIMO mixing)
 *
 * Hardware:
 *   ESP32-S3 + TB6612FNG + MPU6050 + 2x LDR modules
 *
 * Pin Map:
 *   I2C SDA  → GPIO21      I2C SCL  → GPIO47
 *   PWMA     → GPIO11      AIN1     → GPIO12
 *   AIN2     → GPIO13      PWMB     → GPIO14
 *   BIN1     → GPIO10      BIN2     → GPIO9
 *   STBY     → GPIO4
 *   LDR Left → GPIO5       LDR Right → GPIO6
 */

#include <Wire.h>
#include <MPU6050.h>

// ─────────────────────────────────────────────
// MPU6050 I2C PINS — from your Lab 12
// ─────────────────────────────────────────────
#define I2C_SDA   21
#define I2C_SCL   47

// ─────────────────────────────────────────────
// TB6612FNG PINS — from your Lab 12
// ─────────────────────────────────────────────
#define PIN_PWMA  11
#define PIN_AIN1  12
#define PIN_AIN2  13
#define PIN_PWMB  14
#define PIN_BIN1  10
#define PIN_BIN2   9
#define PIN_STBY   4

// ─────────────────────────────────────────────
// LDR PINS — from your connections image
// ─────────────────────────────────────────────
#define LDR_LEFT_PIN   5
#define LDR_RIGHT_PIN  6

// ─────────────────────────────────────────────
// PWM SETTINGS — from your Lab 12
// ─────────────────────────────────────────────
#define PWM_FREQ        20000
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PWM_MIN         120

float Kp = 10.0;    // was 14.0
float Ki = 0.05;    // was 1.0 — this is the biggest fix
float Kd = 3.5;     // was 2.60 — slightly more damping

#define SETPOINT      -6.0
#define MAX_OUTPUT    400.0
#define INT_LIMIT     50.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define INNER_MS      5        // 200 Hz — same as your Lab 12

// ─────────────────────────────────────────────
// OUTER LOOP — LIGHT FOLLOWING PID
// Friend's logic with conservative gains
// ─────────────────────────────────────────────
float Kp_L = 0.5;
float Ki_L = 0.09;
float Kd_L = 0.05;

#define OUTER_MS          100    // 10 Hz — same as friend's code
#define LIGHT_DEADBAND    100    // from friend's code — ignore small differences
#define MAX_DIR           50.0    // from friend's code — conservative turning

// ─────────────────────────────────────────────
// GLOBALS — BALANCE (from your Lab 12)
// ─────────────────────────────────────────────
MPU6050 mpu;
float angle     = 0.0;
float integral  = 0.0;
float prevError = 0.0;
bool  mpuOK     = false;
unsigned long lastInner = 0;

// ─────────────────────────────────────────────
// GLOBALS — LIGHT FOLLOWING (from friend's code)
// ─────────────────────────────────────────────
int   ldrLeft       = 0;
int   ldrRight      = 0;
float e_light       = 0;
float e_light_prev  = 0;
float I_light       = 0;
float u_dir         = 0;
unsigned long lastOuter = 0;

// ─────────────────────────────────────────────
// LOGGING
// ─────────────────────────────────────────────
unsigned long lastLog = 0;

// ═════════════════════════════════════════════
// MOTOR FUNCTIONS
// Per-motor control for MIMO (combines both codes)
// ═════════════════════════════════════════════
void motorsStop() {
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void setMotorLeft(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;

  if (u > 0) {
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);
  } else if (u < 0) {
    digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, HIGH);
  } else {
    digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);
    pwm = 0;
  }
  ledcWrite(PIN_PWMA, pwm);
}

void setMotorRight(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;

  if (u > 0) {
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);
  } else if (u < 0) {
    digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH);
  } else {
    digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);
    pwm = 0;
  }
  ledcWrite(PIN_PWMB, pwm);
}

// ═════════════════════════════════════════════
// SETUP — combines both setups
// ═════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("==================================");
  Serial.println("Lab 13 — Balance + Light Following");
  Serial.println("==================================");

  // I2C + MPU6050 — exactly from your Lab 12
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

  // Motor pins — from your Lab 12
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

  // LDR — analog input, no pinMode needed
  Serial.println("LDR sensors ready — Left=GPIO5, Right=GPIO6");

  // Seed angle — exactly from your Lab 12
  if (mpuOK) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float ax_g = ax / 16384.0;
    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;

    Serial.print("Angle ax/az = ");
    Serial.println(atan2(ax_g, az_g) * 180.0 / PI);
    Serial.print("Angle ay/az = ");
    Serial.println(atan2(ay_g, az_g) * 180.0 / PI);
    Serial.print("Angle ax/ay = ");
    Serial.println(atan2(ax_g, ay_g) * 180.0 / PI);

    angle = atan2(ay_g, az_g) * 180.0 / PI;
    Serial.print("Initial angle (ay/az): ");
    Serial.println(angle);
  }

  lastInner = millis();
  lastOuter = millis();
  Serial.println("Control loops starting...");
}

// ═════════════════════════════════════════════
// MAIN LOOP
// ═════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  // ── INNER LOOP: 200 Hz — your Lab 12 logic ──
  if (now - lastInner >= INNER_MS) {
    float dt = (now - lastInner) / 1000.0;
    lastInner = now;

    if (!mpuOK) {
      mpu.initialize();
      if (mpu.testConnection()) {
        Serial.println("MPU6050 reconnected!");
        mpuOK = true;
      } else {
        Serial.println("Still waiting for MPU6050...");
        delay(1000);
        return;
      }
    }

    // Read IMU — exactly from your Lab 12
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;
    float gyro_ds = gx / 131.0;

    float accAngle = atan2(ay_g, az_g) * 180.0 / PI;
    angle = ALPHA * (angle + gyro_ds * dt) + (1.0 - ALPHA) * accAngle;

    // Safety cutoff — from your Lab 12
    if (abs(angle) > FALL_ANGLE) {
      motorsStop();
      integral      = 0.0;
      prevError     = 0.0;
      u_dir         = 0.0;
      I_light       = 0.0;
      Serial.print("FALLEN! angle=");
      Serial.println(angle);
      delay(500);
      mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
      ay_g  = ay / 16384.0;
      az_g  = az / 16384.0;
      angle = atan2(ay_g, az_g) * 180.0 / PI;
      lastInner = millis();
      lastOuter = millis();
      return;
    }

    // Balance PID — exactly from your Lab 12
    
    // Shift setpoint forward when light detected ahead
    float dynamicSetpoint = SETPOINT;
    if (abs(e_light) < LIGHT_DEADBAND) {
    // Light roughly ahead — lean forward slightly
    dynamicSetpoint = SETPOINT + 1.5;
    }
    float error = dynamicSetpoint - angle;


    integral += error * dt;
    integral  = constrain(integral, -INT_LIMIT, INT_LIMIT);
    float derivative = (error - prevError) / dt;
    prevError = error;

    float u_bal = Kp * error + Ki * integral + Kd * derivative;
    u_bal = constrain(u_bal, -MAX_OUTPUT, MAX_OUTPUT);

    // MIMO mixing — from friend's code logic
    // u_left  = u_bal + u_dir
    // u_right = u_bal - u_dir
    float cmdLeft  = u_bal + u_dir;
    float cmdRight = u_bal - u_dir;

    cmdLeft  = constrain(cmdLeft,  -MAX_OUTPUT, MAX_OUTPUT);
    cmdRight = constrain(cmdRight, -MAX_OUTPUT, MAX_OUTPUT);

    setMotorLeft(cmdLeft);
    setMotorRight(cmdRight);

    // Log every 500ms
    if (now - lastLog >= 500) {
      lastLog = now;
      Serial.print("Angle=");   Serial.print(angle, 2);
      Serial.print("  Bal=");   Serial.print(u_bal, 1);
      Serial.print("  uDir=");  Serial.print(u_dir, 2);
      Serial.print("  L=");     Serial.print(cmdLeft, 1);
      Serial.print("  R=");     Serial.print(cmdRight, 1);
      Serial.print("  LDR_L="); Serial.print(ldrLeft);
      Serial.print("  LDR_R="); Serial.print(ldrRight);
      Serial.print("  eL=");    Serial.println(e_light, 1);
    }
  }

  // ── OUTER LOOP: 10 Hz — friend's light logic ──
  if (now - lastOuter >= OUTER_MS) {
    lastOuter = now;

    // Read LDR sensors
    ldrLeft  = analogRead(LDR_LEFT_PIN);
    ldrRight = analogRead(LDR_RIGHT_PIN);

    // Light error — friend's formula
    e_light = (float)(ldrLeft - ldrRight);

    // 3-sample moving average filter — from friend's code
    static float e_buf[3] = {0, 0, 0};
    e_buf[2] = e_buf[1];
    e_buf[1] = e_buf[0];
    e_buf[0] = e_light;
    e_light  = (e_buf[0] + e_buf[1] + e_buf[2]) / 3.0;

    // Deadband — from friend's code
    if (abs(e_light) < LIGHT_DEADBAND) {
      e_light = 0.0;
      I_light = 0.0;   // reset integral in deadband
    }

    // Light PID — friend's logic
    const float dt_light = 0.1;
    float P_L  = Kp_L * e_light;
    I_light   += Ki_L * e_light * dt_light;
    I_light    = constrain(I_light, -20.0, 20.0);
    float D_L  = Kd_L * (e_light - e_light_prev) / dt_light;
    e_light_prev = e_light;

    u_dir = constrain(P_L + I_light + D_L, -MAX_DIR, MAX_DIR);
  }
}