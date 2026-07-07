/*
 * Self-Balancing Robot with Light Following — ESP32-S3
 * Lab 13 CEP Part 2 | UET Lahore
 */

#include <Wire.h>
#include <MPU6050.h>

#define I2C_SDA   21
#define I2C_SCL   47

#define PIN_PWMA  11
#define PIN_AIN1  12
#define PIN_AIN2  13
#define PIN_PWMB  14
#define PIN_BIN1  10
#define PIN_BIN2   9
#define PIN_STBY   4

#define LDR_LEFT_PIN   5
#define LDR_RIGHT_PIN  6

#define PWM_FREQ        20000
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PWM_MIN         120

// ── BALANCE PID — your exact Lab 12 working values ──
float Kp = 15.5;
float Ki = 2.5;
float Kd = 3.0;

#define SETPOINT      -6.0
#define MAX_OUTPUT    400.0
#define INT_LIMIT     50.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define INNER_MS      5

// ── LIGHT PID — friend's exact working values ──
float Kp_L = 0.3;
float Ki_L = 0.09;
float Kd_L = 0.003;

#define OUTER_MS        100
#define LIGHT_DEADBAND  200
#define MAX_DIR         30.0

// ── GLOBALS ──
MPU6050 mpu;
float angle     = 0.0;
float integral  = 0.0;
float prevError = 0.0;
bool  mpuOK     = false;
unsigned long lastInner = 0;

int   ldrLeft      = 0;
int   ldrRight     = 0;
float e_light      = 0;
float e_light_prev = 0;
float I_light      = 0;
float u_dir        = 0;
unsigned long lastOuter = 0;
unsigned long lastLog   = 0;

// ── MOTORS ──
void motorsStop() {
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void setMotorLeft(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;
  if      (u > 0) { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);  }
  else if (u < 0) { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, HIGH); }
  else            { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW); pwm = 0; }
  ledcWrite(PIN_PWMA, pwm);
}

void setMotorRight(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;
  if      (u > 0) { digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);  }
  else if (u < 0) { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH); }
  else            { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW); pwm = 0; }
  ledcWrite(PIN_PWMB, pwm);
}

// ── SETUP ──
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("==================================");
  Serial.println("Lab 13 — Balance + Light Following");
  Serial.println("==================================");

  Wire.begin(I2C_SDA, I2C_SCL);
  mpu.initialize();
  delay(500);

  if (mpu.testConnection()) {
    Serial.println("MPU6050 OK");
    mpuOK = true;
  } else {
    Serial.println("MPU6050 FAILED!");
    mpuOK = false;
  }

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RESOLUTION);
  motorsStop();

  if (mpuOK) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;
    angle = atan2(ay_g, az_g) * 180.0 / PI;
    Serial.print("Initial angle: "); Serial.println(angle);
  }

  lastInner = millis();
  lastOuter = millis();
  Serial.println("Control loops starting...");
}

// ── MAIN LOOP ──
void loop() {
  unsigned long now = millis();

  // INNER LOOP 200Hz — balance
  if (now - lastInner >= INNER_MS) {
    float dt = (now - lastInner) / 1000.0;
    lastInner = now;

    if (!mpuOK) {
      mpu.initialize();
      if (mpu.testConnection()) { mpuOK = true; }
      else { delay(1000); return; }
    }

    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    float ay_g    = ay / 16384.0;
    float az_g    = az / 16384.0;
    float gyro_ds = gx / 131.0;

    float accAngle = atan2(ay_g, az_g) * 180.0 / PI;
    angle = ALPHA * (angle + gyro_ds * dt) + (1.0 - ALPHA) * accAngle;

    if (abs(angle) > FALL_ANGLE) {
      motorsStop();
      integral = 0.0; prevError = 0.0;
      u_dir = 0.0; I_light = 0.0;
      Serial.print("FALLEN! angle="); Serial.println(angle);
      delay(500);
      mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
      angle = atan2(ay/16384.0, az/16384.0) * 180.0 / PI;
      lastInner = millis(); lastOuter = millis();
      return;
    }

    // Balance PID — your Lab 12 values
    // Move forward when light detected on both sensors
    float dynamicSetpoint = SETPOINT;
    if (ldrLeft > 200 || ldrRight > 200) {
    // Light detected — lean forward to move toward it
    dynamicSetpoint = SETPOINT + 4.0;
    }
    float error = dynamicSetpoint - angle;

    integral += error * dt;
    integral  = constrain(integral, -INT_LIMIT, INT_LIMIT);
    float derivative = (error - prevError) / dt;
    prevError = error;

    float u_bal = Kp * error + Ki * integral + Kd * derivative;
    u_bal = constrain(u_bal, -MAX_OUTPUT, MAX_OUTPUT);

    // MIMO mixing
    float cmdLeft  = u_bal + u_dir;
    float cmdRight = u_bal - u_dir;
    cmdLeft  = constrain(cmdLeft,  -MAX_OUTPUT, MAX_OUTPUT);
    cmdRight = constrain(cmdRight, -MAX_OUTPUT, MAX_OUTPUT);

    setMotorLeft(cmdLeft);
    setMotorRight(cmdRight);

    if (now - lastLog >= 500) {
      lastLog = now;
      Serial.print("Angle=");   Serial.print(angle, 2);
      Serial.print("  uDir=");  Serial.print(u_dir, 2);
      Serial.print("  LDR_L="); Serial.print(ldrLeft);
      Serial.print("  LDR_R="); Serial.print(ldrRight);
      Serial.print("  eL=");    Serial.println(e_light, 1);
    }
  }

  // OUTER LOOP 10Hz — light following
  if (now - lastOuter >= OUTER_MS) {
    lastOuter = now;

    ldrLeft  = analogRead(LDR_LEFT_PIN);
    ldrRight = analogRead(LDR_RIGHT_PIN);

    e_light = (float)(ldrLeft - ldrRight);

    // 3 sample moving average
    static float e_buf[3] = {0, 0, 0};
    e_buf[2] = e_buf[1]; e_buf[1] = e_buf[0]; e_buf[0] = e_light;
    e_light  = (e_buf[0] + e_buf[1] + e_buf[2]) / 3.0;

    if (abs(e_light) < LIGHT_DEADBAND) {
      e_light = 0.0;
      I_light = 0.0;
    }

    const float dt_light = 0.1;
    float P_L = Kp_L * e_light;
    I_light  += Ki_L * e_light * dt_light;
    I_light   = constrain(I_light, -20.0, 20.0);
    float D_L = Kd_L * (e_light - e_light_prev) / dt_light;
    e_light_prev = e_light;

    u_dir = constrain(P_L + I_light + D_L, -MAX_DIR, MAX_DIR);
  }
}
