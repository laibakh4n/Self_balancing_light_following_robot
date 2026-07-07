/*
 * Self-Balancing Robot with Light Following — ESP32-S3
 * Lab 14 CEP Part 3 | UET Lahore
 * FIXED: 5 second startup delay before disturbance detection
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

// ── BALANCE PID ──
float Kp = 15;
float Ki = 3;
float Kd = 3;

#define SETPOINT      -6.0
#define MAX_OUTPUT    400.0
#define INT_LIMIT     50.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define INNER_MS      5

// ── LIGHT PID ──
float Kp_L = 0.3;
float Ki_L = 0.09;
float Kd_L = 0.003;

#define OUTER_MS        100
#define LIGHT_DEADBAND  200
#define MAX_DIR         30.0

// ── DATA LOGGING ──
#define BUFFER_SIZE            2000
#define DISTURBANCE_THRESHOLD  3.0
#define STARTUP_DELAY_MS       5000   // 5 seconds startup delay

float log_angle[BUFFER_SIZE];
float log_time[BUFFER_SIZE];
int   log_index            = 0;
bool  recording            = false;
bool  data_ready           = false;
bool  startup_done         = false;
unsigned long startup_time    = 0;
unsigned long record_start_ms = 0;
unsigned long lastLogSample   = 0;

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

// ── PRINT LOGGED DATA ──
void printLoggedData() {
  Serial.println("=== DATA START ===");
  Serial.println("time,angle");
  for (int i = 0; i < log_index; i++) {
    Serial.print(log_time[i], 4);
    Serial.print(",");
    Serial.println(log_angle[i], 4);
  }
  Serial.println("=== DATA END ===");
  Serial.print("Total samples: ");
  Serial.println(log_index);
}

// ── SETUP ──
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("==================================");
  Serial.println("Lab 14 — Balance + Data Logging");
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

  lastInner    = millis();
  lastOuter    = millis();
  startup_time = millis();

  Serial.println("Stabilizing for 5 seconds — do NOT push yet...");
}

// ── MAIN LOOP ──
void loop() {
  unsigned long now = millis();

  // ── INNER LOOP 200Hz — balance ──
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

    // ── FALL DETECTION ──
    if (abs(angle) > FALL_ANGLE) {
      motorsStop();
      integral  = 0.0; prevError = 0.0;
      u_dir     = 0.0; I_light   = 0.0;
      recording = false;
      Serial.print("FALLEN! angle="); Serial.println(angle);
      if (data_ready) {
        Serial.println("Data saved. Type p + Enter to print.");
      }
      delay(500);
      mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
      angle = atan2(ay/16384.0, az/16384.0) * 180.0 / PI;
      lastInner = millis(); lastOuter = millis();
      return;
    }

    // ── STARTUP DELAY CHECK ──
    if (!startup_done) {
      if (now - startup_time >= STARTUP_DELAY_MS) {
        startup_done = true;
        Serial.println("==================================");
        Serial.println("Ready! Push robot firmly to record.");
        Serial.print("Threshold = SETPOINT +/- ");
        Serial.print(DISTURBANCE_THRESHOLD);
        Serial.println(" degrees");
        Serial.println("==================================");
      }
    }

    // ── DISTURBANCE DETECTION (only after startup delay) ──
    if (startup_done
        && abs(angle - SETPOINT) > DISTURBANCE_THRESHOLD
        && !recording
        && !data_ready) {
      recording       = true;
      log_index       = 0;
      record_start_ms = now;
      lastLogSample   = now;
      Serial.println(">> Disturbance detected! Recording...");
      Serial.print(">> Trigger angle = "); Serial.println(angle);
    }

    // ── DATA LOGGING every 10ms ──
    if (recording && log_index < BUFFER_SIZE && (now - lastLogSample >= 10)) {
      lastLogSample        = now;
      log_time[log_index]  = (now - record_start_ms) / 1000.0;
      log_angle[log_index] = angle;
      log_index++;

      if (log_index % 500 == 0) {
        Serial.print(">> Logged "); Serial.print(log_index);
        Serial.println(" samples...");
      }

      if (log_index >= BUFFER_SIZE) {
        recording  = false;
        data_ready = true;
        Serial.println("=====================================");
        Serial.println(">> Recording complete!");
        Serial.println(">> PUT ROBOT DOWN safely.");
        Serial.println(">> Then type  p  + Enter to print.");
        Serial.println("=====================================");
      }
    }

    // ── BALANCE PID ──
    float error = SETPOINT - angle;
    integral += error * dt;
    integral  = constrain(integral, -INT_LIMIT, INT_LIMIT);
    float derivative = (error - prevError) / dt;
    prevError = error;

    float u_bal = Kp * error + Ki * integral + Kd * derivative;
    u_bal = constrain(u_bal, -MAX_OUTPUT, MAX_OUTPUT);

    float cmdLeft  = constrain(u_bal + u_dir, -MAX_OUTPUT, MAX_OUTPUT);
    float cmdRight = constrain(u_bal - u_dir, -MAX_OUTPUT, MAX_OUTPUT);

    setMotorLeft(cmdLeft);
    setMotorRight(cmdRight);

    // ── STATUS PRINT ──
    if (now - lastLog >= 200) {
      lastLog = now;
      if (!startup_done) {
        int remaining = (STARTUP_DELAY_MS - (now - startup_time)) / 1000;
        Serial.print("Stabilizing... ");
        Serial.print(remaining + 1);
        Serial.println("s remaining");
      } else if (!recording && !data_ready) {
        Serial.print("Angle="); Serial.print(angle, 2);
        Serial.print("  | Push > ");
        Serial.print(DISTURBANCE_THRESHOLD);
        Serial.println(" deg from setpoint to record");
      }
    }
  }

  // ── OUTER LOOP 10Hz — light following ──
  if (now - lastOuter >= OUTER_MS) {
    lastOuter = now;

    ldrLeft  = analogRead(LDR_LEFT_PIN);
    ldrRight = analogRead(LDR_RIGHT_PIN);

    e_light = (float)(ldrLeft - ldrRight);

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

  // ── PRINT DATA ON COMMAND ──
// ── PRINT OR RESET ON COMMAND ──
if (Serial.available() > 0) {
    char c = Serial.read();

    // Print data
    if (c == 'p' && data_ready) {
      Serial.println("Printing data...");
      printLoggedData();
    }

    // Reset for new recording
    if (c == 'r') {
      recording     = false;
      data_ready    = false;
      startup_done  = false;
      log_index     = 0;
      integral      = 0.0;
      prevError     = 0.0;
      startup_time  = millis();
      Serial.println("==================================");
      Serial.println("RESET! Stabilizing 5 seconds...");
      Serial.println("==================================");
    }
  }
}