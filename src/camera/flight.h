#pragma once
// Self-leveling quadcopter control: MPU6050 + Xbox controller + 4 PWM motors.
// Include this in main.cpp AFTER `xboxController` is defined.
//
// CONTROLS
//   Start button      arm (only with LT released and drone roughly level)
//   B / Select / Xbox disarm
//   Left trigger      throttle
//   Right stick       tilt (forward/back = pitch, left/right = roll)
//   Left stick L/R    yaw
//
// MOUNTING: MPU6050 flat, chip X axis pointing to the FRONT, Y axis to the LEFT,
// Z up (right-handed). If a different orientation is used, change the sign/axis
// lines marked "ORIENTATION" below.
//
// MOTOR LAYOUT (top view, front is up):
//      FL(0)  FR(1)          FL and RR spin clockwise
//        \    /              FR and RL spin counter-clockwise
//        /    \
//      RL(3)  RR(2)

#include <Arduino.h>
#include <Wire.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

extern XboxSeriesXControllerESP32_asukiaaa::Core xboxController;

// ---------------- Pins ----------------
// Order matters: FL, FR, RR, RL
static const int MOTOR_PINS[4] = {14, 21, 38, 39};
// GPIO 1/2 are free on the Freenove board; the camera uses 4/5 for its own SCCB bus.
static const int IMU_SDA = 1;
static const int IMU_SCL = 2;

// ---------------- Tuning (start low, raise slowly) ----------------
static const float MAX_TILT_DEG     = 20.0f;   // stick-full tilt target
static const float MAX_YAW_RATE_DPS = 90.0f;
static const float KP_ANGLE = 2.5f;            // duty counts per degree of error
static const float KD_RATE  = 0.12f;           // duty counts per deg/s of rotation
static const float KP_YAW   = 0.35f;           // duty counts per deg/s of yaw-rate error
static const float MAX_CORRECTION = 70.0f;     // limit on any one correction (0-255 scale)
static const float ALPHA = 0.98f;              // complementary filter: gyro weight
static const int   THROTTLE_IDLE = 20;         // below this, motors are fully off
static const int   THROTTLE_MAX  = 220;        // leave headroom for corrections
static const float STICK_DEADZONE = 0.08f;
static const float CRASH_ANGLE_DEG = 65.0f;    // beyond this, motors cut and disarm

// Flip these if the stick direction feels backwards
static const float PITCH_STICK_SIGN = 1.0f;
static const float ROLL_STICK_SIGN  = 1.0f;
static const float YAW_STICK_SIGN   = 1.0f;

static const uint32_t LOOP_PERIOD_MS = 4;      // 250 Hz
static const int PWM_FREQ = 20000;             // 20 kHz: above hearing, fine for MOSFETs
static const int PWM_BITS = 8;                 // duty 0-255

// ---------------- State ----------------
static const uint8_t MPU_ADDR = 0x68;
static volatile bool g_armed = false;
static volatile float g_roll = 0, g_pitch = 0;
static volatile int g_throttle = 0;
static volatile bool g_imuOk = false;
static float gyroBias[3] = {0, 0, 0};
static int imuFailures = 0;

static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Reads accel (g) and gyro (deg/s) in the chip's own axes. Returns false on I2C failure.
static bool mpuRead(float a[3], float g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;

  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  a[0] = raw[0] / 8192.0f;   // +-4 g
  a[1] = raw[1] / 8192.0f;
  a[2] = raw[2] / 8192.0f;
  g[0] = raw[4] / 65.5f;     // +-500 deg/s (raw[3] is temperature)
  g[1] = raw[5] / 65.5f;
  g[2] = raw[6] / 65.5f;
  return true;
}

static void setMotorDuty(const int duty[4]) {
  for (int i = 0; i < 4; i++) ledcWrite(MOTOR_PINS[i], constrain(duty[i], 0, 255));
}

static void motorsOff() {
  const int z[4] = {0, 0, 0, 0};
  setMotorDuty(z);
}

static float stickNorm(uint16_t v) {
  float x = ((int)v - 32768) / 32768.0f;
  if (fabsf(x) < STICK_DEADZONE) return 0.0f;
  return constrain(x, -1.0f, 1.0f);
}

static void flightTask(void *) {
  float roll = 0, pitch = 0;
  bool first = true;
  bool lastStart = false;
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastMicros = micros();

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_PERIOD_MS));
    uint32_t now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;
    if (dt <= 0 || dt > 0.1f) dt = LOOP_PERIOD_MS * 1e-3f;

    // ---- Failsafe: no controller -> motors off and disarmed ----
    if (!xboxController.isConnected() || xboxController.isWaitingForFirstNotification()) {
      g_armed = false;
      g_throttle = 0;
      motorsOff();
      lastStart = false;
      continue;
    }

    // ---- IMU ----
    float a[3], g[3];
    if (!mpuRead(a, g)) {
      if (++imuFailures > 5) { g_armed = false; g_imuOk = false; motorsOff(); }
      continue;
    }
    imuFailures = 0;
    g_imuOk = true;

    // ORIENTATION: chip X = front, Y = left, Z = up
    float rollAcc  = atan2f(a[1], a[2]) * RAD_TO_DEG;                               // right side down = +
    float pitchAcc = atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG;   // nose up = +
    float rollRate  =  (g[0] - gyroBias[0]);    // right side down = +
    float pitchRate = -(g[1] - gyroBias[1]);    // nose up = +
    float yawRate   = -(g[2] - gyroBias[2]);    // clockwise from above = +

    if (first) { roll = rollAcc; pitch = pitchAcc; first = false; }
    roll  = ALPHA * (roll  + rollRate  * dt) + (1.0f - ALPHA) * rollAcc;
    pitch = ALPHA * (pitch + pitchRate * dt) + (1.0f - ALPHA) * pitchAcc;
    g_roll = roll;
    g_pitch = pitch;

    // ---- Controller input ----
    auto n = xboxController.xboxNotif;
    int lt = n.trigLT;                                   // 0-1023
    int throttle = 0;
    if (lt > 30) throttle = map(lt, 30, 1023, 0, THROTTLE_MAX);
    throttle = constrain(throttle, 0, THROTTLE_MAX);
    g_throttle = throttle;

    // Arm: Start pressed (edge), throttle low, drone roughly level
    bool start = n.btnStart;
    if (start && !lastStart && throttle == 0 &&
        fabsf(roll) < 10.0f && fabsf(pitch) < 10.0f) {
      g_armed = true;
    }
    lastStart = start;

    // Disarm: B, Select or Xbox button
    if (n.btnB || n.btnSelect || n.btnXbox) g_armed = false;

    // Crash cut
    if (fabsf(roll) > CRASH_ANGLE_DEG || fabsf(pitch) > CRASH_ANGLE_DEG) g_armed = false;

    if (!g_armed || throttle < THROTTLE_IDLE) {
      motorsOff();
      continue;
    }

    // ---- Targets ----
    // Right stick up (forward) = nose down = negative pitch. Raw stick Y is assumed
    // to be LOW when pushed up; flip PITCH_STICK_SIGN if it feels reversed.
    float pitchTarget = -(-stickNorm(n.joyRVert)) * PITCH_STICK_SIGN * MAX_TILT_DEG;
    float rollTarget  =  stickNorm(n.joyRHori) * ROLL_STICK_SIGN * MAX_TILT_DEG;
    float yawTarget   =  stickNorm(n.joyLHori) * YAW_STICK_SIGN * MAX_YAW_RATE_DPS;

    // ---- Control: angle P + rate damping ----
    float rollCmd  = KP_ANGLE * (rollTarget  - roll)  - KD_RATE * rollRate;
    float pitchCmd = KP_ANGLE * (pitchTarget - pitch) - KD_RATE * pitchRate;
    float yawCmd   = KP_YAW   * (yawTarget   - yawRate);
    rollCmd  = constrain(rollCmd,  -MAX_CORRECTION, MAX_CORRECTION);
    pitchCmd = constrain(pitchCmd, -MAX_CORRECTION, MAX_CORRECTION);
    yawCmd   = constrain(yawCmd,   -MAX_CORRECTION, MAX_CORRECTION);

    // ---- Mixer ----
    int duty[4];
    duty[0] = throttle + rollCmd + pitchCmd - yawCmd;   // FL
    duty[1] = throttle - rollCmd + pitchCmd + yawCmd;   // FR
    duty[2] = throttle - rollCmd - pitchCmd - yawCmd;   // RR
    duty[3] = throttle + rollCmd - pitchCmd + yawCmd;   // RL
    setMotorDuty(duty);
  }
}

// Call once from setup(), BEFORE camera_init(). Keep the drone still and level.
static void flightSetup() {
  for (int i = 0; i < 4; i++) ledcAttachChannel(MOTOR_PINS[i], PWM_FREQ, PWM_BITS, i);
  motorsOff();

  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);

  mpuWrite(0x6B, 0x00);   // wake up
  delay(100);
  mpuWrite(0x1A, 0x03);   // low-pass filter ~44 Hz
  mpuWrite(0x1B, 0x08);   // gyro +-500 deg/s
  mpuWrite(0x1C, 0x08);   // accel +-4 g

  // Gyro bias calibration (hold still)
  Serial.println("Calibrating gyro, keep the drone still...");
  float sum[3] = {0, 0, 0};
  int good = 0;
  for (int i = 0; i < 500; i++) {
    float a[3], g[3];
    if (mpuRead(a, g)) { sum[0] += g[0]; sum[1] += g[1]; sum[2] += g[2]; good++; }
    delay(3);
  }
  if (good < 400) {
    Serial.println("MPU6050 not responding. Check SDA/SCL wiring and power. Flight disabled.");
    g_imuOk = false;
    return;   // task not started: motors stay off
  }
  for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / good;
  g_imuOk = true;
  Serial.println("Gyro calibrated.");

  xTaskCreatePinnedToCore(flightTask, "flight", 4096, nullptr, 3, nullptr, 1);
}

static bool flightIsArmed() { return g_armed; }

static void flightPrintStatus() {
  Serial.printf("%s imu:%s roll:%.1f pitch:%.1f thr:%d\n",
                g_armed ? "ARMED   " : "disarmed",
                g_imuOk ? "ok" : "FAIL",
                (float)g_roll, (float)g_pitch, (int)g_throttle);
}