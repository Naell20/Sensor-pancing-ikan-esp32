/*
  ESP32 + SparkFun LSM6DSO + Madgwick (embedded)
  - Warmup 10s while continuing to read & print sensor values
  - Then performs gyro bias calibration (prints progress)
  - Applies bias and runs Madgwick fusion continuously
  - Always logs raw sensor values and orientation so Serial never "stops"
*/

#include "SparkFunLSM6DSO.h"
#include "Wire.h"
#include <math.h>

LSM6DSO myIMU;

// pins
const int accelInt = 2;
const int gyroInt  = 3;
const int ZERO_BUTTON_PIN = 25;

// Madgwick params
float beta = 0.05f; // tune as needed

// quaternion state
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

unsigned long lastMicros = 0;
unsigned long startTime = 0;

// gyro bias
float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;
bool calibrationDone = false;

// zero orientation (optional)
float zeroRoll = 0, zeroPitch = 0, zeroYaw = 0;
bool zeroInitialized = false;

// printing timing
unsigned long lastPrintMs = 0;
const unsigned long PRINT_INTERVAL_MS = 100; // prints raw + orientation at this rate

// forward declarations
void MadgwickUpdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt);
void quaternionToEuler(float &roll, float &pitch, float &yaw);
float wrap360(float ang);
void performGyroCalibration();
void resetZeroNow();
void handleSerialCommands();

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(accelInt, INPUT);
  pinMode(gyroInt, INPUT);
  pinMode(ZERO_BUTTON_PIN, INPUT_PULLUP);

  Wire.begin();
  if (!myIMU.begin()) {
    Serial.println("Could not connect to IMU. Halting.");
    while (1) delay(1000);
  }

  if (myIMU.initialize(HARD_INT_SETTINGS))
    Serial.println("IMU settings loaded.");

  Serial.println("\nBoot: warming up for 10s. Keep the sensor still if possible.");
  startTime = millis();
  lastMicros = micros();
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  // read raw sensors always
  float ax = myIMU.readFloatAccelX();
  float ay = myIMU.readFloatAccelY();
  float az = myIMU.readFloatAccelZ();

  float gx = myIMU.readFloatGyroX(); // deg/s
  float gy = myIMU.readFloatGyroY();
  float gz = myIMU.readFloatGyroZ();

  // compute dt (s) for Madgwick integration
  float dt = (nowUs - lastMicros) * 1e-6f;
  if (dt <= 0.0f) dt = 0.001f;
  if (dt > 0.1f) dt = 0.01f;
  lastMicros = nowUs;

  // apply bias only after calibration
  float gx_cal = gx, gy_cal = gy, gz_cal = gz;
  if (calibrationDone) {
    gx_cal -= gx_bias;
    gy_cal -= gy_bias;
    gz_cal -= gz_bias;
  }

  // convert gyro to rad/s for Madgwick
  MadgwickUpdateIMU(gx_cal * (M_PI / 180.0f),
                    gy_cal * (M_PI / 180.0f),
                    gz_cal * (M_PI / 180.0f),
                    ax, ay, az, dt);

  // allow serial commands and zero button
  handleSerialCommands();
  if (digitalRead(ZERO_BUTTON_PIN) == LOW) {
    delay(40);
    if (digitalRead(ZERO_BUTTON_PIN) == LOW) {
      resetZeroNow();
      while (digitalRead(ZERO_BUTTON_PIN) == LOW) delay(10);
    }
  }

  // If warmup time passed and calibration not yet started, run it now.
  if (!calibrationDone && (nowMs - startTime > 10000UL)) {
    performGyroCalibration();
  }

  // print raw sensor + orientation periodically (always)
  if (nowMs - lastPrintMs >= PRINT_INTERVAL_MS) {
    float roll, pitch, yaw;
    quaternionToEuler(roll, pitch, yaw);

    // relative to zero if set
    float r_rel = wrap360(roll - zeroRoll);
    float p_rel = wrap360(pitch - zeroPitch);
    float y_rel = wrap360(yaw - zeroYaw);

    // Print: timestamp, raw accel, raw gyro (deg/s), calibrated gyro, orientation
    // Serial.print("t=");
    // Serial.print(nowMs);
    // Serial.print(" ms  |  Accel(g): ");
    // Serial.print(ax, 3); Serial.print(", ");
    // Serial.print(ay, 3); Serial.print(", ");
    // Serial.print(az, 3);

    // Serial.print("  |  Gyro(deg/s): ");
    // Serial.print(gx, 3); Serial.print(", ");
    // Serial.print(gy, 3); Serial.print(", ");
    // Serial.print(gz, 3);

    Serial.print("  |  RPY(deg): ");
    Serial.print(r_rel, 2); Serial.print(", ");
    Serial.print(p_rel, 2); Serial.print(", ");
    Serial.print(y_rel, 2);

    if (calibrationDone) {
      Serial.print("  |  GyroCal(deg/s): ");
      Serial.print(gx_cal, 3); Serial.print(", ");
      Serial.print(gy_cal, 3); Serial.print(", ");
      Serial.print(gz_cal, 3);
    } else {
      Serial.print("  |  GyroCal: (not ready)");
    }


    if (!calibrationDone) Serial.print("  [WARMUP/CALIBRATION PENDING]");
    Serial.println();

    lastPrintMs = nowMs;
  }
}

/* ---------------------------
   Calibration routine
   - averages gyro for a few seconds while still printing sensor values
   - prints progress
   --------------------------- */
void performGyroCalibration() {
  Serial.println("\n*** Starting gyro bias calibration (keep sensor still) ***");

  const int samples = 800; // ~3-4s depending on sample delay
  float sumX = 0, sumY = 0, sumZ = 0;

  for (int i = 0; i < samples; i++) {
    float gx = myIMU.readFloatGyroX();
    float gy = myIMU.readFloatGyroY();
    float gz = myIMU.readFloatGyroZ();

    sumX += gx;
    sumY += gy;
    sumZ += gz;

    // print progress at intervals while calibrating
    if (i % 200 == 0) {
      Serial.print("Calibrating... ");
      Serial.print((i * 100) / samples);
      Serial.println("%");
    }

    // continue to run Madgwick a little so orientation keeps updating
    float ax = myIMU.readFloatAccelX();
    float ay = myIMU.readFloatAccelY();
    float az = myIMU.readFloatAccelZ();

    unsigned long t0 = micros();
    float dt = (micros() - lastMicros) * 1e-6f;
    if (dt <= 0) dt = 0.001f;
    if (dt > 0.1f) dt = 0.01f;
    lastMicros = micros();

    MadgwickUpdateIMU((gx - gx_bias) * (M_PI / 180.0f),
                      (gy - gy_bias) * (M_PI / 180.0f),
                      (gz - gz_bias) * (M_PI / 180.0f),
                      ax, ay, az, dt);

    // small sleep to avoid hogging CPU but keep reading frequent
    delay(3);
  }

  gx_bias = sumX / samples;
  gy_bias = sumY / samples;
  gz_bias = sumZ / samples;

  calibrationDone = true;

  Serial.println("Gyro calibration complete:");
  Serial.print(" gx_bias = "); Serial.println(gx_bias, 6);
  Serial.print(" gy_bias = "); Serial.println(gy_bias, 6);
  Serial.print(" gz_bias = "); Serial.println(gz_bias, 6);
  Serial.println("*** Calibration finished. Streaming continues. ***\n");

  // Establish zero orientation after calibration stabilization
  // Run filter for ~500 ms to stabilize
  unsigned long tStart = millis();
  while (millis() - tStart < 500) {
    float ax = myIMU.readFloatAccelX();
    float ay = myIMU.readFloatAccelY();
    float az = myIMU.readFloatAccelZ();
    float gx = myIMU.readFloatGyroX() - gx_bias;
    float gy = myIMU.readFloatGyroY() - gy_bias;
    float gz = myIMU.readFloatGyroZ() - gz_bias;

    unsigned long t0 = micros();
    float dt = (micros() - lastMicros) * 1e-6f;
    if (dt <= 0) dt = 0.001f;
    if (dt > 0.1f) dt = 0.01f;
    lastMicros = micros();

    MadgwickUpdateIMU(gx * (M_PI / 180.0f),
                      gy * (M_PI / 180.0f),
                      gz * (M_PI / 180.0f),
                      ax, ay, az, dt);
    delay(5);
  }

  // set zero orientation
  float r, p, y;
  quaternionToEuler(r, p, y);
  zeroRoll = r; zeroPitch = p; zeroYaw = y;
  zeroInitialized = true;
  Serial.print("Zero orientation set to R:"); Serial.print(zeroRoll,2);
  Serial.print(" P:"); Serial.print(zeroPitch,2);
  Serial.print(" Y:"); Serial.println(zeroYaw,2);
}

/* ---------------------------
   Zero reset and serial handling
   --------------------------- */
void resetZeroNow() {
  float r, p, y;
  quaternionToEuler(r, p, y);
  zeroRoll = r; zeroPitch = p; zeroYaw = y;
  Serial.println("Zero reset now.");
  Serial.print("Zero R:"); Serial.print(zeroRoll,2);
  Serial.print(" P:"); Serial.print(zeroPitch,2);
  Serial.print(" Y:"); Serial.println(zeroYaw,2);
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') resetZeroNow();
    if (c == 'c' || c == 'C') {
      // force recalibration if requested by user
      calibrationDone = false;
      Serial.println("User requested recalibration. Will run after 10s warmup.");
      startTime = millis(); // restart warmup timer
    }
  }
}

/* ---------------------------
   Angle helpers
   --------------------------- */
float wrap360(float ang) {
  while (ang < 0.0f) ang += 360.0f;
  while (ang >= 360.0f) ang -= 360.0f;
  return ang;
}

/* ---------------------------
   Quaternion -> Euler (deg, 0..360)
   --------------------------- */
void quaternionToEuler(float &roll, float &pitch, float &yaw) {
  float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
  float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
  roll = atan2f(sinr_cosp, cosr_cosp) * 180.0f / M_PI;

  float sinp = 2.0f * (q0 * q2 - q3 * q1);
  if (fabsf(sinp) >= 1.0f)
    pitch = copysignf(90.0f, sinp);
  else
    pitch = asinf(sinp) * 180.0f / M_PI;

  float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
  float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
  yaw = atan2f(siny_cosp, cosy_cosp) * 180.0f / M_PI;

  roll = wrap360(roll);
  pitch = wrap360(pitch);
  yaw = wrap360(yaw);
}

/* ---------------------------
   Embedded Madgwick IMU update
   gx,gy,gz in rad/s
   ax,ay,az in g (must be normalized inside)
   --------------------------- */
void MadgwickUpdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float q0l = q0, q1l = q1, q2l = q2, q3l = q3;

  // normalize accel measurement
  float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm == 0.0f) return;
  ax /= norm; ay /= norm; az /= norm;

  float _2q0 = 2.0f * q0l;
  float _2q1 = 2.0f * q1l;
  float _2q2 = 2.0f * q2l;
  float _2q3 = 2.0f * q3l;
  float _4q0 = 4.0f * q0l;
  float _4q1 = 4.0f * q1l;
  float _4q2 = 4.0f * q2l;
  float _8q1 = 8.0f * q1l;
  float _8q2 = 8.0f * q2l;
  float q0q0 = q0l * q0l;
  float q1q1 = q1l * q1l;
  float q2q2 = q2l * q2l;
  float q3q3 = q3l * q3l;

  float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
  float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1l - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
  float s2 = 4.0f * q0q0 * q2l + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
  float s3 = 4.0f * q1q1 * q3l - _2q1 * ax + 4.0f * q2q2 * q3l - _2q2 * ay;

  norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
  if (norm == 0.0f) return;
  s0 /= norm; s1 /= norm; s2 /= norm; s3 /= norm;

  float qDot0 = 0.5f * (-q1l * gx - q2l * gy - q3l * gz) - beta * s0;
  float qDot1 = 0.5f * ( q0l * gx + q2l * gz - q3l * gy) - beta * s1;
  float qDot2 = 0.5f * ( q0l * gy - q1l * gz + q3l * gx) - beta * s2;
  float qDot3 = 0.5f * ( q0l * gz + q1l * gy - q2l * gx) - beta * s3;

  q0l += qDot0 * dt;
  q1l += qDot1 * dt;
  q2l += qDot2 * dt;
  q3l += qDot3 * dt;

  norm = sqrtf(q0l * q0l + q1l * q1l + q2l * q2l + q3l * q3l);
  if (norm == 0.0f) return;
  q0 = q0l / norm;
  q1 = q1l / norm;
  q2 = q2l / norm;
  q3 = q3l / norm;
}
