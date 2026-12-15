#include "sensors.h"

#include <Wire.h>
#include <math.h>

#include "pins.h"

int readAdcAveraged(int pin, int samples) {
  long sum = 0;
  for (int i = 0; i < samples; ++i) sum += analogRead(pin);
  return static_cast<int>(sum / samples);
}

// ------------------------------------------------------------------- FSR
void ForceSensor::begin() {
  if (!FSR_ENABLED) return;
  analogReadResolution(12);
  pinMode(PIN_FSR, INPUT);
}

void ForceSensor::update(float dt) {
  if (!FSR_ENABLED) return;
  const float raw = readAdcAveraged(PIN_FSR, 8) / 4095.0f;
  value_ += lowpassFactor(dt, FSR_FILTER_HZ) * (raw - value_);
}

// --------------------------------------------------------------- MPU6050
namespace {
constexpr uint8_t MPU_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_CONFIG = 0x1A;
constexpr uint8_t MPU_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;
constexpr float ACCEL_LSB_PER_G = 16384.0f;  // +/- 2 g
constexpr float GYRO_LSB_PER_DPS = 131.0f;   // +/- 250 deg/s
}  // namespace

void Imu::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDR_MPU6050);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool Imu::begin() {
  Wire.beginTransmission(ADDR_MPU6050);
  if (Wire.endTransmission() != 0) return false;
  writeReg(MPU_PWR_MGMT_1, 0x00);    // wake up, internal clock
  writeReg(MPU_CONFIG, 0x03);        // digital low-pass ~44 Hz
  writeReg(MPU_GYRO_CONFIG, 0x00);   // +/- 250 deg/s
  writeReg(MPU_ACCEL_CONFIG, 0x00);  // +/- 2 g
  delay(50);
  present_ = true;
  return true;
}

bool Imu::read(float a[3], float g[3]) {
  Wire.beginTransmission(ADDR_MPU6050);
  Wire.write(MPU_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<uint8_t>(ADDR_MPU6050), static_cast<uint8_t>(14)) != 14) {
    return false;
  }
  int16_t raw[7];
  for (int i = 0; i < 7; ++i) {
    const uint8_t hi = Wire.read();
    const uint8_t lo = Wire.read();
    raw[i] = static_cast<int16_t>((hi << 8) | lo);
  }
  for (int i = 0; i < 3; ++i) {
    a[i] = raw[i] / ACCEL_LSB_PER_G;
    g[i] = raw[4 + i] / GYRO_LSB_PER_DPS - gyro_bias_[i];  // raw[3] is temperature
  }
  return true;
}

void Imu::calibrateGyro(int samples) {
  if (!present_) return;
  float sum[3] = {};
  float a[3], g[3];
  int n = 0;
  for (int i = 0; i < samples; ++i) {
    if (read(a, g)) {
      for (int k = 0; k < 3; ++k) sum[k] += g[k];
      ++n;
    }
    delay(2);
  }
  if (n == 0) return;
  for (int k = 0; k < 3; ++k) gyro_bias_[k] += sum[k] / n;
}

void Imu::update(float dt) {
  if (!present_) return;
  float a[3], g[3];
  if (!read(a, g)) return;

  // Jaws along +X, Z up when level. Tilting the jaws up by t makes the
  // accelerometer read +sin(t) on X, and is a rotation about -Y.
  const float accel_pitch =
      atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 180.0f / static_cast<float>(M_PI);
  const float rate = -g[1];
  const float measured_pitch = IMU_PITCH_SIGN * accel_pitch - IMU_PITCH_OFFSET_DEG;
  if (!started_) {
    pitch_ = measured_pitch;
    for (int k = 0; k < 3; ++k) accel_lp_[k] = a[k];
    started_ = true;
    return;
  }
  // Complementary filter: the gyro is smooth but drifts, the accelerometer
  // does not drift but is noisy and disturbed by motion.
  pitch_ = IMU_COMPLEMENTARY_ALPHA * (pitch_ + IMU_PITCH_SIGN * rate * dt) +
           (1.0f - IMU_COMPLEMENTARY_ALPHA) * measured_pitch;

  // Vibration: size of the fast part of the acceleration (signal minus its
  // 2 Hz low-pass), kept as a peak that decays over about half a second.
  const float k = lowpassFactor(dt, 2.0f);
  float fast2 = 0.0f;
  for (int i = 0; i < 3; ++i) {
    accel_lp_[i] += k * (a[i] - accel_lp_[i]);
    const float d = a[i] - accel_lp_[i];
    fast2 += d * d;
  }
  const float fast = sqrtf(fast2);
  vibration_ = fmaxf(fast, vibration_ * expf(-dt / 0.5f));
}

// --------------------------------------------------------------- VL53L0X
bool RangeSensor::begin() {
  tof_.setBus(&Wire);
  tof_.setTimeout(50);
  Wire.beginTransmission(ADDR_VL53L0X);
  if (Wire.endTransmission() != 0) return false;
  if (!tof_.init()) return false;
  tof_.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  tof_.startContinuous();
  present_ = true;
  return true;
}

void RangeSensor::poll() {
  if (!present_) return;
  // Same steps as VL53L0X::readRangeContinuousMillimeters(), without waiting.
  if ((tof_.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;
  const uint16_t mm = tof_.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof_.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  distance_mm_ = (mm >= TOF_MAX_RANGE_MM) ? INFINITY : static_cast<float>(mm);
}

// --------------------------------------------------------- joint feedback
void JointFeedback::begin() {
  analogReadResolution(12);
  for (int j = 0; j < NUM_JOINTS; ++j) {
    measured_[j] = NAN;
    pid_[j].setGains(JOINT_PID);
    if (has(j)) pinMode(PIN_FEEDBACK[j], INPUT);
  }
}

bool JointFeedback::any() const {
  for (int j = 0; j < NUM_JOINTS; ++j) {
    if (has(j)) return true;
  }
  return false;
}

void JointFeedback::read(float dt) {
  for (int j = 0; j < NUM_JOINTS; ++j) {
    if (!has(j)) continue;
    const JointConfig& c = JOINTS[j];
    const int adc = readAdcAveraged(PIN_FEEDBACK[j], 4);
    const float deg = (adc - c.adc_at_0) * 180.0f / (c.adc_at_180 - c.adc_at_0);
    if (isnan(measured_[j])) {
      measured_[j] = deg;
    } else {
      measured_[j] += lowpassFactor(dt, FEEDBACK_FILTER_HZ) * (deg - measured_[j]);
    }
  }
}

float JointFeedback::correct(int joint, float setpoint, float velocity, float dt) {
  // The gripper's position is owned by the force loop: never push it harder.
  if (!has(joint) || joint == GRIPPER || isnan(measured_[joint])) return setpoint;

  const float error = setpoint - measured_[joint];
  // Inside the dead band the pot noise is bigger than the error: treat as 0.
  const float measurement = fabsf(error) < JOINT_DEADBAND_DEG ? setpoint : measured_[joint];
  const bool settled = fabsf(velocity) < JOINT_SETTLED_DEG_S;
  const float correction = pid_[joint].update(setpoint, measurement, dt, settled);

  // Stall: a large error that does not go away means the joint is blocked
  // (an obstacle, or a load it cannot lift). main.cpp then gives way.
  const uint32_t now = millis();
  if (fabsf(error) > STALL_ERROR_DEG) {
    if (error_since_ms_[joint] == 0) error_since_ms_[joint] = now;
    if (now - error_since_ms_[joint] > STALL_TIME_MS) stalled_[joint] = true;
  } else {
    error_since_ms_[joint] = 0;
    stalled_[joint] = false;
  }
  return setpoint + correction;
}

void JointFeedback::reset(int joint) {
  pid_[joint].reset();
  error_since_ms_[joint] = 0;
  stalled_[joint] = false;
}
