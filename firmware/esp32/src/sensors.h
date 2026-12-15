// RoboMimic — sensor drivers used by the control loops. Owner: M4.
//
// Every sensor is optional: if it is not fitted (or not enabled in
// config.h) its feature is switched off and the arm still works.
#pragma once
#include <Arduino.h>
#include <VL53L0X.h>

#include "config.h"
#include "pid.h"

// First-order low-pass filter step factor for cut-off fc at time step dt.
inline float lowpassFactor(float dt, float fc) {
  const float rc = 1.0f / (2.0f * static_cast<float>(M_PI) * fc);
  return dt / (dt + rc);
}

// Averaged 12-bit ADC read (0-4095).
int readAdcAveraged(int pin, int samples);

// FSR 402 in a divider on PIN_FSR: 0 = no force, 1 = full scale.
class ForceSensor {
 public:
  void begin();
  void update(float dt);
  bool enabled() const { return FSR_ENABLED; }
  float value() const { return value_; }

 private:
  float value_ = 0.0f;
};

// MPU6050 on the gripper: complementary-filtered pitch and a vibration level.
// Registers are read directly (14 bytes from 0x3B), no library needed.
class Imu {
 public:
  bool begin();                    // false if no MPU6050 answers
  void calibrateGyro(int samples); // keep the arm still while this runs
  void update(float dt);
  bool present() const { return present_; }
  float pitch() const { return pitch_; }          // deg, 0 = level, + = jaws up
  float vibration() const { return vibration_; }  // g, decaying peak of fast acceleration changes

 private:
  bool read(float accel_g[3], float gyro_dps[3]);
  void writeReg(uint8_t reg, uint8_t value);

  bool present_ = false;
  bool started_ = false;
  float gyro_bias_[3] = {};
  float accel_lp_[3] = {};
  float pitch_ = 0.0f;
  float vibration_ = 0.0f;
};

// VL53L0X time-of-flight distance in front of the gripper.
class RangeSensor {
 public:
  bool begin();   // false if not fitted
  void poll();    // non-blocking: picks up a reading when one is ready
  bool present() const { return present_; }
  float distanceMm() const { return distance_mm_; }  // +inf = nothing within TOF_MAX_RANGE_MM

 private:
  VL53L0X tof_;
  bool present_ = false;
  float distance_mm_ = INFINITY;
};

// Real joint angles from the servos' potentiometers, plus the outer position
// loop that corrects each servo command (joints with `feedback = true` only).
class JointFeedback {
 public:
  void begin();
  void read(float dt);
  bool has(int joint) const { return JOINTS[joint].feedback; }
  bool any() const;
  float measured(int joint) const { return measured_[joint]; }  // NaN without feedback

  // Angle to send to the servo so the joint really reaches `setpoint`.
  // `velocity` is the profile speed: the integral only runs when it is ~0.
  float correct(int joint, float setpoint, float velocity, float dt);
  bool stalled(int joint) const { return stalled_[joint]; }
  void reset(int joint);

 private:
  float measured_[NUM_JOINTS];
  Pid pid_[NUM_JOINTS];
  uint32_t error_since_ms_[NUM_JOINTS] = {};
  bool stalled_[NUM_JOINTS] = {};
};
