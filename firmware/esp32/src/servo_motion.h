// RoboMimic — smooth, limited servo motion through the PCA9685. Owner: M2.
#pragma once
#include <Adafruit_PWMServoDriver.h>
#include "config.h"

class ServoMotion {
 public:
  // Starts the PCA9685 and moves every joint to its home pose.
  void begin();

  // New targets in degrees. Values are clamped to each joint's safe limits;
  // NaN leaves that joint's target unchanged.
  void setTargets(const float* deg, int count);

  // Freeze: every target becomes the joint's current position.
  void hold();

  // Move every joint one step toward its target. Call every MOTION_PERIOD_MS.
  void update(float dt_s);

  float current(int joint) const { return current_[joint]; }
  bool moving() const;

 private:
  void write(int joint, float deg);

  Adafruit_PWMServoDriver pwm_{ADDR_PCA9685};
  float current_[NUM_JOINTS] = {};
  float target_[NUM_JOINTS] = {};
  uint16_t last_ticks_[NUM_JOINTS] = {};
};
