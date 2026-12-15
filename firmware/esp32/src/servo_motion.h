// RoboMimic — smooth, limited servo motion through the PCA9685. Owner: M2.
//
// Each joint follows a trapezoidal velocity profile toward its target:
// it accelerates at MAX_ACCEL_DEG_S2 up to MAX_SPEED_DEG_S and decelerates
// so it arrives at the target without overshoot. position() is where the
// joint should be right now; the control loops in main.cpp may adjust it
// before write() sends it to the servo.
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

  // Freeze: every target becomes the joint's current position, speed 0.
  void hold();

  // Move target AND position of one joint to `deg` (e.g. give way to a stall).
  void retarget(int joint, float deg);

  // Move only the profile position (the target stays). Used when a control
  // loop took over a joint, so the profile continues from where it really is.
  void setPosition(int joint, float deg);

  // Advance every joint's profile by dt. Call every MOTION_PERIOD_MS.
  void update(float dt_s);

  // Send one joint to the servo (clamped to the joint's limits).
  void write(int joint, float deg);

  float position(int joint) const { return pos_[joint]; }
  float velocity(int joint) const { return vel_[joint]; }
  float target(int joint) const { return target_[joint]; }
  bool moving() const;

  static float clampToJoint(int joint, float deg);

 private:
  Adafruit_PWMServoDriver pwm_{ADDR_PCA9685};
  float pos_[NUM_JOINTS] = {};
  float vel_[NUM_JOINTS] = {};
  float target_[NUM_JOINTS] = {};
  uint16_t last_ticks_[NUM_JOINTS] = {};
};
