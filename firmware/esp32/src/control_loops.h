// RoboMimic — task-level closed loops that take over one joint each.
// Owner: M4 (force), M2 (levelling).
//
//   GripForceLoop : FSR force  -> gripper angle      (hold a set grip force)
//   LevelLoop     : IMU pitch  -> wrist_pitch angle  (keep the jaws level)
//
// Both sit between the motion profile and the joint position loop:
//
//   Pi command -> motion profile -> [force / level loops] -> joint loop -> servo
//
// See docs/control-loops.md for the block diagrams and tuning steps.
#pragma once
#include "config.h"
#include "pid.h"

class GripForceLoop {
 public:
  void begin();
  // Target grip force 0..1. 0 or less turns the loop off (plain position control).
  void setSetpoint(float force);
  float setpoint() const { return setpoint_; }

  // profile_deg: where the motion profile has the gripper now.
  // target_deg:  the gripper angle the Pi commanded (fully closed when gripping).
  // Returns the gripper angle to use this cycle.
  float update(float profile_deg, float target_deg, float force, float dt);

  bool holding() const { return holding_; }  // the force loop is in control

 private:
  Pid pid_;
  float setpoint_ = GRIP_FORCE_SETPOINT;
  bool holding_ = false;
  float contact_x_ = 0.0f;  // "closing coordinate" (GRIP_CLOSE_DIR * angle) at first contact
  float out_x_ = 0.0f;
};

class LevelLoop {
 public:
  void begin();
  // Target jaw pitch in degrees (0 = level). NaN turns the loop off.
  void setTarget(float pitch_deg);
  float target() const { return target_; }
  bool active() const { return !isnan(target_); }

  // wrist_deg: wrist_pitch angle from the motion profile. shoulder_deg and
  // elbow_deg feed the feedforward. Returns the wrist_pitch angle to use.
  float update(float wrist_deg, float shoulder_deg, float elbow_deg, float pitch_deg, float dt);

 private:
  Pid pid_;
  float target_ = NAN;
  bool running_ = false;
  float base_ = 0.0f;
  float shoulder0_ = 0.0f;
  float elbow0_ = 0.0f;
  float out_ = 0.0f;
};
