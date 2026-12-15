#include "control_loops.h"

#include <math.h>

#include "servo_motion.h"

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

// --------------------------------------------------------- grip force loop
//
// Work in a "closing coordinate" x = GRIP_CLOSE_DIR * angle, so larger x
// always means more closed, whichever way the gripper servo is mounted.
//
//   free:    the gripper follows the profile (position control)
//   contact: force >= GRIP_CONTACT_FORCE while closing -> remember x_contact
//   holding: x = x_contact + PID(force_setpoint - force)
//            never more closed than the Pi commanded, never more than
//            GRIP_MAX_SQUEEZE_DEG past first contact
//   release: force < GRIP_RELEASE_FORCE and the Pi opens the hand (or the
//            object is gone and the loop is already at full squeeze)

void GripForceLoop::begin() { pid_.setGains(GRIP_PID); }

void GripForceLoop::setSetpoint(float force) {
  setpoint_ = isnan(force) ? 0.0f : clampf(force, 0.0f, 1.0f);
}

float GripForceLoop::update(float profile_deg, float target_deg, float force, float dt) {
  const float dir = static_cast<float>(GRIP_CLOSE_DIR);
  if (!FSR_ENABLED || setpoint_ <= 0.0f) {
    holding_ = false;
    return profile_deg;
  }

  const float profile_x = dir * profile_deg;
  const float target_x = dir * target_deg;

  if (!holding_) {
    const bool closing = target_x >= profile_x - 0.5f;
    if (force < GRIP_CONTACT_FORCE || !closing) return profile_deg;
    holding_ = true;
    contact_x_ = out_x_ = profile_x;
    pid_.reset();
  }

  const float u = pid_.update(setpoint_, force, dt);  // + = squeeze more
  float want = fminf(contact_x_ + u, target_x);       // never past the command
  const float step = GRIP_FORCE_SPEED_DEG_S * dt;
  want = clampf(want, out_x_ - step, out_x_ + step);
  out_x_ = want;

  const bool opening = target_x <= out_x_;
  // Squeezed as far as allowed and still no force: the object is gone.
  const bool nothing_there = out_x_ >= contact_x_ + GRIP_MAX_SQUEEZE_DEG - 1.0f;
  if (force < GRIP_RELEASE_FORCE && (opening || nothing_there)) holding_ = false;

  return dir * out_x_;
}

// ----------------------------------------------------------- level loop
//
//   wrist = wrist_at_start + feedforward + LEVEL_DIR * PID(target - pitch)
//   feedforward = FF_SHOULDER * (shoulder - shoulder_at_start)
//               + FF_ELBOW    * (elbow    - elbow_at_start)

void LevelLoop::begin() { pid_.setGains(LEVEL_PID); }

void LevelLoop::setTarget(float pitch_deg) {
  if (isnan(pitch_deg)) {
    target_ = NAN;
    running_ = false;
    return;
  }
  target_ = clampf(pitch_deg, -90.0f, 90.0f);
}

float LevelLoop::update(float wrist_deg, float shoulder_deg, float elbow_deg, float pitch_deg,
                        float dt) {
  if (!active()) {
    running_ = false;
    return wrist_deg;
  }
  if (!running_) {
    running_ = true;
    base_ = out_ = wrist_deg;
    shoulder0_ = shoulder_deg;
    elbow0_ = elbow_deg;
    pid_.reset();
  }
  const float ff = LEVEL_FF_SHOULDER * (shoulder_deg - shoulder0_) +
                   LEVEL_FF_ELBOW * (elbow_deg - elbow0_);
  const float u = pid_.update(target_, pitch_deg, dt);
  float want = ServoMotion::clampToJoint(WRIST_PITCH, base_ + ff + LEVEL_DIR * u);
  const float step = LEVEL_MAX_SPEED_DEG_S * dt;
  out_ = clampf(want, out_ - step, out_ + step);
  return out_;
}
