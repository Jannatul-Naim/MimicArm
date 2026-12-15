#include "servo_motion.h"

#include <math.h>

namespace {

// Degrees -> PCA9685 "off" tick (0-4095) for one 20 ms period.
uint16_t degToTicks(int joint, float deg) {
  const JointConfig& j = JOINTS[joint];
  float us = j.us_at_0 + (deg / 180.0f) * (j.us_at_180 - j.us_at_0);
  float ticks = us * SERVO_FREQ_HZ * 4096.0f / 1e6f;  // 1500 us -> ~307
  return static_cast<uint16_t>(lroundf(ticks));
}

float sign(float x) { return (x > 0.0f) - (x < 0.0f); }

}  // namespace

float ServoMotion::clampToJoint(int joint, float deg) {
  const JointConfig& j = JOINTS[joint];
  if (deg < j.min_deg) return j.min_deg;
  if (deg > j.max_deg) return j.max_deg;
  return deg;
}

void ServoMotion::begin() {
  pwm_.begin();
  pwm_.setOscillatorFrequency(PCA9685_OSC_HZ);
  pwm_.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);
  // The servos' real positions are unknown at power-up, so the first write
  // makes them jump to home. Rest the arm near its home pose before power-on.
  for (int i = 0; i < NUM_JOINTS; ++i) {
    pos_[i] = target_[i] = clampToJoint(i, JOINTS[i].home_deg);
    vel_[i] = 0.0f;
    write(i, pos_[i]);
  }
}

void ServoMotion::setTargets(const float* deg, int count) {
  for (int i = 0; i < count && i < NUM_JOINTS; ++i) {
    if (!isnan(deg[i])) target_[i] = clampToJoint(i, deg[i]);
  }
}

void ServoMotion::hold() {
  for (int i = 0; i < NUM_JOINTS; ++i) {
    target_[i] = pos_[i];
    vel_[i] = 0.0f;
  }
}

void ServoMotion::retarget(int joint, float deg) {
  pos_[joint] = target_[joint] = clampToJoint(joint, deg);
  vel_[joint] = 0.0f;
}

void ServoMotion::setPosition(int joint, float deg) {
  pos_[joint] = clampToJoint(joint, deg);
  vel_[joint] = 0.0f;
}

void ServoMotion::update(float dt_s) {
  if (dt_s <= 0.0f) return;
  const float dv_max = MAX_ACCEL_DEG_S2 * dt_s;  // largest speed change per step
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const float err = target_[i] - pos_[i];
    // Fastest speed from which the joint can still stop at the target:
    // v^2 = 2 a d  ->  v = sqrt(2 a d). The "- a dt / 2" terms are the same
    // formula for a loop that changes speed in steps of a*dt.
    const float a_dt = MAX_ACCEL_DEG_S2 * dt_s;
    const float v_stop =
        sqrtf(a_dt * a_dt / 4.0f + 2.0f * MAX_ACCEL_DEG_S2 * fabsf(err)) - a_dt / 2.0f;
    const float v_want = sign(err) * fminf(MAX_SPEED_DEG_S, v_stop);
    float dv = v_want - vel_[i];
    if (dv > dv_max) dv = dv_max;
    if (dv < -dv_max) dv = -dv_max;
    vel_[i] += dv;

    const float step = vel_[i] * dt_s;
    // Arrived (or this step would pass the target): snap and stop.
    if (fabsf(err) <= fabsf(step) || (fabsf(err) < 0.05f && fabsf(vel_[i]) <= dv_max)) {
      pos_[i] = target_[i];
      vel_[i] = 0.0f;
    } else {
      pos_[i] += step;
    }
  }
}

bool ServoMotion::moving() const {
  for (int i = 0; i < NUM_JOINTS; ++i) {
    if (fabsf(target_[i] - pos_[i]) > 0.1f) return true;
  }
  return false;
}

void ServoMotion::write(int joint, float deg) {
  uint16_t ticks = degToTicks(joint, clampToJoint(joint, deg));
  if (ticks == last_ticks_[joint]) return;  // skip I2C traffic when unchanged
  pwm_.setPWM(joint, 0, ticks);
  last_ticks_[joint] = ticks;
}
