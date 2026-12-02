#include "servo_motion.h"

#include <math.h>

namespace {

float clampToJoint(int joint, float deg) {
  const JointConfig& j = JOINTS[joint];
  if (deg < j.min_deg) return j.min_deg;
  if (deg > j.max_deg) return j.max_deg;
  return deg;
}

// Degrees -> PCA9685 "off" tick (0-4095) for one 20 ms period.
uint16_t degToTicks(int joint, float deg) {
  const JointConfig& j = JOINTS[joint];
  float us = j.us_at_0 + (deg / 180.0f) * (j.us_at_180 - j.us_at_0);
  float ticks = us * SERVO_FREQ_HZ * 4096.0f / 1e6f;  // 1500 us -> ~307
  return static_cast<uint16_t>(lroundf(ticks));
}

}  // namespace

void ServoMotion::begin() {
  pwm_.begin();
  pwm_.setOscillatorFrequency(PCA9685_OSC_HZ);
  pwm_.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);
  // The servos' real positions are unknown at power-up, so the first write
  // makes them jump to home. Rest the arm near its home pose before power-on.
  for (int i = 0; i < NUM_JOINTS; ++i) {
    current_[i] = target_[i] = clampToJoint(i, JOINTS[i].home_deg);
    write(i, current_[i]);
  }
}

void ServoMotion::setTargets(const float* deg, int count) {
  for (int i = 0; i < count && i < NUM_JOINTS; ++i) {
    if (!isnan(deg[i])) target_[i] = clampToJoint(i, deg[i]);
  }
}

void ServoMotion::hold() {
  for (int i = 0; i < NUM_JOINTS; ++i) target_[i] = current_[i];
}

void ServoMotion::update(float dt_s) {
  const float max_step = MAX_SPEED_DEG_S * dt_s;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    float err = target_[i] - current_[i];
    if (err > max_step) err = max_step;
    if (err < -max_step) err = -max_step;
    current_[i] += err;
    write(i, current_[i]);
  }
}

bool ServoMotion::moving() const {
  for (int i = 0; i < NUM_JOINTS; ++i) {
    if (fabsf(target_[i] - current_[i]) > 0.1f) return true;
  }
  return false;
}

void ServoMotion::write(int joint, float deg) {
  uint16_t ticks = degToTicks(joint, deg);
  if (ticks == last_ticks_[joint]) return;  // skip I2C traffic when unchanged
  pwm_.setPWM(joint, 0, ticks);
  last_ticks_[joint] = ticks;
}
