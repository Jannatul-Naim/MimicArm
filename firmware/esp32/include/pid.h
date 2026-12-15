// RoboMimic — one PID controller, shared by every closed loop on the ESP32.
// Owner: M2.
//
//   output = Kp * e  +  Ki * integral(e) dt  +  Kd * d(-measurement)/dt
//   e      = setpoint - measurement
//
// - The derivative uses the measurement, not the error, so a jump in the
//   setpoint does not make the output kick ("derivative kick").
// - The derivative is low-pass filtered: raw differences of a noisy sensor
//   would otherwise make the servo buzz.
// - Anti-windup: the integral is clamped to +/- i_limit, and it stops growing
//   while the output is saturated in the same direction as the error.
#pragma once
#include <math.h>

struct PidGains {
  float kp;           // proportional gain
  float ki;           // integral gain (per second)
  float kd;           // derivative gain (seconds)
  float i_limit;      // largest magnitude of the integral term
  float out_limit;    // largest magnitude of the output
  float d_filter_hz;  // cut-off of the derivative low-pass filter
};

class Pid {
 public:
  Pid() = default;
  explicit Pid(const PidGains& gains) : g_(gains) {}

  void setGains(const PidGains& gains) { g_ = gains; }
  const PidGains& gains() const { return g_; }

  void reset() {
    integral_ = 0.0f;
    derivative_ = 0.0f;
    prev_measurement_ = NAN;
  }

  // One controller step. `integrate = false` freezes the integral term
  // (used while a joint is still moving, see joint_feedback.cpp).
  float update(float setpoint, float measurement, float dt, bool integrate = true) {
    if (isnan(setpoint) || isnan(measurement) || dt <= 0.0f) return output_;
    const float error = setpoint - measurement;

    if (!isnan(prev_measurement_)) {
      const float raw = -(measurement - prev_measurement_) / dt;
      const float rc = 1.0f / (2.0f * static_cast<float>(M_PI) * g_.d_filter_hz);
      derivative_ += dt / (dt + rc) * (raw - derivative_);
    }
    prev_measurement_ = measurement;

    float next_integral = integral_;
    if (integrate) next_integral = clamp(integral_ + g_.ki * error * dt, g_.i_limit);

    const float unclamped = g_.kp * error + next_integral + g_.kd * derivative_;
    const bool pushing_further = (unclamped > g_.out_limit && error > 0.0f) ||
                                 (unclamped < -g_.out_limit && error < 0.0f);
    if (!pushing_further) integral_ = next_integral;

    output_ = clamp(g_.kp * error + integral_ + g_.kd * derivative_, g_.out_limit);
    return output_;
  }

  float output() const { return output_; }
  float integral() const { return integral_; }

 private:
  static float clamp(float v, float limit) {
    if (v > limit) return limit;
    if (v < -limit) return -limit;
    return v;
  }

  PidGains g_{};
  float integral_ = 0.0f;
  float derivative_ = 0.0f;
  float prev_measurement_ = NAN;
  float output_ = 0.0f;
};
