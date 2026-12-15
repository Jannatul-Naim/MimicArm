// RoboMimic — per-joint servo calibration, motion and control-loop settings.
// Owner: M1 (calibration values), M2 (motion, joint loop), M4 (sensors, force
// and levelling loops).
//
// Angles are servo degrees, 0-180, the same units the Pi sends on
// /arm/joint_commands. Fill us_at_0 / us_at_180 and the safe limits from the
// servo_calibration tool. Start with the narrow defaults below (45-135 deg,
// i.e. 1000-2000 us) and widen one joint at a time.
//
// Every closed loop below is OFF until its hardware is fitted and calibrated,
// so the arm runs exactly like Update 1 with only the PCA9685 and the OLED.
// See docs/control-loops.md for how each loop works and how to tune it.
#pragma once
#include "pid.h"
#include "pins.h"

struct JointConfig {
  const char* name;
  int us_at_0;      // pulse that puts the servo at 0 deg
  int us_at_180;    // pulse that puts the servo at 180 deg
  float min_deg;    // safe lower limit for this joint on the arm
  float max_deg;    // safe upper limit for this joint on the arm
  float home_deg;   // pose at power-up and after reset
  bool feedback;    // potentiometer wire fitted AND calibrated (servo_calibration 'k')
  int adc_at_0;     // feedback ADC reading at 0 deg   (printed by servo_calibration 'k')
  int adc_at_180;   // feedback ADC reading at 180 deg (printed by servo_calibration 'k')
};

constexpr JointConfig JOINTS[NUM_JOINTS] = {
    // name           us@0   us@180  min   max    home  fb     adc@0  adc@180
    {"base",          500,   2500,   0,    180,   90,   false, 0,     4095},  // 500-2500 us quiet, full travel (measured 2026-12-15)
    {"shoulder",      500,   2500,   4.5,  180,   171,  false, 0,     4095},  // measured 2026-12-15: 550 us horizontal forward, 1550 us vertical, 2500 us horizontal backward. Home 2400 us (user choice, leaning back ~13 deg above horizontal): heavy load, keep holds short
    {"elbow",         500,   2500,   0,    180,   170,  false, 0,     4095},  // measured 2026-12-15: 500 us nearly straight, 1400 us forearm at 90 deg pointing backward, 2500 us = 180 deg folded back = max (user choice); home 170 = 2389 us. Servo can turn further: keep 2500 us as the cap
    {"wrist_pitch",   500,   2500,   36,   135,   36,   false, 0,     4095},  // measured 2026-12-15: 900 us gripper in line with forearm = home, 1900 us right angle (tilted down); range beyond 900-1900 not tested
    {"wrist_roll",    500,   2500,   0,    180,   138,  false, 0,     4095},  // 500-2500 us quiet; gripper level at 2030 us = 138 deg (measured 2026-12-15)
    {"gripper",       500,   2500,   45,   120,   90,   false, 0,     4095},  // 60 = open, 120 = jaws just touch (measured); home half open
};

// ------------------------------------------------------------------ motion
// Trapezoidal profile: each joint speeds up and slows down at MAX_ACCEL
// instead of starting and stopping at full speed (less jerk, less shaking
// of a metal arm, less current spike on the 6 V rail).
constexpr float MAX_SPEED_DEG_S = 45.0f;     // per joint; start low on a new arm (90 once tested)
constexpr float MAX_ACCEL_DEG_S2 = 360.0f;   // 0 -> full speed in 0.25 s
constexpr uint32_t MOTION_PERIOD_MS = 20;    // control loop rate (50 Hz)
constexpr int SERVO_FREQ_HZ = 50;
constexpr uint32_t PCA9685_OSC_HZ = 27000000;  // tune if measured pulses are off

// ------------------------------------------- joint position loop (feedback)
// Outer loop around each servo's own position loop: reads the real angle from
// the potentiometer and adds a small correction to the command, so a joint
// that sags under load (shoulder, elbow) still reaches its target.
constexpr PidGains JOINT_PID = {
    /*kp*/ 0.3f, /*ki*/ 1.5f, /*kd*/ 0.0f,
    /*i_limit*/ 8.0f, /*out_limit*/ 10.0f, /*d_filter_hz*/ 5.0f};
constexpr float FEEDBACK_FILTER_HZ = 10.0f;    // smooths potentiometer noise
constexpr float JOINT_DEADBAND_DEG = 1.0f;     // errors smaller than this are ignored
constexpr float JOINT_SETTLED_DEG_S = 2.0f;    // integrate only when the profile is nearly still
constexpr float STALL_ERROR_DEG = 15.0f;       // error this big ...
constexpr uint32_t STALL_TIME_MS = 1000;       // ... for this long = joint blocked: give way

// --------------------------------------------- gripper force loop (FSR 402)
constexpr bool FSR_ENABLED = false;            // true once the FSR divider is on PIN_FSR
constexpr float FSR_FILTER_HZ = 15.0f;
constexpr int GRIP_CLOSE_DIR = +1;             // +1: a larger gripper angle closes the jaws
constexpr float GRIP_FORCE_SETPOINT = 0.30f;   // default force 0..1; change: /arm/grip_force_setpoint
constexpr float GRIP_CONTACT_FORCE = 0.05f;    // above this the force loop takes over
constexpr float GRIP_RELEASE_FORCE = 0.03f;    // below this (and opening) it lets go
constexpr float GRIP_FORCE_LIMIT = 0.80f;      // status bit 4 above this
constexpr float GRIP_MAX_SQUEEZE_DEG = 25.0f;  // furthest the loop closes past first contact
constexpr float GRIP_FORCE_SPEED_DEG_S = 60.0f;
constexpr PidGains GRIP_PID = {
    /*kp*/ 20.0f, /*ki*/ 40.0f, /*kd*/ 0.0f,
    /*i_limit*/ GRIP_MAX_SQUEEZE_DEG, /*out_limit*/ GRIP_MAX_SQUEEZE_DEG, /*d_filter_hz*/ 5.0f};

// ------------------------------------- gripper levelling loop (MPU6050)
// MPU6050 on the gripper, X axis pointing out along the jaws, Z up when level.
// Turn on at run time with /arm/level (target pitch in degrees, NaN = off).
constexpr int IMU_PITCH_SIGN = +1;             // -1 if the board is mounted upside down
constexpr float IMU_PITCH_OFFSET_DEG = 0.0f;   // reading when the gripper is truly level
constexpr float IMU_COMPLEMENTARY_ALPHA = 0.98f;  // gyro vs accelerometer weight
constexpr int LEVEL_DIR = +1;                  // +1: a larger wrist_pitch angle tilts the jaws up
// Feedforward: wrist degrees per degree of shoulder / elbow motion. Cancels
// most of the tilt the moment the arm moves; the PID removes the rest.
// Leave 0 until the signs are checked on the real arm (docs/control-loops.md).
constexpr float LEVEL_FF_SHOULDER = 0.0f;
constexpr float LEVEL_FF_ELBOW = 0.0f;
constexpr float LEVEL_MAX_SPEED_DEG_S = 90.0f;
constexpr PidGains LEVEL_PID = {
    /*kp*/ 0.8f, /*ki*/ 3.0f, /*kd*/ 0.02f,
    /*i_limit*/ 90.0f, /*out_limit*/ 90.0f, /*d_filter_hz*/ 10.0f};
constexpr float VIBRATION_ALARM_G = 0.5f;      // status bit 5 above this

// ---------------------------------------------------------- VL53L0X range
constexpr uint32_t TOF_TIMING_BUDGET_US = 33000;  // one reading every ~33 ms
constexpr uint16_t TOF_MAX_RANGE_MM = 1200;       // farther = "nothing" (published as +inf)

// ------------------------------------------------ safety and communication
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;   // no command for this long -> hold
constexpr uint32_t FEEDBACK_PERIOD_MS = 100;   // /arm/joint_feedback, /arm/joint_measured (10 Hz)
constexpr uint32_t SENSOR_PERIOD_MS = 50;      // /arm/grip_force, /arm/distance_mm (20 Hz)
constexpr uint32_t IMU_PERIOD_MS = 100;        // /arm/gripper_pitch, /arm/vibration (10 Hz)
constexpr uint32_t STATUS_PERIOD_MS = 200;     // /arm/status (5 Hz + on change)
constexpr uint32_t AGENT_PING_PERIOD_MS = 1000;
constexpr uint32_t DISPLAY_PERIOD_MS = 500;

// /arm/status bit flags (docs/ros2-architecture.md). 0-3 come with the
// E-stop and limit switches in Update 2.
enum StatusBit : uint8_t {
  STATUS_ESTOP = 0,
  STATUS_LIMIT_BASE = 1,
  STATUS_LIMIT_SHOULDER = 2,
  STATUS_LIMIT_ELBOW = 3,
  STATUS_GRIP_FORCE_LIMIT = 4,
  STATUS_VIBRATION = 5,
  STATUS_COMMAND_TIMEOUT = 6,
  STATUS_JOINT_STALL = 7,
};
