// RoboMimic — per-joint servo calibration and motion settings.
// Owner: M1 (calibration values) and M2 (motion settings).
//
// Angles are servo degrees, 0-180, the same units the Pi sends on
// /arm/joint_commands. Fill us_at_0 / us_at_180 and the safe limits from the
// servo_calibration tool. Start with the narrow defaults below (45-135 deg,
// i.e. 1000-2000 us) and widen one joint at a time.
#pragma once
#include "pins.h"

struct JointConfig {
  const char* name;
  int us_at_0;      // pulse that puts the servo at 0 deg
  int us_at_180;    // pulse that puts the servo at 180 deg
  float min_deg;    // safe lower limit for this joint on the arm
  float max_deg;    // safe upper limit for this joint on the arm
  float home_deg;   // pose at power-up and after reset
};

constexpr JointConfig JOINTS[NUM_JOINTS] = {
    // name           us@0   us@180  min   max    home
    {"base",          500,   2500,   45,   135,   90},
    {"shoulder",      500,   2500,   45,   135,   90},
    {"elbow",         500,   2500,   45,   135,   90},
    {"wrist_pitch",   500,   2500,   45,   135,   90},
    {"wrist_roll",    500,   2500,   45,   135,   90},
    {"gripper",       500,   2500,   45,   135,   60},  // home = open
};

// Motion
constexpr float MAX_SPEED_DEG_S = 90.0f;    // per joint; start low on a new arm
constexpr uint32_t MOTION_PERIOD_MS = 20;   // servo update rate (50 Hz)
constexpr int SERVO_FREQ_HZ = 50;
constexpr uint32_t PCA9685_OSC_HZ = 27000000;  // tune if measured pulses are off

// Safety and communication
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;   // no command for this long -> hold
constexpr uint32_t FEEDBACK_PERIOD_MS = 100;   // /arm/joint_feedback rate (10 Hz)
constexpr uint32_t AGENT_PING_PERIOD_MS = 1000;
constexpr uint32_t DISPLAY_PERIOD_MS = 500;
