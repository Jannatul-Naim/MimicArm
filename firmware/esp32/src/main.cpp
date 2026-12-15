// RoboMimic — ESP32 arm controller (micro-ROS node "arm_controller").
// Owner: M2.
//
//   subscribes  /arm/joint_commands      std_msgs/Float32MultiArray  6 angles (deg)
//   subscribes  /arm/enable              std_msgs/Bool               false = freeze
//   subscribes  /arm/grip_force_setpoint std_msgs/Float32            0..1, 0 = force loop off
//   subscribes  /arm/level               std_msgs/Float32            jaw pitch (deg), NaN = off
//   publishes   /arm/joint_feedback      std_msgs/Float32MultiArray  6 setpoints (deg)
//   publishes   /arm/joint_measured      std_msgs/Float32MultiArray  6 pot angles (deg, NaN = none)
//   publishes   /arm/grip_force          std_msgs/Float32            FSR 0..1
//   publishes   /arm/distance_mm         std_msgs/Float32            VL53L0X (+inf = nothing)
//   publishes   /arm/gripper_pitch       std_msgs/Float32            IMU jaw pitch (deg)
//   publishes   /arm/vibration           std_msgs/Float32            IMU vibration (g)
//   publishes   /arm/status              std_msgs/UInt8              bit flags (config.h)
//
// Sensor topics are only published when that sensor is fitted/enabled.
//
// Control loop, every MOTION_PERIOD_MS (50 Hz), independent of ROS so the
// arm keeps holding its position if the Pi or the agent goes away:
//
//   targets -> motion profile -> grip force loop (gripper)
//                             -> level loop (wrist pitch)
//                             -> joint position loop (pot feedback) -> PCA9685
//
// micro-ROS talks to the agent on the Pi over UART2 (GPIO16/17). USB Serial
// is kept free for debug logs.

#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/u_int8.h>

#include "config.h"
#include "control_loops.h"
#include "pins.h"
#include "sensors.h"
#include "servo_motion.h"
#include "status_display.h"

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL)
#error "Set board_microros_transport = serial in platformio.ini"
#endif

namespace {

// Cleanup and publish errors are not actionable here; this marks the result
// as deliberately ignored (a (void) cast does not silence warn_unused_result).
inline void ignoreResult(rcl_ret_t) {}

ServoMotion motion;
StatusDisplay display;
ForceSensor fsr;
Imu imu;
RangeSensor tof;
JointFeedback feedback;
GripForceLoop grip_loop;
LevelLoop level_loop;

// ---------------------------------------------------------------- micro-ROS
enum class AgentState { WAITING, AVAILABLE, CONNECTED, DISCONNECTED };
AgentState agent_state = AgentState::WAITING;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;
rcl_subscription_t cmd_sub;
rcl_subscription_t enable_sub;
rcl_subscription_t grip_setpoint_sub;
rcl_subscription_t level_sub;
rcl_publisher_t feedback_pub;
rcl_publisher_t measured_pub;
rcl_publisher_t force_pub;
rcl_publisher_t distance_pub;
rcl_publisher_t pitch_pub;
rcl_publisher_t vibration_pub;
rcl_publisher_t status_pub;

// micro-ROS never allocates at runtime: every message buffer is static.
std_msgs__msg__Float32MultiArray cmd_msg;
float cmd_data[NUM_JOINTS];
constexpr int MAX_DIMS = 2;
std_msgs__msg__MultiArrayDimension cmd_dims[MAX_DIMS];
char cmd_dim_labels[MAX_DIMS][16];

std_msgs__msg__Bool enable_msg;
std_msgs__msg__Float32 grip_setpoint_msg;
std_msgs__msg__Float32 level_msg;

std_msgs__msg__Float32MultiArray feedback_msg;
float feedback_data[NUM_JOINTS];
std_msgs__msg__Float32MultiArray measured_msg;
float measured_data[NUM_JOINTS];
std_msgs__msg__Float32 float_msg;
std_msgs__msg__UInt8 status_msg;

// ------------------------------------------------------------- arm state
bool enabled = true;          // /arm/enable
bool timed_out = true;        // no fresh command -> holding
uint32_t last_cmd_ms = 0;
uint32_t cmd_count = 0;       // commands received this second
int command_hz = 0;
float setpoint[NUM_JOINTS];   // what the loops asked for this cycle (/arm/joint_feedback)
uint32_t stall_flag_until_ms = 0;
uint8_t status_bits = 0;

void initArray(std_msgs__msg__Float32MultiArray& msg, float* data, size_t size) {
  msg.data.data = data;
  msg.data.size = size;
  msg.data.capacity = NUM_JOINTS;
  msg.layout.dim.data = nullptr;
  msg.layout.dim.size = 0;
  msg.layout.dim.capacity = 0;
}

void initMessageBuffers() {
  initArray(cmd_msg, cmd_data, 0);
  // Room for a small layout in case a publisher fills it in.
  for (int i = 0; i < MAX_DIMS; ++i) {
    cmd_dims[i].label.data = cmd_dim_labels[i];
    cmd_dims[i].label.size = 0;
    cmd_dims[i].label.capacity = sizeof(cmd_dim_labels[i]);
  }
  cmd_msg.layout.dim.data = cmd_dims;
  cmd_msg.layout.dim.capacity = MAX_DIMS;

  initArray(feedback_msg, feedback_data, NUM_JOINTS);
  initArray(measured_msg, measured_data, NUM_JOINTS);
}

void onJointCommand(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Float32MultiArray*>(msgin);
  if (msg->data.size < NUM_JOINTS) return;  // malformed: ignore
  ++cmd_count;
  if (!enabled) return;
  motion.setTargets(msg->data.data, NUM_JOINTS);
  last_cmd_ms = millis();
  timed_out = false;
}

void onEnable(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Bool*>(msgin);
  if (msg->data == enabled) return;
  enabled = msg->data;
  if (!enabled) motion.hold();
  Serial.printf("[arm] %s\n", enabled ? "enabled" : "disabled (holding)");
}

void onGripSetpoint(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Float32*>(msgin);
  grip_loop.setSetpoint(msg->data);
  Serial.printf("[grip] force setpoint %.2f\n", grip_loop.setpoint());
}

void onLevel(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Float32*>(msgin);
  if (!imu.present() && !isnan(msg->data)) {
    Serial.println("[level] no MPU6050: levelling unavailable");
    return;
  }
  level_loop.setTarget(msg->data);
  if (level_loop.active()) {
    Serial.printf("[level] on, jaw pitch %.1f deg\n", level_loop.target());
  } else {
    Serial.println("[level] off");
  }
}

bool createEntities() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, nullptr, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "arm_controller", "", &support) != RCL_RET_OK) return false;

  const auto* f32_array = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray);
  const auto* f32 = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32);

  // Streams at 10-20 Hz use best effort: a lost sample is replaced by the
  // next one, and retransmissions would only add delay on the serial link.
  // One-off settings and the status use reliable delivery.
  if (rclc_subscription_init_best_effort(&cmd_sub, &node, f32_array, "arm/joint_commands") !=
      RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&enable_sub, &node,
                                     ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
                                     "arm/enable") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&grip_setpoint_sub, &node, f32,
                                     "arm/grip_force_setpoint") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&level_sub, &node, f32, "arm/level") != RCL_RET_OK)
    return false;

  if (rclc_publisher_init_best_effort(&feedback_pub, &node, f32_array, "arm/joint_feedback") !=
      RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&measured_pub, &node, f32_array, "arm/joint_measured") !=
      RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&force_pub, &node, f32, "arm/grip_force") != RCL_RET_OK)
    return false;
  if (rclc_publisher_init_best_effort(&distance_pub, &node, f32, "arm/distance_mm") !=
      RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&pitch_pub, &node, f32, "arm/gripper_pitch") !=
      RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&vibration_pub, &node, f32, "arm/vibration") !=
      RCL_RET_OK) return false;
  if (rclc_publisher_init_default(&status_pub, &node,
                                  ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
                                  "arm/status") != RCL_RET_OK) return false;

  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 4, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &onJointCommand,
                                     ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &enable_sub, &enable_msg, &onEnable,
                                     ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &grip_setpoint_sub, &grip_setpoint_msg,
                                     &onGripSetpoint, ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &level_sub, &level_msg, &onLevel,
                                     ON_NEW_DATA) != RCL_RET_OK) return false;
  return true;
}

void destroyEntities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  ignoreResult(rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0));
  ignoreResult(rcl_subscription_fini(&cmd_sub, &node));
  ignoreResult(rcl_subscription_fini(&enable_sub, &node));
  ignoreResult(rcl_subscription_fini(&grip_setpoint_sub, &node));
  ignoreResult(rcl_subscription_fini(&level_sub, &node));
  ignoreResult(rcl_publisher_fini(&feedback_pub, &node));
  ignoreResult(rcl_publisher_fini(&measured_pub, &node));
  ignoreResult(rcl_publisher_fini(&force_pub, &node));
  ignoreResult(rcl_publisher_fini(&distance_pub, &node));
  ignoreResult(rcl_publisher_fini(&pitch_pub, &node));
  ignoreResult(rcl_publisher_fini(&vibration_pub, &node));
  ignoreResult(rcl_publisher_fini(&status_pub, &node));
  ignoreResult(rclc_executor_fini(&executor));
  ignoreResult(rcl_node_fini(&node));
  ignoreResult(rclc_support_fini(&support));
}

// Connects, reconnects after the agent restarts, and spins the executor.
void runAgentStateMachine() {
  static uint32_t last_ping_ms = 0;
  const uint32_t now = millis();

  switch (agent_state) {
    case AgentState::WAITING:
      if (now - last_ping_ms >= 500) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) agent_state = AgentState::AVAILABLE;
      }
      break;
    case AgentState::AVAILABLE:
      if (createEntities()) {
        agent_state = AgentState::CONNECTED;
        Serial.println("[ros] connected to agent");
      } else {
        destroyEntities();
        agent_state = AgentState::WAITING;
      }
      break;
    case AgentState::CONNECTED:
      if (now - last_ping_ms >= AGENT_PING_PERIOD_MS) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
          agent_state = AgentState::DISCONNECTED;
          break;
        }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));
      break;
    case AgentState::DISCONNECTED:
      Serial.println("[ros] agent lost, holding position");
      motion.hold();
      destroyEntities();
      agent_state = AgentState::WAITING;
      break;
  }
}

// ------------------------------------------------------------ control loop
void controlStep(float dt) {
  // 1. Sensors.
  fsr.update(dt);
  imu.update(dt);
  tof.poll();
  feedback.read(dt);

  // 2. Trajectory: where every joint should be now.
  motion.update(dt);
  for (int j = 0; j < NUM_JOINTS; ++j) setpoint[j] = motion.position(j);

  // 3. Task loops take over single joints; the profile is moved along so it
  //    continues smoothly from there when the loop lets go.
  setpoint[GRIPPER] = grip_loop.update(setpoint[GRIPPER], motion.target(GRIPPER), fsr.value(), dt);
  if (grip_loop.holding()) motion.setPosition(GRIPPER, setpoint[GRIPPER]);

  if (level_loop.active() && imu.present() && enabled) {
    setpoint[WRIST_PITCH] = level_loop.update(setpoint[WRIST_PITCH], setpoint[SHOULDER],
                                              setpoint[ELBOW], imu.pitch(), dt);
    motion.setPosition(WRIST_PITCH, setpoint[WRIST_PITCH]);
  }

  // 4. Joint position loop on every joint with a feedback wire, then output.
  for (int j = 0; j < NUM_JOINTS; ++j) {
    setpoint[j] = ServoMotion::clampToJoint(j, setpoint[j]);
    motion.write(j, feedback.correct(j, setpoint[j], motion.velocity(j), dt));
    if (feedback.stalled(j)) {
      // Blocked: stop pushing. Take the real position as the new target.
      Serial.printf("[arm] %s stalled at %.0f deg (wanted %.0f), giving way\n", JOINTS[j].name,
                    feedback.measured(j), setpoint[j]);
      motion.retarget(j, feedback.measured(j));
      feedback.reset(j);
      stall_flag_until_ms = millis() + 2000;
    }
  }
}

uint8_t computeStatus() {
  uint8_t bits = 0;
  if (FSR_ENABLED && fsr.value() > GRIP_FORCE_LIMIT) bits |= 1u << STATUS_GRIP_FORCE_LIMIT;
  if (imu.present() && imu.vibration() > VIBRATION_ALARM_G) bits |= 1u << STATUS_VIBRATION;
  if (timed_out) bits |= 1u << STATUS_COMMAND_TIMEOUT;
  if (static_cast<int32_t>(stall_flag_until_ms - millis()) > 0) bits |= 1u << STATUS_JOINT_STALL;
  return bits;
}

void publishFloat(rcl_publisher_t& pub, float value) {
  float_msg.data = value;
  ignoreResult(rcl_publish(&pub, &float_msg, nullptr));
}

void publishTelemetry(uint32_t now) {
  static uint32_t last_feedback_ms = 0, last_sensor_ms = 0, last_imu_ms = 0, last_status_ms = 0;

  if (now - last_feedback_ms >= FEEDBACK_PERIOD_MS) {
    last_feedback_ms = now;
    for (int i = 0; i < NUM_JOINTS; ++i) feedback_data[i] = setpoint[i];
    ignoreResult(rcl_publish(&feedback_pub, &feedback_msg, nullptr));
    if (feedback.any()) {
      for (int i = 0; i < NUM_JOINTS; ++i) measured_data[i] = feedback.measured(i);
      ignoreResult(rcl_publish(&measured_pub, &measured_msg, nullptr));
    }
  }
  if (now - last_sensor_ms >= SENSOR_PERIOD_MS) {
    last_sensor_ms = now;
    if (FSR_ENABLED) publishFloat(force_pub, fsr.value());
    if (tof.present()) publishFloat(distance_pub, tof.distanceMm());
  }
  if (imu.present() && now - last_imu_ms >= IMU_PERIOD_MS) {
    last_imu_ms = now;
    publishFloat(pitch_pub, imu.pitch());
    publishFloat(vibration_pub, imu.vibration());
  }
  const uint8_t bits = computeStatus();
  if (bits != status_bits || now - last_status_ms >= STATUS_PERIOD_MS) {
    status_bits = bits;
    last_status_ms = now;
    status_msg.data = bits;
    ignoreResult(rcl_publish(&status_pub, &status_msg, nullptr));
  }
}

const char* agentStateName() {
  switch (agent_state) {
    case AgentState::WAITING: return "WAITING";
    case AgentState::AVAILABLE: return "STARTING";
    case AgentState::CONNECTED: return "CONNECTED";
    case AgentState::DISCONNECTED: return "LOST";
  }
  return "?";
}

const char* motionStateName() {
  if (!enabled) return "DISABLED";
  if (timed_out) return "HOLD";
  return motion.moving() ? "MOVING" : "READY";
}

void updateDisplay() {
  static char grip[22], sensors[22];
  if (FSR_ENABLED) {
    snprintf(grip, sizeof(grip), "Grip:  %.2f %s", fsr.value(),
             grip_loop.holding() ? "HOLD" : "free");
  } else {
    snprintf(grip, sizeof(grip), "Grip:  no FSR");
  }
  char dist[8] = "--";
  if (tof.present() && isfinite(tof.distanceMm())) {
    snprintf(dist, sizeof(dist), "%d", static_cast<int>(tof.distanceMm()));
  }
  if (imu.present()) {
    snprintf(sensors, sizeof(sensors), "Lvl %s P%+.0f D%s", level_loop.active() ? "on" : "off",
             imu.pitch(), dist);
  } else {
    snprintf(sensors, sizeof(sensors), "Dist: %s mm", dist);
  }
  display.show({agentStateName(), motionStateName(), command_hz, grip, sensors});
}

}  // namespace

void setup() {
  Serial.begin(115200);  // USB: debug logs only
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);

  // I2C scan, so a wiring fault shows up in the boot log instead of as a
  // silent arm. The PCA9685 is the one part the arm cannot run without.
  Serial.print("[i2c] devices:");
  bool pca_found = false;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      if (addr == ADDR_PCA9685) pca_found = true;
    }
  }
  Serial.println();
  Serial.println(pca_found ? "[servo] PCA9685 found"
                           : "[servo] no PCA9685 at 0x40: check its VCC, GND, SDA, SCL wires");

  display.begin();
  motion.begin();  // moves to home pose
  feedback.begin();
  fsr.begin();
  grip_loop.begin();
  level_loop.begin();
  for (int j = 0; j < NUM_JOINTS; ++j) setpoint[j] = motion.position(j);

  if (imu.begin()) {
    delay(500);  // let the arm settle after the jump to home
    imu.calibrateGyro(200);
    Serial.println("[imu] MPU6050 found, gyro calibrated");
  } else {
    Serial.println("[imu] no MPU6050: levelling and vibration off");
  }
  Serial.println(tof.begin() ? "[tof] VL53L0X found" : "[tof] no VL53L0X: distance off");
  Serial.println(FSR_ENABLED ? "[grip] force loop ready" : "[grip] FSR disabled in config.h");
  if (feedback.any()) Serial.println("[arm] joint position feedback on");

  initMessageBuffers();
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  set_microros_serial_transports(Serial2);
  Serial.println("[arm] RoboMimic arm_controller started, waiting for agent");
}

void loop() {
  runAgentStateMachine();

  // Read the clock after spinning: a command callback in there sets
  // last_cmd_ms = millis(), and an earlier `now` would make now - last_cmd_ms
  // wrap around to ~4e9 and trip the timeout on every command.
  const uint32_t now = millis();

  // Command timeout: freeze in place instead of finishing a stale move.
  if (!timed_out && now - last_cmd_ms > COMMAND_TIMEOUT_MS) {
    timed_out = true;
    motion.hold();
    Serial.println("[arm] command timeout, holding");
  }

  static uint32_t last_motion_ms = now;
  if (now - last_motion_ms >= MOTION_PERIOD_MS) {
    controlStep((now - last_motion_ms) / 1000.0f);
    last_motion_ms = now;
  }

  if (agent_state == AgentState::CONNECTED) publishTelemetry(now);

  static uint32_t last_rate_ms = 0;
  if (now - last_rate_ms >= 1000) {
    last_rate_ms = now;
    command_hz = cmd_count;
    cmd_count = 0;
  }

  static uint32_t last_display_ms = 0;
  if (now - last_display_ms >= DISPLAY_PERIOD_MS) {
    last_display_ms = now;
    updateDisplay();
  }
}
