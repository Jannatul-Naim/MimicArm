// RoboMimic — ESP32 arm controller (micro-ROS node "arm_controller").
// Owner: M2.
//
// Update 1 scope:
//   subscribes  /arm/joint_commands  std_msgs/Float32MultiArray  6 angles (deg)
//   subscribes  /arm/enable          std_msgs/Bool               false = freeze
//   publishes   /arm/joint_feedback  std_msgs/Float32MultiArray  6 angles (deg)
//
// micro-ROS talks to the agent on the Pi over UART2 (GPIO16/17). USB Serial
// is kept free for debug logs. Motion runs in loop() independently of ROS, so
// the arm keeps holding its position if the Pi or the agent goes away.

#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>

#include "config.h"
#include "pins.h"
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

// ---------------------------------------------------------------- micro-ROS
enum class AgentState { WAITING, AVAILABLE, CONNECTED, DISCONNECTED };
AgentState agent_state = AgentState::WAITING;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;
rcl_subscription_t cmd_sub;
rcl_subscription_t enable_sub;
rcl_publisher_t feedback_pub;

// micro-ROS never allocates at runtime: every message buffer is static.
std_msgs__msg__Float32MultiArray cmd_msg;
float cmd_data[NUM_JOINTS];
constexpr int MAX_DIMS = 2;
std_msgs__msg__MultiArrayDimension cmd_dims[MAX_DIMS];
char cmd_dim_labels[MAX_DIMS][16];

std_msgs__msg__Bool enable_msg;

std_msgs__msg__Float32MultiArray feedback_msg;
float feedback_data[NUM_JOINTS];

// ------------------------------------------------------------- arm state
bool enabled = true;          // /arm/enable
bool timed_out = true;        // no fresh command -> holding
uint32_t last_cmd_ms = 0;
uint32_t cmd_count = 0;       // commands received this second
int command_hz = 0;

void initMessageBuffers() {
  cmd_msg.data.data = cmd_data;
  cmd_msg.data.size = 0;
  cmd_msg.data.capacity = NUM_JOINTS;
  // Room for a small layout in case a publisher fills it in.
  for (int i = 0; i < MAX_DIMS; ++i) {
    cmd_dims[i].label.data = cmd_dim_labels[i];
    cmd_dims[i].label.size = 0;
    cmd_dims[i].label.capacity = sizeof(cmd_dim_labels[i]);
  }
  cmd_msg.layout.dim.data = cmd_dims;
  cmd_msg.layout.dim.size = 0;
  cmd_msg.layout.dim.capacity = MAX_DIMS;

  feedback_msg.data.data = feedback_data;
  feedback_msg.data.size = NUM_JOINTS;
  feedback_msg.data.capacity = NUM_JOINTS;
  feedback_msg.layout.dim.data = nullptr;
  feedback_msg.layout.dim.size = 0;
  feedback_msg.layout.dim.capacity = 0;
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

bool createEntities() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, nullptr, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "arm_controller", "", &support) != RCL_RET_OK) return false;

  // Joint commands arrive ~20 Hz; a lost one is replaced by the next, so
  // best-effort avoids retransmission delays on the serial link.
  if (rclc_subscription_init_best_effort(
          &cmd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
          "arm/joint_commands") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(
          &enable_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
          "arm/enable") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(
          &feedback_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
          "arm/joint_feedback") != RCL_RET_OK) return false;

  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &onJointCommand,
                                     ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &enable_sub, &enable_msg, &onEnable,
                                     ON_NEW_DATA) != RCL_RET_OK) return false;
  return true;
}

void destroyEntities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  ignoreResult(rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0));
  ignoreResult(rcl_subscription_fini(&cmd_sub, &node));
  ignoreResult(rcl_subscription_fini(&enable_sub, &node));
  ignoreResult(rcl_publisher_fini(&feedback_pub, &node));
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

}  // namespace

void setup() {
  Serial.begin(115200);  // USB: debug logs only
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);

  display.begin();
  motion.begin();  // moves to home pose
  initMessageBuffers();

  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  set_microros_serial_transports(Serial2);
  Serial.println("[arm] RoboMimic arm_controller started, waiting for agent");
}

void loop() {
  const uint32_t now = millis();

  runAgentStateMachine();

  // Command timeout: freeze in place instead of finishing a stale move.
  if (!timed_out && now - last_cmd_ms > COMMAND_TIMEOUT_MS) {
    timed_out = true;
    motion.hold();
    Serial.println("[arm] command timeout, holding");
  }

  static uint32_t last_motion_ms = now;
  if (now - last_motion_ms >= MOTION_PERIOD_MS) {
    motion.update((now - last_motion_ms) / 1000.0f);
    last_motion_ms = now;
  }

  static uint32_t last_feedback_ms = 0;
  if (agent_state == AgentState::CONNECTED && now - last_feedback_ms >= FEEDBACK_PERIOD_MS) {
    last_feedback_ms = now;
    for (int i = 0; i < NUM_JOINTS; ++i) feedback_data[i] = motion.current(i);
    ignoreResult(rcl_publish(&feedback_pub, &feedback_msg, nullptr));
  }

  static uint32_t last_rate_ms = 0;
  if (now - last_rate_ms >= 1000) {
    last_rate_ms = now;
    command_hz = cmd_count;
    cmd_count = 0;
  }

  static uint32_t last_display_ms = 0;
  if (now - last_display_ms >= DISPLAY_PERIOD_MS) {
    last_display_ms = now;
    display.show({agentStateName(), motionStateName(), command_hz});
  }
}
