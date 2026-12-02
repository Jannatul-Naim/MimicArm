"""mode_manager v1: picks which target stream drives the arm. Owner: M5.

    teleop  <- /teleop/joint_targets  (motion_mapper)
    manual  <- /manual/joint_targets  (dashboard sliders; terminal for now)
    auto    <- /auto/joint_targets    (autonomous_planner, Update 3)

The active stream is forwarded to /arm/joint_commands (ESP32).
Switch mode:   ros2 topic pub --once /dashboard/mode std_msgs/msg/String "{data: manual}"
Stop / resume: ros2 topic pub --once /dashboard/enable std_msgs/msg/Bool "{data: false}"
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32MultiArray, String

MODES = ('teleop', 'manual', 'auto')


class ModeManager(Node):

    def __init__(self):
        super().__init__('mode_manager')
        self.declare_parameter('initial_mode', 'teleop')
        mode = self.get_parameter('initial_mode').value
        self.mode = mode if mode in MODES else 'teleop'
        self.enabled = True

        self.cmd_pub = self.create_publisher(
            Float32MultiArray, 'arm/joint_commands', qos_profile_sensor_data)
        self.enable_pub = self.create_publisher(Bool, 'arm/enable', 10)
        self.mode_pub = self.create_publisher(String, 'robomimic/mode', 10)

        for source in MODES:
            self.create_subscription(
                Float32MultiArray, f'{source}/joint_targets',
                lambda msg, s=source: self.on_targets(s, msg), qos_profile_sensor_data)
        self.create_subscription(String, 'dashboard/mode', self.on_mode, 10)
        self.create_subscription(Bool, 'dashboard/enable', self.on_enable, 10)

        # Re-send state every second so a reconnecting ESP32 or dashboard catches up.
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(f'mode_manager started in {self.mode} mode')

    def on_targets(self, source, msg):
        if source != self.mode or not self.enabled:
            return
        if len(msg.data) != 6 or any(math.isnan(v) or math.isinf(v) for v in msg.data):
            self.get_logger().warn(f'bad {source} targets ignored', throttle_duration_sec=2.0)
            return
        self.cmd_pub.publish(msg)

    def on_mode(self, msg):
        if msg.data not in MODES:
            self.get_logger().warn(f'unknown mode "{msg.data}", use one of {MODES}')
            return
        if msg.data != self.mode:
            self.mode = msg.data
            self.get_logger().info(f'mode -> {self.mode}')
            self.publish_state()

    def on_enable(self, msg):
        if msg.data != self.enabled:
            self.enabled = msg.data
            self.get_logger().info('arm ' + ('enabled' if self.enabled else 'stopped (holding)'))
            self.publish_state()

    def publish_state(self):
        self.enable_pub.publish(Bool(data=self.enabled))
        self.mode_pub.publish(String(data=self.mode))


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
