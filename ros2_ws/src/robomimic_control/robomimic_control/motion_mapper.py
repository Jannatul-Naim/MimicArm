"""motion_mapper: /human/arm_angles -> /teleop/joint_targets. Owner: M4.

Calibration (ranges, smoothing) comes from robomimic_bringup/config/calibration.yaml.
When tracking is lost nothing is published, so the ESP32's command timeout
makes the arm hold its position.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray

from robomimic_control.mapping import ArmMapper

DEFAULT_HOME = [90.0, 90.0, 90.0, 90.0, 90.0, 60.0]


class MotionMapper(Node):

    def __init__(self):
        super().__init__('motion_mapper')
        self.declare_parameter('human_min', [-45.0, 10.0, 0.0, -60.0, -90.0, 0.0])
        self.declare_parameter('human_max', [45.0, 170.0, 140.0, 60.0, 90.0, 1.0])
        self.declare_parameter('robot_min', [45.0, 45.0, 45.0, 45.0, 45.0, 60.0])
        self.declare_parameter('robot_max', [135.0, 135.0, 135.0, 135.0, 135.0, 120.0])
        self.declare_parameter('home', DEFAULT_HOME)
        self.declare_parameter('alpha', 0.25)
        self.declare_parameter('deadband_deg', 1.0)
        self.declare_parameter('grip_close_above', 0.6)
        self.declare_parameter('grip_open_below', 0.4)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.mapper = ArmMapper(
            p('human_min'), p('human_max'), p('robot_min'), p('robot_max'), p('home'),
            alpha=p('alpha'), deadband_deg=p('deadband_deg'),
            grip_close_above=p('grip_close_above'), grip_open_below=p('grip_open_below'))

        self.pub = self.create_publisher(
            Float32MultiArray, 'teleop/joint_targets', qos_profile_sensor_data)
        self.create_subscription(
            Float32MultiArray, 'human/arm_angles', self.on_angles, qos_profile_sensor_data)
        self.tracking = None
        self.get_logger().info('motion_mapper started')

    def on_angles(self, msg):
        out = self.mapper.update(list(msg.data))
        tracking = out is not None
        if tracking != self.tracking:
            self.tracking = tracking
            self.get_logger().info('tracking ' + ('acquired' if tracking else 'lost, arm holds'))
        if out is not None:
            self.pub.publish(Float32MultiArray(data=[float(v) for v in out]))


def main(args=None):
    rclpy.init(args=args)
    node = MotionMapper()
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
