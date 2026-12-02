"""arm_tracker: webcam + MediaPipe -> /human/arm_angles. Owner: M3.

Tracks the person's RIGHT arm and hand. Stand facing the camera with the
whole upper body in view and raise the arm out to the side (not towards the
camera): a single webcam only sees movement across the image plane.

Publishes
    /human/arm_angles  std_msgs/Float32MultiArray  see geometry.py for layout
    /tracker/image     sensor_msgs/Image           annotated, downscaled (bgr8)
"""

import math
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from robomimic_vision import geometry

# MediaPipe Pose landmark indices (person's own left/right)
L_SHOULDER, R_SHOULDER, R_ELBOW, R_WRIST, R_HIP = 11, 12, 14, 16, 24
ARM_POINTS = (R_SHOULDER, R_ELBOW, R_WRIST, L_SHOULDER, R_HIP)
LABELS = ('base', 'shoulder', 'elbow', 'wrist', 'roll', 'grip')


class ArmTracker(Node):

    def __init__(self):
        super().__init__('arm_tracker')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('min_visibility', 0.5)
        self.declare_parameter('model_complexity', 0)  # 0 = fastest pose model
        self.declare_parameter('image_every_n', 2)      # publish every Nth frame
        self.declare_parameter('image_scale', 0.5)      # 0.5 -> 320x240

        p = self.get_parameter
        self.min_vis = p('min_visibility').value
        self.image_every_n = max(1, p('image_every_n').value)
        self.image_scale = p('image_scale').value

        self.cap = cv2.VideoCapture(p('camera_index').value)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, p('width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, p('height').value)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always process the newest frame
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {p('camera_index').value}")

        complexity = p('model_complexity').value
        self.pose = mp.solutions.pose.Pose(
            model_complexity=complexity,
            min_detection_confidence=0.5, min_tracking_confidence=0.5)
        self.hands = mp.solutions.hands.Hands(
            max_num_hands=2, model_complexity=0,
            min_detection_confidence=0.5, min_tracking_confidence=0.5)
        self.draw = mp.solutions.drawing_utils

        self.angles_pub = self.create_publisher(
            Float32MultiArray, 'human/arm_angles', qos_profile_sensor_data)
        # Reliable, depth 1: works with both reliable subscribers
        # (web_video_server, rqt) and best-effort ones.
        self.image_pub = self.create_publisher(Image, 'tracker/image', 1)

        self.frame_count = 0
        self.fps_t0 = time.monotonic()
        self.fps = 0.0
        self.timer = self.create_timer(1.0 / p('fps').value, self.on_timer)
        self.get_logger().info('arm_tracker started')

    def on_timer(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('camera read failed', throttle_duration_sec=2.0)
            return
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        pose_res = self.pose.process(rgb)
        hands_res = self.hands.process(rgb)

        angles = [math.nan] * 6
        tracked = False
        if pose_res.pose_landmarks:
            lm = pose_res.pose_landmarks.landmark
            if all(lm[i].visibility >= self.min_vis for i in ARM_POINTS):
                tracked = True
                pt = {i: np.array([lm[i].x * w, lm[i].y * h]) for i in ARM_POINTS}
                hands = [np.array([[q.x * w, q.y * h] for q in hl.landmark])
                         for hl in (hands_res.multi_hand_landmarks or [])]
                forearm = np.linalg.norm(pt[R_WRIST] - pt[R_ELBOW])
                hand = geometry.pick_hand(hands, pt[R_WRIST], max_dist=forearm)
                angles = geometry.arm_angles(
                    pt[R_SHOULDER], pt[R_ELBOW], pt[R_WRIST],
                    pt[R_HIP], pt[L_SHOULDER], hand)

        # Always publish: all-NaN tells the mapper that tracking is lost.
        self.angles_pub.publish(Float32MultiArray(data=[float(a) for a in angles]))

        self.frame_count += 1
        now = time.monotonic()
        if now - self.fps_t0 >= 1.0:
            self.fps = self.frame_count / (now - self.fps_t0)
            self.frame_count = 0
            self.fps_t0 = now

        if self.frame_count % self.image_every_n == 0 and self.image_pub.get_subscription_count():
            self.publish_image(frame, pose_res, hands_res, angles, tracked)

    def publish_image(self, frame, pose_res, hands_res, angles, tracked):
        if pose_res.pose_landmarks:
            self.draw.draw_landmarks(
                frame, pose_res.pose_landmarks, mp.solutions.pose.POSE_CONNECTIONS)
        for hl in hands_res.multi_hand_landmarks or []:
            self.draw.draw_landmarks(frame, hl, mp.solutions.hands.HAND_CONNECTIONS)

        if tracked:
            text = '  '.join(
                f'{n} {a:.0f}' if n != 'grip' else f'{n} {a:.2f}'
                for n, a in zip(LABELS, angles) if not math.isnan(a))
            color = (0, 200, 0)
        else:
            text = 'TRACKING LOST - show your right arm'
            color = (0, 0, 255)
        cv2.putText(frame, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.putText(frame, f'{self.fps:.1f} FPS', (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        if self.image_scale != 1.0:
            frame = cv2.resize(frame, None, fx=self.image_scale, fy=self.image_scale)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.image_pub.publish(msg)

    def destroy_node(self):
        self.cap.release()
        self.pose.close()
        self.hands.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmTracker()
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
