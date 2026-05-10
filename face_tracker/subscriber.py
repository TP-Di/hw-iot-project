#!/usr/bin/env python3
"""
Face Tracker Subscriber — runs on the PC.

Subscribes to
  /face_tracker/image          sensor_msgs/Image    annotated camera frame
  /face_tracker/servo_state    geometry_msgs/Point  x=pan °, y=tilt °
  /face_tracker/tracking       std_msgs/Bool        True when locked on a face

Displays a live window with a green (tracking) or orange (searching) status bar.
Press  Q  in the window to quit.

Optional manual control (publish from any terminal):
  ros2 topic pub --once /face_tracker/enable std_msgs/Bool '{data: false}'
  ros2 topic pub --once /face_tracker/servo_cmd geometry_msgs/Point '{x: 5.0, y: 0.0, z: 0.0}'
"""

import threading

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class FaceTrackerSubscriber(Node):
    def __init__(self):
        super().__init__('face_tracker_subscriber')

        self._bridge   = CvBridge()
        self._lock     = threading.Lock()
        self._frame    = None
        self._pan      = 0.0
        self._tilt     = 0.0
        self._tracking = False

        self.create_subscription(Image, '/face_tracker/image',       self._img_cb,   10)
        self.create_subscription(Point, '/face_tracker/servo_state', self._servo_cb, 10)
        self.create_subscription(Bool,  '/face_tracker/tracking',    self._track_cb, 10)

        self.get_logger().info(
            'FaceTrackerSubscriber ready — waiting for /face_tracker/image ...')

    # ------------------------------------------------------------------
    def _img_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge: {e}')
            return

        with self._lock:
            tracking = self._tracking
            pan      = self._pan
            tilt     = self._tilt

        # Status bar at the top
        h, w = frame.shape[:2]
        bar_h = 48
        bar   = frame[:bar_h].copy()
        if tracking:
            cv2.rectangle(frame, (0, 0), (w, bar_h), (0, 80, 0), -1)
            label = f'TRACKING    Pan {pan:+.1f}   Tilt {tilt:+.1f}'
            color = (0, 255, 80)
        else:
            cv2.rectangle(frame, (0, 0), (w, bar_h), (0, 60, 120), -1)
            label = f'SEARCHING   Pan {pan:+.1f}   Tilt {tilt:+.1f}'
            color = (0, 165, 255)

        cv2.putText(frame, label, (12, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, color, 2)

        cv2.imshow('Face Tracker — PC View', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.get_logger().info('Q pressed — shutting down')
            raise KeyboardInterrupt

    def _servo_cb(self, msg: Point):
        with self._lock:
            self._pan  = msg.x
            self._tilt = msg.y

    def _track_cb(self, msg: Bool):
        with self._lock:
            self._tracking = msg.data

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


# ---------------------------------------------------------------------------
def main():
    rclpy.init()
    node = FaceTrackerSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
