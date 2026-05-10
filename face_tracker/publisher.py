#!/usr/bin/env python3
"""
Face Tracker Publisher — runs on the Raspberry Pi.

Published topics
  /face_tracker/image          sensor_msgs/Image         annotated frame
  /face_tracker/detections     face_tracker/FaceDetections  all faces
  /face_tracker/servo_state    geometry_msgs/Point        x=pan °, y=tilt °
  /face_tracker/tracking       std_msgs/Bool              True when locked on a face

Subscribed topics
  /face_tracker/servo_cmd      geometry_msgs/Point        manual delta pan/tilt (°)
  /face_tracker/enable         std_msgs/Bool              pause / resume tracking
"""

import os
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Header

try:
    from picamera2 import Picamera2
    from picamera2.devices import Hailo
    from libcamera import Transform
    HAS_PI_LIBS = True
except ImportError:
    HAS_PI_LIBS = False

PERIOD_NS = 20_000_000
PWM0_PATH = '/sys/class/pwm/pwmchip0/pwm0'   # TILT
PWM1_PATH = '/sys/class/pwm/pwmchip0/pwm1'   # PAN


# ---------------------------------------------------------------------------
class ServoController:
    def __init__(self, angle_min: float, angle_max: float):
        self.pan_angle  = 0.0
        self.tilt_angle = 0.0
        self.angle_min  = angle_min
        self.angle_max  = angle_max
        self._lock      = threading.Lock()
        self._init_pwm()

    def _write(self, path, name, val):
        with open(f'{path}/{name}', 'w') as f:
            f.write(str(val))

    def _export(self, chip, ch):
        path = f'{chip}/pwm{ch}'
        if not os.path.exists(path):
            with open(f'{chip}/export', 'w') as f:
                f.write(str(ch))
            time.sleep(0.2)

    def _init_pwm(self):
        self._export('/sys/class/pwm/pwmchip0', 0)
        self._export('/sys/class/pwm/pwmchip0', 1)
        for p in (PWM0_PATH, PWM1_PATH):
            self._write(p, 'period',     PERIOD_NS)
            self._write(p, 'duty_cycle', 0)
            self._write(p, 'enable',     1)
        self._apply()

    def _us(self, deg: float) -> int:
        return int(1000 + deg * (1000 / 180))

    def _apply(self):
        self._write(PWM0_PATH, 'duty_cycle', self._us(self.tilt_angle) * 1000)
        self._write(PWM1_PATH, 'duty_cycle', self._us(self.pan_angle)  * 1000)

    def move(self, d_pan: float, d_tilt: float, min_delta: float = 0.1):
        with self._lock:
            new_pan  = float(max(self.angle_min, min(self.angle_max, self.pan_angle  + d_pan)))
            new_tilt = float(max(self.angle_min, min(self.angle_max, self.tilt_angle + d_tilt)))
            changed  = False
            if abs(new_pan  - self.pan_angle)  >= min_delta:
                self.pan_angle  = new_pan;  changed = True
            if abs(new_tilt - self.tilt_angle) >= min_delta:
                self.tilt_angle = new_tilt; changed = True
            if changed:
                self._apply()

    def shutdown(self):
        for p in (PWM0_PATH, PWM1_PATH):
            self._write(p, 'enable', 0)


# ---------------------------------------------------------------------------
def decode_scrfd(outputs, img_w, img_h, thresh, nms_thresh):
    strides = [8, 16, 32]
    grouped = {}
    for _, v in outputs.items():
        h = v.shape[0]
        grouped.setdefault(h, {})
        c = v.shape[2]
        if c == 2: grouped[h]['score'] = v
        elif c == 8: grouped[h]['bbox'] = v

    all_boxes, all_scores = [], []
    for si, (fh, layers) in enumerate(sorted(grouped.items(), reverse=True)):
        if 'score' not in layers or 'bbox' not in layers:
            continue
        scores, bboxes = layers['score'], layers['bbox']
        fw     = scores.shape[1]
        stride = strides[si]
        yy, xx = np.mgrid[:fh, :fw]
        cx = (xx.astype(np.float32) + 0.5) * stride
        cy = (yy.astype(np.float32) + 0.5) * stride
        for a in range(2):
            s    = scores[:, :, a]
            mask = s > thresh
            if not np.any(mask): continue
            sc  = s[mask]
            idx = a * 4
            l   = bboxes[:, :, idx    ][mask] * stride
            t   = bboxes[:, :, idx + 1][mask] * stride
            r   = bboxes[:, :, idx + 2][mask] * stride
            b   = bboxes[:, :, idx + 3][mask] * stride
            x0  = ((cx[mask] - l) / 640 * img_w).astype(np.int32)
            y0  = ((cy[mask] - t) / 640 * img_h).astype(np.int32)
            x1  = ((cx[mask] + r) / 640 * img_w).astype(np.int32)
            y1  = ((cy[mask] + b) / 640 * img_h).astype(np.int32)
            all_boxes.append(np.stack([x0, y0, x1, y1], axis=1))
            all_scores.append(sc)

    if not all_boxes:
        return []
    boxes  = np.vstack(all_boxes).astype(np.float32)
    scores = np.concatenate(all_scores).astype(np.float32)
    idxs   = cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), thresh, nms_thresh)
    return [(int(boxes[int(i)][0]), int(boxes[int(i)][1]),
             int(boxes[int(i)][2]), int(boxes[int(i)][3]),
             float(scores[int(i)])) for i in idxs]


# ---------------------------------------------------------------------------
class FaceTrackerPublisher(Node):
    def __init__(self):
        super().__init__('face_tracker_publisher')

        self.declare_parameter('frame_width',   1280)
        self.declare_parameter('frame_height',  960)
        self.declare_parameter('threshold',     0.5)
        self.declare_parameter('nms_threshold', 0.4)
        self.declare_parameter('kp',            0.03)
        self.declare_parameter('min_delta_deg', 0.1)
        self.declare_parameter('pan_dir',       -1)
        self.declare_parameter('tilt_dir',       1)
        self.declare_parameter('angle_min',     -60.0)
        self.declare_parameter('angle_max',      60.0)
        self.declare_parameter('model_path',
                               '/usr/share/hailo-models/scrfd_2.5g_h8l.hef')
        self.declare_parameter('jpeg_quality',  80)

        p = self.get_parameters([
            'frame_width', 'frame_height', 'threshold', 'nms_threshold',
            'kp', 'min_delta_deg', 'pan_dir', 'tilt_dir',
            'angle_min', 'angle_max', 'model_path', 'jpeg_quality',
        ])
        self.fw, self.fh          = p[0].value, p[1].value
        self.thresh, self.nms_t   = p[2].value, p[3].value
        self.kp, self.min_delta   = p[4].value, p[5].value
        self.pan_dir, self.tilt_dir = p[6].value, p[7].value
        self.a_min, self.a_max    = p[8].value, p[9].value
        self.model_path           = p[10].value
        self.jpeg_q               = p[11].value

        zw = self.fw // 12;  zh = self.fh // 18
        self.zx0 = (self.fw - zw) // 2;  self.zy0 = (self.fh - zh) // 2
        self.zx1 = self.zx0 + zw;        self.zy1 = self.zy0 + zh
        self.cx  = self.fw // 2;         self.cy  = self.fh // 2

        self.img_pub   = self.create_publisher(Image, '/face_tracker/image',       10)
        self.srv_pub   = self.create_publisher(Point, '/face_tracker/servo_state', 10)
        self.trk_pub   = self.create_publisher(Bool,  '/face_tracker/tracking',    10)

        try:
            from face_tracker.msg import FaceDetections, FaceBox
            self.det_pub      = self.create_publisher(FaceDetections,
                                                       '/face_tracker/detections', 10)
            self._FaceDetections = FaceDetections
            self._FaceBox        = FaceBox
        except ImportError:
            self.det_pub         = None
            self._FaceDetections = None
            self._FaceBox        = None
            self.get_logger().warn('Custom msgs not built — /face_tracker/detections disabled')

        self.create_subscription(Point, '/face_tracker/servo_cmd',  self._cmd_cb,    10)
        self.create_subscription(Bool,  '/face_tracker/enable',     self._enable_cb, 10)

        self._bridge   = CvBridge()
        self._enabled  = True
        self._servo    = None

        if not HAS_PI_LIBS:
            self.get_logger().error(
                'picamera2 / Hailo not found — this node must run on the Raspberry Pi.')
            return

        threading.Thread(target=self._loop, daemon=True).start()
        self.get_logger().info('FaceTrackerPublisher started')

    # ------------------------------------------------------------------
    def _loop(self):
        self._servo = ServoController(self.a_min, self.a_max)
        hailo       = Hailo(self.model_path)
        mh, mw, _   = hailo.get_input_shape()

        cam = Picamera2()
        cam.configure(cam.create_preview_configuration(
            main  ={'size': (self.fw, self.fh), 'format': 'RGB888'},
            lores ={'size': (mw, mh),           'format': 'RGB888'},
            transform=Transform(hflip=True, vflip=True),
        ))
        cam.start()
        time.sleep(1)
        self.get_logger().info(f'Camera {self.fw}×{self.fh}  model {mw}×{mh}')

        while rclpy.ok():
            frame  = cam.capture_array()
            lores  = cam.capture_array('lores')
            result = hailo.run(lores)
            h, w   = frame.shape[:2]

            faces = decode_scrfd(result, w, h, self.thresh, self.nms_t) \
                    if isinstance(result, dict) else []
            best  = max(faces, key=lambda f: (f[2]-f[0])*(f[3]-f[1])) \
                    if faces else None

            if best and self._enabled:
                x0, y0, x1, y1, _ = best
                ex = (x0+x1)//2 - self.cx
                ey = (y0+y1)//2 - self.cy
                if not (self.zx0 <= (x0+x1)//2 <= self.zx1) or \
                   not (self.zy0 <= (y0+y1)//2 <= self.zy1):
                    self._servo.move(
                        self.kp * ex * self.pan_dir,
                        self.kp * ey * self.tilt_dir,
                        self.min_delta,
                    )

            self._publish(frame, faces, best)

        cam.stop()
        if self._servo:
            self._servo.shutdown()

    # ------------------------------------------------------------------
    def _publish(self, frame, faces, best):
        now = self.get_clock().now().to_msg()

        cv2.rectangle(frame, (self.zx0, self.zy0), (self.zx1, self.zy1),
                      (0, 215, 255), 2)
        for (x0, y0, x1, y1, sc) in faces:
            col = (0, 255, 0) if (best and (x0,y0,x1,y1)==best[:4]) else (160,160,160)
            cv2.rectangle(frame, (x0, y0), (x1, y1), col, 2)
            cv2.putText(frame, f'{sc:.0%}', (x0, y0-6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        if self._servo:
            cv2.putText(frame,
                        f'Pan {self._servo.pan_angle:+.1f}°  '
                        f'Tilt {self._servo.tilt_angle:+.1f}°',
                        (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,215,255), 2)

        bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        self.img_pub.publish(self._bridge.cv2_to_imgmsg(bgr, encoding='bgr8'))

        if self._servo:
            sp = Point(); sp.x = self._servo.pan_angle; sp.y = self._servo.tilt_angle
            self.srv_pub.publish(sp)

        tb = Bool(); tb.data = best is not None
        self.trk_pub.publish(tb)

        if self.det_pub and self._FaceDetections:
            msg = self._FaceDetections()
            hdr = Header(); hdr.stamp = now; hdr.frame_id = 'camera'
            msg.header = hdr; msg.count = len(faces)
            for (x0, y0, x1, y1, sc) in faces:
                fb = self._FaceBox()
                fb.x0 = x0; fb.y0 = y0; fb.x1 = x1; fb.y1 = y1
                fb.confidence = float(sc)
                fb.is_target  = best is not None and (x0,y0,x1,y1) == best[:4]
                msg.faces.append(fb)
            self.det_pub.publish(msg)

    # ------------------------------------------------------------------
    def _cmd_cb(self, msg: Point):
        if self._servo:
            self._servo.move(msg.x, msg.y, min_delta=0.0)

    def _enable_cb(self, msg: Bool):
        self._enabled = msg.data
        self.get_logger().info(f'Tracking {"ON" if msg.data else "OFF"}')

    def destroy_node(self):
        if self._servo:
            self._servo.shutdown()
        super().destroy_node()


# ---------------------------------------------------------------------------
def main():
    rclpy.init()
    node = FaceTrackerPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
