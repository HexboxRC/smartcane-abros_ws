#!/usr/bin/env python3
"""
ab_object_detection/detector_node_v2.py

MobileNetSSD object detector.
- Captures frames from USB/Pi camera via OpenCV
- Runs MobileNetSSD inference
- Publishes detections as JSON string including per-object horizontal angles
  so the fuser_node can match them to LiDAR points
- Publishes annotated image for RViz/debug

Topics published:
  /camera/detections       (std_msgs/String)   JSON detection results
  /camera/image_annotated  (sensor_msgs/Image)  annotated frame (optional)

Parameters: see detector.yaml
"""

import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from cv_bridge import CvBridge
    CV_BRIDGE_OK = True
except ImportError:
    CV_BRIDGE_OK = False


# MobileNetSSD labels
CLASSES = [
    "background", "aeroplane", "bicycle", "bird", "boat",
    "bottle", "bus", "car", "cat", "chair", "cow", "diningtable",
    "dog", "horse", "motorbike", "person", "pottedplant",
    "sheep", "sofa", "train", "tvmonitor"
]

# Indoor-relevant subset — extend as needed
RELEVANT_CLASSES = {
    "person", "chair", "sofa", "diningtable", "tvmonitor",
    "bottle", "pottedplant", "dog", "cat"
}

# Friendly display names for TTS
FRIENDLY_NAMES = {
    "diningtable": "dining table",
    "tvmonitor":   "TV",
    "pottedplant": "potted plant",
}


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector_node_v2')

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter('camera_index',           0)
        self.declare_parameter('image_width',            640)
        self.declare_parameter('image_height',           480)
        self.declare_parameter('camera_fov_h_deg',       62.0)   # typical USB webcam
        self.declare_parameter('confidence_threshold',   0.45)
        self.declare_parameter('publish_hz',             5.0)
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('model_prototxt',         '')
        self.declare_parameter('model_caffemodel',       '')

        self.cam_idx     = int(self.get_parameter('camera_index').value)
        self.img_w       = int(self.get_parameter('image_width').value)
        self.img_h       = int(self.get_parameter('image_height').value)
        self.fov_h       = math.radians(float(self.get_parameter('camera_fov_h_deg').value))
        self.conf_thresh = float(self.get_parameter('confidence_threshold').value)
        self.pub_hz      = float(self.get_parameter('publish_hz').value)
        self.pub_image   = bool(self.get_parameter('publish_annotated_image').value)

        prototxt    = str(self.get_parameter('model_prototxt').value)
        caffemodel  = str(self.get_parameter('model_caffemodel').value)

        # Resolve model paths: parameter → fallback to package share models/
        if not prototxt or not os.path.isfile(prototxt):
            prototxt = self._find_model('MobileNetSSD_deploy.prototxt')
        if not caffemodel or not os.path.isfile(caffemodel):
            caffemodel = self._find_model('MobileNetSSD_deploy.caffemodel')

        # ── Load DNN model ───────────────────────────────────────────────────
        self.get_logger().info(f'Loading model:\n  proto={prototxt}\n  caffe={caffemodel}')
        if not os.path.isfile(prototxt) or not os.path.isfile(caffemodel):
            self.get_logger().error('Model files not found. Check model_prototxt / model_caffemodel params.')
            raise FileNotFoundError('MobileNetSSD model files missing')

        self.net = cv2.dnn.readNetFromCaffe(prototxt, caffemodel)
        self.get_logger().info('Model loaded OK')

        # ── Camera ───────────────────────────────────────────────────────────
        self.cap = cv2.VideoCapture(self.cam_idx)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  self.img_w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.img_h)
        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open camera index {self.cam_idx}')
            raise RuntimeError('Camera unavailable')

        # ── Publishers ───────────────────────────────────────────────────────
        self.det_pub = self.create_publisher(String, '/camera/detections', 10)
        self.bridge  = CvBridge() if CV_BRIDGE_OK else None
        if self.pub_image and CV_BRIDGE_OK:
            self.img_pub = self.create_publisher(Image, '/camera/image_annotated', 5)
        else:
            self.img_pub = None
            if self.pub_image:
                self.get_logger().warn('cv_bridge not found — annotated image disabled')

        # ── Timer ────────────────────────────────────────────────────────────
        self.timer = self.create_timer(0.5 / self.pub_hz, self._detect_cb)

        self.get_logger().info(
            f'detector_node ready  cam={self.cam_idx}  '
            f'{self.img_w}x{self.img_h}  FOV={math.degrees(self.fov_h):.1f}°  '
            f'conf>={self.conf_thresh}  hz={self.pub_hz}'
        )

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _find_model(self, filename: str) -> str:
        """Search common locations for model files."""
        candidates = [
            os.path.join(os.path.dirname(__file__), '..', 'models', filename),
            os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'share',
                         'ab_object_detection', 'models', filename),
            os.path.expanduser(f'~/abros_ws/src/ab_object_detection/models/{filename}'),
        ]
        for c in candidates:
            c = os.path.normpath(c)
            if os.path.isfile(c):
                return c
        return filename  # return as-is; will fail with clear error later

    def _pixel_to_angle(self, px_col: float) -> float:
        """
        Convert image pixel column to horizontal angle (radians).
        Convention: centre = 0, left = positive, right = negative
        (matches LiDAR convention: CCW positive, 0 = forward)
        """
        norm = (px_col / self.img_w) - 0.5   # -0.5 .. +0.5  (right = +0.5)
        return -norm * self.fov_h              # right = negative angle

    # ── Main detection callback ───────────────────────────────────────────────

    def _detect_cb(self):
        ret, frame = self.cap.read()
        if not ret or frame is None:
            self.get_logger().warn('Camera read failed', throttle_duration_sec=5.0)
            return

        h, w = frame.shape[:2]

        blob = cv2.dnn.blobFromImage(
            cv2.resize(frame, (300, 300)),
            scalefactor=0.007843,
            size=(300, 300),
            mean=127.5
        )
        self.net.setInput(blob)
        raw = self.net.forward()   # shape (1, 1, N, 7)

        detections = []
        for i in range(raw.shape[2]):
            conf   = float(raw[0, 0, i, 2])
            if conf < self.conf_thresh:
                continue
            cls_id = int(raw[0, 0, i, 1])
            if cls_id < 0 or cls_id >= len(CLASSES):
                continue
            label = CLASSES[cls_id]
            if label not in RELEVANT_CLASSES:
                continue

            x1 = int(np.clip(raw[0, 0, i, 3] * w, 0, w - 1))
            y1 = int(np.clip(raw[0, 0, i, 4] * h, 0, h - 1))
            x2 = int(np.clip(raw[0, 0, i, 5] * w, 0, w - 1))
            y2 = int(np.clip(raw[0, 0, i, 6] * h, 0, h - 1))

            center_x_px  = (x1 + x2) / 2.0
            center_angle = self._pixel_to_angle(center_x_px)
            left_angle   = self._pixel_to_angle(float(x1))
            right_angle  = self._pixel_to_angle(float(x2))

            # Friendly label for TTS
            friendly = FRIENDLY_NAMES.get(label, label)

            detections.append({
                'label':            label,
                'friendly_label':   friendly,
                'confidence':       round(conf, 3),
                'bbox':             {'x1': x1, 'y1': y1, 'x2': x2, 'y2': y2},
                'center_x_px':      round(center_x_px, 1),
                'center_angle_rad': round(center_angle, 4),
                'left_angle_rad':   round(left_angle, 4),
                'right_angle_rad':  round(right_angle, 4),
            })

            if self.img_pub is not None:
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 2)
                cv2.putText(frame, f'{friendly} {conf:.2f}',
                            (x1, max(y1 - 6, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 2)

        # Publish detections JSON
        payload = String()
        payload.data = json.dumps({
            'timestamp':    time.time(),
            'image_width':  w,
            'image_height': h,
            'fov_h_rad':    round(self.fov_h, 4),
            'detections':   detections,
        })
        self.det_pub.publish(payload)

        # Publish annotated image (optional)
        if self.img_pub is not None and self.bridge is not None:
            try:
                self.img_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
            except Exception as e:
                self.get_logger().warn(f'Image publish failed: {e}', throttle_duration_sec=5.0)

    def destroy_node(self):
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    try:
        node = DetectorNode()
        rclpy.spin(node)
    except Exception as e:
        print(f'[detector_node] Fatal: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
