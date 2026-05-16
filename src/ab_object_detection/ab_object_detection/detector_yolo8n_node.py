#!/usr/bin/env python3
"""
detector_yolov8n_node.py
YOLOv8-nano detector — publishes /camera/detections in the same
JSON schema as the existing MobileNet-SSD detector node.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ultralytics import YOLO
import json, time, math

class YOLOv8nNode(Node):
    def __init__(self):
        super().__init__('detector_yolov8n_node')
        self.model  = YOLO('yolov8n.pt')   # downloads ~6MB on first run
        self.bridge = CvBridge()
        self.pub    = self.create_publisher(String, '/camera/detections', 10)
        self.sub    = self.create_subscription(
            Image, '/camera/image_raw', self.cb, 1)
        self.last_t  = 0.0
        self.INTERVAL = 1.0   # 1 Hz — same as MobileNet baseline
        self.FOV_H    = 1.0821  # radians — matches your camera, from earlier output
        self.img_w    = 640
        self.get_logger().info('YOLOv8n detector ready')

    def cb(self, msg):
        now = time.time()
        if now - self.last_t < self.INTERVAL:
            return
        self.last_t = now

        t0    = time.time()
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w  = frame.shape[:2]
        self.img_w = w

        results    = self.model(frame, verbose=False, conf=0.45, imgsz=320)[0]
        latency_ms = (time.time() - t0) * 1000

        detections = []
        for box in results.boxes:
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]
            cx_px = (x1 + x2) / 2.0

            # Convert pixel positions to angles — same math as your MobileNet node
            fov      = self.FOV_H
            center_a = (cx_px / w - 0.5) * fov
            left_a   = (x1    / w - 0.5) * fov
            right_a  = (x2    / w - 0.5) * fov

            detections.append({
                'label':           self.model.names[int(box.cls)],
                'friendly_label':  self.model.names[int(box.cls)],
                'confidence':      float(box.conf),
                'center_angle_rad': center_a,
                'left_angle_rad':   left_a,
                'right_angle_rad':  right_a,
                'latency_ms':       latency_ms,
            })

        payload = json.dumps({
            'timestamp':   now,
            'image_width': w,
            'image_height': h,
            'fov_h_rad':   fov,
            'detections':  detections,
        })
        self.pub.publish(String(data=payload))
        if detections:
            self.get_logger().info(
                f'YOLOv8n: {len(detections)} detections '
                f'in {latency_ms:.0f}ms — '
                f'{[d["label"] for d in detections]}')

def main():
    rclpy.init()
    rclpy.spin(YOLOv8nNode())

if __name__ == '__main__':
    main()