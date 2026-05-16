#!/usr/bin/env python3
"""
ab_fusion/fuser_node_v2.py

LiDAR + Camera fusion node — v2 (TXSEF demo build)

Changes from v1:
  - Pose source: TF lookup (map → base_footprint) FIRST, /amcl_pose as fallback.
    v1 only subscribed to /amcl_pose, which AMCL publishes.  SLAM Toolbox does
    NOT publish /amcl_pose — it only broadcasts the map→odom TF.  Without this
    fix, has_pose stays False forever during SLAM mode and every object is placed
    at robot-frame coords (0,0) in the map instead of the real map position.
  - TF lookup runs in the publish timer (2 Hz) — cheap and sufficient.
  - /amcl_pose subscription kept as a secondary update so the node also works
    in the normal AMCL+map workflow (nav2.launch.py) without changes.

Algorithm (unchanged from v1):
  For each camera detection (label + horizontal angular span from detector_node):
    1. Find all LiDAR scan points inside the detection's angular window.
    2. Take the lower-quartile range → closest real surface = the object.
    3. Convert (range, angle) → robot-frame XY → map-frame XY via current pose.
    4. EMA-smooth repeated detections, expire stale ones.
  Publish registry as JSON on /detected_objects and RViz MarkerArray on /object_markers.

Topics subscribed:
  /scan                 sensor_msgs/LaserScan
  /camera/detections    std_msgs/String   (JSON from detector_node)
  /amcl_pose            geometry_msgs/PoseWithCovarianceStamped  (optional / AMCL mode)

Topics published:
  /detected_objects     std_msgs/String   (JSON registry)
  /object_markers       visualization_msgs/MarkerArray
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration

# TF2
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException


# ── Utilities ─────────────────────────────────────────────────────────────────

def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny, cosy)


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ── Node ──────────────────────────────────────────────────────────────────────

class FuserNodeV2(Node):
    def __init__(self):
        super().__init__('fuser_node')

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter('stale_sec',               5.0)
        self.declare_parameter('publish_hz',              2.0)
        self.declare_parameter('lidar_angle_offset_deg',  0.0)
        self.declare_parameter('min_detection_range',     0.20)
        self.declare_parameter('max_detection_range',     6.0)
        self.declare_parameter('angle_expand_deg',        4.0)
        self.declare_parameter('ema_alpha',               0.35)
        self.declare_parameter('marker_lifetime_sec',     4.0)
        # Frames used for TF pose lookup
        self.declare_parameter('map_frame',               'map')
        self.declare_parameter('base_frame',              'base_footprint')

        self.stale_sec    = float(self.get_parameter('stale_sec').value)
        self.pub_hz       = float(self.get_parameter('publish_hz').value)
        self.lidar_offset = math.radians(float(self.get_parameter('lidar_angle_offset_deg').value))
        self.min_range    = float(self.get_parameter('min_detection_range').value)
        self.max_range    = float(self.get_parameter('max_detection_range').value)
        self.angle_expand = math.radians(float(self.get_parameter('angle_expand_deg').value))
        self.ema_alpha    = float(self.get_parameter('ema_alpha').value)
        self.marker_life  = float(self.get_parameter('marker_lifetime_sec').value)
        self.map_frame    = str(self.get_parameter('map_frame').value)
        self.base_frame   = str(self.get_parameter('base_frame').value)

        # ── State ────────────────────────────────────────────────────────────
        self.latest_scan: LaserScan = None
        self.robot_x:    float = 0.0
        self.robot_y:    float = 0.0
        self.robot_yaw:  float = 0.0
        self.has_pose:   bool  = False
        self.registry:   dict  = {}

        # ── TF2 listener (primary pose source — works with SLAM + AMCL) ─────
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ── QoS ─────────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )

        # ── Subscribers ──────────────────────────────────────────────────────
        self.create_subscription(LaserScan, '/scan', self._cb_scan, sensor_qos)
        self.create_subscription(String, '/camera/detections', self._cb_detections, 10)
        # /amcl_pose kept as secondary — if AMCL is running it updates pose too
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._cb_amcl_pose, 10
        )

        # ── Publishers ───────────────────────────────────────────────────────
        self.obj_pub    = self.create_publisher(String,      '/detected_objects', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/object_markers',   10)

        # ── Timer ────────────────────────────────────────────────────────────
        self.timer = self.create_timer(1.0 / self.pub_hz, self._publish_cb)

        self.get_logger().info(
            f'fuser_node_v2 ready  '
            f'pose=TF({self.map_frame}→{self.base_frame})+amcl_fallback  '
            f'stale={self.stale_sec}s  range=[{self.min_range},{self.max_range}]m  '
            f'expand=±{math.degrees(self.angle_expand):.1f}°  hz={self.pub_hz}'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def _cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        """Secondary pose update — used when AMCL is running (nav2.launch.py mode)."""
        p = msg.pose.pose
        self.robot_x   = p.position.x
        self.robot_y   = p.position.y
        self.robot_yaw = quat_to_yaw(
            p.orientation.x, p.orientation.y,
            p.orientation.z, p.orientation.w
        )
        self.has_pose = True

    def _update_pose_from_tf(self):
        """
        Primary pose update — lookup map → base_footprint via TF2.
        This works with SLAM Toolbox (which only broadcasts TF, no /amcl_pose).
        Called in the publish timer so it runs at 2 Hz — plenty for object tracking.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),          # latest available
                timeout=rclpy.duration.Duration(seconds=0.05)
            )
            t = tf.transform.translation
            r = tf.transform.rotation
            self.robot_x   = t.x
            self.robot_y   = t.y
            self.robot_yaw = quat_to_yaw(r.x, r.y, r.z, r.w)
            self.has_pose  = True
        except (LookupException, ConnectivityException, ExtrapolationException):
            # TF not yet available — has_pose may still be True from /amcl_pose
            pass

    def _cb_detections(self, msg: String):
        if self.latest_scan is None:
            return
        try:
            data = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'Detection JSON parse error: {e}')
            return
        self._fuse(data)

    # ── Fusion core (identical logic to v1) ───────────────────────────────────

    def _lidar_range_for_angle(self, center_angle: float, half_width: float):
        scan = self.latest_scan
        lo   = normalize_angle(center_angle - half_width)
        hi   = normalize_angle(center_angle + half_width)

        valid = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < self.min_range or r > self.max_range:
                continue
            raw   = scan.angle_min + i * scan.angle_increment + self.lidar_offset
            angle = normalize_angle(raw)
            if lo <= hi:
                in_range = lo <= angle <= hi
            else:
                in_range = angle >= lo or angle <= hi
            if in_range:
                valid.append(r)

        if not valid:
            return None
        valid.sort()
        n_points = len(valid)
        distance = valid[max(0, len(valid) // 4)]
        return distance, n_points   # lower-quartile

    def _fuse(self, data: dict):
        detections  = data.get('detections', [])
        now         = time.time()
        seen_labels: dict = {}

        for det in detections:
            label        = det.get('label', 'unknown')
            friendly     = det.get('friendly_label', label)
            confidence   = det.get('confidence', 0.0)
            center_angle = float(det.get('center_angle_rad', 0.0))
            left_angle   = float(det.get('left_angle_rad', center_angle))
            right_angle  = float(det.get('right_angle_rad', center_angle))

            bbox_half  = abs(left_angle - right_angle) / 2.0
            half_width = bbox_half + self.angle_expand

            distance, n_points = self._lidar_range_for_angle(center_angle, half_width)
            if distance is None:
                self.get_logger().debug(
                    f'No LiDAR match for {label} at {math.degrees(center_angle):.1f}°',
                    throttle_duration_sec=2.0
                )
                continue

            # Robot-frame position
            obj_rx = distance * math.cos(center_angle)
            obj_ry = distance * math.sin(center_angle)

            # Map-frame position
            if self.has_pose:
                cy    = math.cos(self.robot_yaw)
                sy    = math.sin(self.robot_yaw)
                map_x = self.robot_x + cy * obj_rx - sy * obj_ry
                map_y = self.robot_y + sy * obj_rx + cy * obj_ry
            else:
                # No pose yet — use robot-frame as fallback (objects at map origin)
                map_x = obj_rx
                map_y = obj_ry

            # Unique key: chair, chair_1, chair_2 …
            count = seen_labels.get(label, 0)
            key   = label if count == 0 else f'{label}_{count}'
            seen_labels[label] = count + 1

            # EMA smooth
            if key in self.registry:
                old      = self.registry[key]
                a        = self.ema_alpha
                map_x    = a * map_x    + (1 - a) * old['map_x']
                map_y    = a * map_y    + (1 - a) * old['map_y']
                distance = a * distance + (1 - a) * old['distance']

            self.registry[key] = {
                'label':         label,
                'friendly_label': friendly,
                'key':            key,
                'distance':       round(distance, 2),
                'angle_deg':      round(math.degrees(center_angle), 1),
                'map_x':          round(map_x, 3),
                'map_y':          round(map_y, 3),
                'n_points':       n_points, 
                'confidence':     round(confidence, 3),
                'last_seen':      now,
            }

        # Expire stale
        stale = [k for k, v in self.registry.items()
                 if now - v['last_seen'] > self.stale_sec]
        for k in stale:
            del self.registry[k]

    # ── Publish cycle ─────────────────────────────────────────────────────────

    def _publish_cb(self):
        # 1. Update pose from TF (primary source — works with SLAM + AMCL)
        self._update_pose_from_tf()

        # 2. Expire stale objects
        now   = time.time()
        stale = [k for k, v in self.registry.items()
                 if now - v['last_seen'] > self.stale_sec]
        for k in stale:
            del self.registry[k]

        # 3. Publish JSON
        payload = String()
        payload.data = json.dumps({
            'timestamp':  now,
            'pose_source': 'tf' if self.has_pose else 'none',
            'robot_pose': {
                'x':       round(self.robot_x, 3),
                'y':       round(self.robot_y, 3),
                'yaw_deg': round(math.degrees(self.robot_yaw), 1),
            },
            'objects': list(self.registry.values()),
        })
        self.obj_pub.publish(payload)

        # 4. RViz markers
        self._publish_markers()

    def _publish_markers(self):
        arr   = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        lt    = Duration()
        lt.sec = int(self.marker_life)

        for idx, obj in enumerate(self.registry.values()):
            # Cylinder
            m = Marker()
            m.header.stamp    = stamp
            m.header.frame_id = 'map'
            m.ns              = 'fused_objects'
            m.id              = idx
            m.type            = Marker.CYLINDER
            m.action          = Marker.ADD
            m.pose.position.x = obj['map_x']
            m.pose.position.y = obj['map_y']
            m.pose.position.z = 0.5
            m.pose.orientation.w = 1.0
            m.scale.x = 0.25
            m.scale.y = 0.25
            m.scale.z = 1.0
            m.color.a = 0.65
            m.color.r = 0.15
            m.color.g = 0.85
            m.color.b = 0.30
            m.lifetime = lt
            arr.markers.append(m)

            # Text label
            t = Marker()
            t.header.stamp    = stamp
            t.header.frame_id = 'map'
            t.ns              = 'fused_labels'
            t.id              = idx + 1000
            t.type            = Marker.TEXT_VIEW_FACING
            t.action          = Marker.ADD
            t.pose.position.x = obj['map_x']
            t.pose.position.y = obj['map_y']
            t.pose.position.z = 1.25
            t.pose.orientation.w = 1.0
            t.scale.z = 0.18
            t.color.a = 1.0
            t.color.r = 1.0
            t.color.g = 1.0
            t.color.b = 1.0
            t.text    = f"{obj['friendly_label']}\n{obj['distance']:.1f} m"
            t.lifetime = lt
            arr.markers.append(t)

        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    try:
        node = FuserNodeV2()
        rclpy.spin(node)
    except Exception as e:
        print(f'[fuser_node_v2] Fatal: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()