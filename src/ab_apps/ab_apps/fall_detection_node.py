#!/usr/bin/env python3
"""
fall_detection_node.py  (cane-optimised)
=========================================
Subscribes to  : imu/data          (sensor_msgs/Imu)
Publishes to   : /cane/notify      (std_msgs/String)

The notification_node handles all Pushover delivery — this node only detects
and publishes.

Two independent boolean conditions — either fires an alert:

  CONDITION A – Sustained tilt from vertical
      True 3-D tilt angle from upright  >  TILT_DEG_THRESH
      AND held continuously for          >= TILT_HOLD_MS milliseconds

      Tilt is the angle between the sensor Z-axis and world vertical:
          tilt = acos( cos(roll) * cos(pitch) )

      A dropped cane tilts sharply but typically comes to rest at ~90 °
      and there is no sustained "person on the floor" motion.  The hold
      timer is the key discriminator:
          - Cane dropped / leaned against wall  →  tilt immediate, but
            you will not be lying on the floor for 500 ms with it.
          - Person fallen                        →  device stays tilted
            well beyond the hold window.
      Tune TILT_HOLD_MS upward if you see false positives from the cane
      being set down for short periods.

  CONDITION B – Single-sample G-spike
      |a_total|  >  SPIKE_G_THRESH  (single IMU sample)
      Catches sudden hard impacts.  Default 5 g is above a normal cane
      tap on hard floor (~2–4 g) but well below a fall impact.

Parameters (set via --ros-args -p or a YAML launch file):

  tilt_deg       float  50.0    degrees from vertical → "fallen"
  tilt_hold_ms   float  500.0   ms device must stay tilted to confirm
  spike_g        float  5.0     g-force spike threshold (single sample)
  cooldown_s     float  15.0    min seconds between alerts
  device_name    str    "Cane"  appears in notification text
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

# ── Default thresholds ───────────────────────────────────────────────────────

DEFAULT_TILT_DEG      = 50.0    # ° from vertical
DEFAULT_TILT_HOLD_MS  = 500.0   # ms sustained tilt before alert
DEFAULT_SPIKE_G       = 5.0     # g instant-impact threshold
DEFAULT_COOLDOWN_S    = 15.0    # s between alerts

# ── Geometry helpers ─────────────────────────────────────────────────────────

def tilt_from_vertical(qx: float, qy: float, qz: float, qw: float) -> float:
    """
    True 3-D tilt angle (degrees) between sensor Z-axis and world vertical.

    Derived from the Madgwick quaternion without a full rotation matrix:

        roll  = atan2( 2(w·x + y·z),  1 - 2(x² + y²) )
        pitch = asin ( 2(w·y - z·x) )
        tilt  = acos ( cos(roll) · cos(pitch) )

    Returns 0 ° when perfectly upright, 90 ° horizontal, 180 ° inverted.
    """
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    cos_tilt = max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))
    return math.degrees(math.acos(cos_tilt))


def accel_magnitude_g(msg: Imu) -> float:
    """Total linear acceleration magnitude in g."""
    ax = msg.linear_acceleration.x / 9.80665
    ay = msg.linear_acceleration.y / 9.80665
    az = msg.linear_acceleration.z / 9.80665
    return math.sqrt(ax * ax + ay * ay + az * az)


# ── Tilt hold detector ───────────────────────────────────────────────────────

class TiltHoldDetector:
    """
    Fires once when tilt exceeds `thresh_deg` continuously for `hold_s` seconds.
    Resets only after the device returns below the threshold, preventing
    repeated alerts while the user is still on the floor.
    """

    def __init__(self, thresh_deg: float, hold_s: float):
        self.thresh      = thresh_deg
        self.hold        = hold_s
        self._tilt_start = None   # monotonic clock when tilt began
        self._fired      = False  # True while above threshold after alert

    def process(self, tilt_deg: float):
        """
        Returns (triggered: bool, tilt_deg: float, held_ms: float).
        triggered is True exactly once per fall event.
        """
        now = time.monotonic()

        if tilt_deg >= self.thresh:
            if self._fired:
                # already alerted for this tilt event — wait for recovery
                return False, tilt_deg, 0.0
            if self._tilt_start is None:
                self._tilt_start = now
            held = now - self._tilt_start
            if held >= self.hold:
                self._fired = True          # suppress until recovery
                return True, tilt_deg, held * 1000.0
        else:
            # Returned to upright — full reset
            self._tilt_start = None
            self._fired      = False

        return False, tilt_deg, 0.0


# ── ROS 2 node ────────────────────────────────────────────────────────────────

class FallDetectionNode(Node):

    def __init__(self):
        super().__init__("fall_detection_node")

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter("tilt_deg",     DEFAULT_TILT_DEG)
        self.declare_parameter("tilt_hold_ms", DEFAULT_TILT_HOLD_MS)
        self.declare_parameter("spike_g",      DEFAULT_SPIKE_G)
        self.declare_parameter("cooldown_s",   DEFAULT_COOLDOWN_S)
        self.declare_parameter("device_name",  "Cane")

        tilt_d   = float(self.get_parameter("tilt_deg").value)
        tilt_ms  = float(self.get_parameter("tilt_hold_ms").value)
        spike_g  = float(self.get_parameter("spike_g").value)
        cooldown = float(self.get_parameter("cooldown_s").value)
        self._device   = self.get_parameter("device_name").value
        self._cooldown = cooldown
        self._spike_g  = spike_g
        self._last_alert = -9999.0

        # ── Condition A detector ─────────────────────────────────────────
        self._tilt = TiltHoldDetector(
            thresh_deg = tilt_d,
            hold_s     = tilt_ms / 1000.0,
        )

        # ── Publisher → notification_node ────────────────────────────────
        self._notify_pub = self.create_publisher(String, "/cane/notify", 10)

        # ── Subscriber ───────────────────────────────────────────────────
        qos = QoSProfile(
            reliability = QoSReliabilityPolicy.BEST_EFFORT,
            history     = QoSHistoryPolicy.KEEP_LAST,
            depth       = 20,
        )
        self.create_subscription(Imu, "imu/data", self._imu_cb, qos)

        self.get_logger().info(
            f"Fall detection ready  |  "
            f"Condition A: tilt > {tilt_d:.0f}° for ≥ {tilt_ms:.0f} ms  |  "
            f"Condition B: G-spike > {spike_g:.1f} g  |  "
            f"cooldown {cooldown:.0f} s"
        )

    # ── IMU callback ──────────────────────────────────────────────────────

    def _imu_cb(self, msg: Imu):
        tilt = tilt_from_vertical(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

        # Condition A — sustained tilt
        triggered, tilt_deg, held_ms = self._tilt.process(tilt)
        if triggered:
            self._alert(
                f"⚠ Fall detected ({self._device}): "
                f"tilted {tilt_deg:.1f}° from vertical "
                f"for {held_ms:.0f} ms "
                f"(threshold {self._tilt.thresh:.0f}° / {self._tilt.hold*1000:.0f} ms)"
            )
            return  # don't double-alert on same sample

        # Condition B — instant G-spike
        g = accel_magnitude_g(msg)
        if g > self._spike_g:
            self._alert(
                f"⚠ Fall detected ({self._device}): "
                f"impact {g:.2f} g "
                f"(threshold {self._spike_g:.1f} g), "
                f"tilt at impact {tilt:.1f}°"
            )

    # ── Shared alert path ─────────────────────────────────────────────────

    def _alert(self, text: str):
        now = time.monotonic()
        if (now - self._last_alert) < self._cooldown:
            self.get_logger().warn(f"Suppressed (cooldown): {text}")
            return

        self._last_alert = now
        self.get_logger().error(text)

        msg = String()
        msg.data = text
        self._notify_pub.publish(msg)


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    rclpy.init()
    node = FallDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()