#!/usr/bin/env python3
"""
fall_detection_node.py  (cane-optimised — accel-based tilt, no Madgwick dependency)
=====================================================================================
Subscribes to : imu/data        (sensor_msgs/Imu)
Publishes to  : /cane/notify    (std_msgs/String)  → picked up by notification_node

Two independent boolean conditions — either fires the alert:

  CONDITION A – Sustained tilt from vertical (accelerometer-based)
  ----------------------------------------------------------------
  Tilt is derived directly from the raw accelerometer, NOT from the
  Madgwick quaternion.  At rest the accelerometer measures the gravity
  vector, so:

      tilt = acos( az / |a| )

  where az is the Z-axis acceleration (pointing up when upright) and
  |a| = sqrt(ax²+ay²+az²).

  This completely bypasses the Madgwick filter — no drift, no sign-error
  bugs, just physics.  The trade-off is it's only valid when the device
  is not accelerating, which is exactly the post-fall condition we care
  about.

  The hold timer (default 500 ms) distinguishes a fallen person
  (device stays tilted) from a dropped/leaned cane (brief transient).

  CONDITION B – Single-sample G-spike
  -------------------------------------
  |a_total| > SPIKE_G_THRESH in one sample.
  Default 5 g is well above normal cane tap (~2–4 g).

Parameters (--ros-args -p  or YAML launch):
  tilt_deg       float  50.0    degrees from vertical → "fallen"
  tilt_hold_ms   float  500.0   ms device must stay tilted
  spike_g        float  5.0     g-force spike threshold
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

DEFAULT_TILT_DEG      = 50.0
DEFAULT_TILT_HOLD_MS  = 500.0
DEFAULT_SPIKE_G       = 5.0
DEFAULT_COOLDOWN_S    = 15.0

# ── Geometry helpers ─────────────────────────────────────────────────────────

def tilt_from_accel(ax: float, ay: float, az: float) -> float:
    """
    True 3-D tilt angle (degrees) from vertical using raw accelerometer.

    At rest, the accelerometer measures gravity (pointing down in world frame,
    but read as +Z when sensor is upright).  The angle between the sensor
    Z-axis and the gravity vector is:

        tilt = acos( az / |a| )

    Returns 0° when upright, 90° when horizontal, 180° when inverted.
    Safe against zero-magnitude (returns 0° if sensor reads nothing).
    """
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 0.5:          # sensor not reading — ignore
        return 0.0
    cos_tilt = az / norm
    cos_tilt = max(-1.0, min(1.0, cos_tilt))   # clamp floating-point drift
    return math.degrees(math.acos(cos_tilt))


def accel_magnitude_g(ax: float, ay: float, az: float) -> float:
    """Total linear acceleration magnitude in g."""
    ax_g = ax / 9.80665
    ay_g = ay / 9.80665
    az_g = az / 9.80665
    return math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g)


# ── Tilt hold detector ───────────────────────────────────────────────────────

class TiltHoldDetector:
    """
    Fires once when tilt exceeds `thresh_deg` continuously for `hold_s` seconds.
    Resets only after the device returns below the threshold — prevents
    repeated alerts while the user is still on the floor.
    """

    def __init__(self, thresh_deg: float, hold_s: float):
        self.thresh      = thresh_deg
        self.hold        = hold_s
        self._tilt_start = None
        self._fired      = False

    def process(self, tilt_deg: float):
        """
        Returns (triggered: bool, tilt_deg: float, held_ms: float).
        triggered is True exactly once per fall event.
        """
        now = time.monotonic()

        if tilt_deg >= self.thresh:
            if self._fired:
                return False, tilt_deg, 0.0
            if self._tilt_start is None:
                self._tilt_start = now
            held = now - self._tilt_start
            if held >= self.hold:
                self._fired = True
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

        self._tilt = TiltHoldDetector(
            thresh_deg = tilt_d,
            hold_s     = tilt_ms / 1000.0,
        )

        self._notify_pub = self.create_publisher(String, "/cane/notify", 10)

        qos = QoSProfile(
            reliability = QoSReliabilityPolicy.BEST_EFFORT,
            history     = QoSHistoryPolicy.KEEP_LAST,
            depth       = 20,
        )
        self.create_subscription(Imu, "imu/data", self._imu_cb, qos)

        self.get_logger().info(
            f"Fall detection ready  |  "
            f"Condition A: accel-tilt > {tilt_d:.0f}° for ≥ {tilt_ms:.0f} ms  |  "
            f"Condition B: G-spike > {spike_g:.1f} g  |  "
            f"cooldown {cooldown:.0f} s  |  "
            f"NOTE: tilt uses raw accelerometer — no Madgwick dependency"
        )

    def _imu_cb(self, msg: Imu):
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z

        # ── Condition A: sustained tilt via accelerometer ──
        tilt = tilt_from_accel(ax, ay, az)
        triggered, tilt_deg, held_ms = self._tilt.process(tilt)
        if triggered:
            self._alert(
                f"⚠ Fall detected ({self._device}): "
                f"tilted {tilt_deg:.1f}° from vertical "
                f"for {held_ms:.0f} ms "
                f"(threshold {self._tilt.thresh:.0f}° / {self._tilt.hold*1000:.0f} ms)"
            )
            return

        # ── Condition B: instant G-spike ──
        g = accel_magnitude_g(ax, ay, az)
        if g > self._spike_g:
            self._alert(
                f"⚠ Fall detected ({self._device}): "
                f"impact {g:.2f} g "
                f"(threshold {self._spike_g:.1f} g), "
                f"tilt at impact {tilt:.1f}°"
            )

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