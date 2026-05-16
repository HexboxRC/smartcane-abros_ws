import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu

import board, busio, time
from adafruit_bno08x.i2c import BNO08X_I2C
from adafruit_bno08x import (
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ACCELEROMETER,
)

class IMUBNO085Node(Node):
    def __init__(self):
        super().__init__("imu_bno085_node")

        # Parameters
        self.declare_parameter("rate_hz", 50)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("address", 0x4B)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.addr = int(self.get_parameter("address").value)
        self.dt = 1.0 / max(self.rate_hz, 1.0)

        # I2C + sensor init
        i2c = busio.I2C(board.SCL, board.SDA)
        self.bno = BNO08X_I2C(i2c, address=self.addr)

        # Enable features (no keyword args)
        self.bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
        self.bno.enable_feature(BNO_REPORT_GYROSCOPE)
        self.bno.enable_feature(BNO_REPORT_ACCELEROMETER)

        # Set report intervals manually (microseconds)
        period_us = int(1e6 / self.rate_hz)
        try:
            self.bno.set_feature_command(BNO_REPORT_ROTATION_VECTOR, period_us)
            self.bno.set_feature_command(BNO_REPORT_GYROSCOPE, period_us)
            self.bno.set_feature_command(BNO_REPORT_ACCELEROMETER, period_us)
        except Exception:
            self.get_logger().warn("set_feature_command not supported on this firmware")

        # Publisher
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.pub = self.create_publisher(Imu, "imu/data", qos)

        # Timer
        self.timer = self.create_timer(self.dt, self._tick)
        self.get_logger().info(f"BNO085 initialized @ {self.rate_hz:.1f} Hz (addr=0x{self.addr:02X})")

    def _tick(self):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        try:
            # Orientation quaternion (w, x, y, z)
            quat = self.bno.quaternion
            if quat:
                w, x, y, z = quat
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = x, y, z, w
                msg.orientation_covariance = [0.02, 0, 0, 0, 0.02, 0, 0, 0, 0.05]
            else:
                msg.orientation_covariance[0] = -1.0
        except Exception as e:
            msg.orientation_covariance[0] = -1.0
            self._warn_throttled(f"Quaternion read error: {e}")

        try:
            gx, gy, gz = self.bno.gyro
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx, gy, gz
        except Exception:
            msg.angular_velocity_covariance[0] = -1.0

        try:
            ax, ay, az = self.bno.acceleration
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax, ay, az
        except Exception:
            msg.linear_acceleration_covariance[0] = -1.0

        self.pub.publish(msg)

    def _warn_throttled(self, text, period_s=2.0):
        now = time.monotonic()
        if not hasattr(self, "_last_warn") or (now - self._last_warn) > period_s:
            self.get_logger().warn(text)
            self._last_warn = now


def main():
    rclpy.init()
    node = IMUBNO085Node()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
