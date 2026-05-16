#!/usr/bin/env python3
import math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Range

class CmdVelGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_gate')
        # Params
        self.declare_parameter('in_topic',  'cmd_vel')
        self.declare_parameter('out_topic', 'cmd_vel_safe')
        self.declare_parameter('lidar_topic', '/scan')
        self.declare_parameter('range_topic', '/ultrasonic/front')
        self.declare_parameter('fov_deg', 60.0)         # +/- 30 deg forward cone
        self.declare_parameter('lidar_stop_m', 0.5)
        self.declare_parameter('us_stop_m', 0.50)
        self.declare_parameter('hold_s', 0.2)          # hold stop briefly (hysteresis)

        self.in_topic  = self.get_parameter('in_topic').value
        self.out_topic = self.get_parameter('out_topic').value
        self.fov = math.radians(float(self.get_parameter('fov_deg').value))
        self.lidar_stop = float(self.get_parameter('lidar_stop_m').value)
        self.us_stop    = float(self.get_parameter('us_stop_m').value)
        self.hold_s     = float(self.get_parameter('hold_s').value)

        self.last_block_t = 0.0
        self.scan = None
        self.us_val = None

        self.sub_cmd  = self.create_subscription(Twist, self.in_topic, self.on_cmd, 10)
        self.sub_scan = self.create_subscription(LaserScan, self.get_parameter('lidar_topic').value, self.on_scan, 10)
        self.sub_us   = self.create_subscription(Range, self.get_parameter('range_topic').value, self.on_us, 10)
        self.pub      = self.create_publisher(Twist, self.out_topic, 10)
        self.get_logger().info(f"cmd_vel_gate: {self.in_topic} -> {self.out_topic}")

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    def on_us(self, msg: Range):
        self.us_val = msg.range

    def on_cmd(self, msg: Twist):
        block = self._obstacle_ahead()
        out = Twist()
        out.linear = msg.linear
        out.angular = msg.angular
        if block and msg.linear.x > 0.0:
            out.linear.x = 0.0
        self.pub.publish(out)

    def _obstacle_ahead(self) -> bool:
        now = time.monotonic()
        # ultrasonic quick check
        if self.us_val is not None and 0.0 < self.us_val < self.us_stop:
            self.last_block_t = now
            return True
        # lidar cone min
        if self.scan:
            s = self.scan
            # forward is angle 0 relative to base_link in many drivers; if 180, adjust here
            half = self.fov/2.0
            a0 = max(0, int(( -half - s.angle_min)/s.angle_increment))
            a1 = min(len(s.ranges)-1, int(( +half - s.angle_min)/s.angle_increment))
            window = [r for r in s.ranges[a0:a1] if math.isfinite(r)]
            if window and min(window) < self.lidar_stop:
                self.last_block_t = now
                return True
        # small hold to avoid chattering
        return (now - self.last_block_t) < self.hold_s

def main():
    rclpy.init()
    rclpy.spin(CmdVelGate())
    rclpy.shutdown()
