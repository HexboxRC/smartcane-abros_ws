#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from motoron import MotoronI2C

def clamp(v, lo, hi):
    return max(min(v, hi), lo)

class MotorTelNode(Node):
    """
    Teleop-only mecanum drive with /cmd_vel (from teleop_twist_keyboard).
    - No joystick
    - No ultrasonic
    - No motion gating
    - LiDAR: log farthest distance in the front sector (optionally flipped).
    """

    def __init__(self):
        super().__init__('motor_tel_node')

        # -------- Parameters --------
        self.declare_parameter('max_speed', 200)        # Motoron speed units (±200)
        self.declare_parameter('linear_scale', 200.0)   # 1.0 m/s -> 200 units
        self.declare_parameter('lateral_scale', 200.0)  # 1.0 m/s -> 200 units
        self.declare_parameter('rot_scale', 150.0)      # 1.0 rad/s -> 150 units

        self.declare_parameter('invert_forward_for_cmdvel', True)  # fix “i” key direction
        self.declare_parameter('command_timeout_sec', 0.6)          # stop if no cmd_vel recent

        # LiDAR logging only (front sector)
        # Choose front sector in degrees. Defaults to ±20° around forward.
        self.declare_parameter('lidar_forward_start_deg', -20.0)
        self.declare_parameter('lidar_forward_end_deg',   20.0)
        self.declare_parameter('lidar_flipped', False)    # set True if sensor is mounted reversed

        # -------- Hardware --------
        self.motoron1 = MotoronI2C(address=0x10)
        self.motoron2 = MotoronI2C(address=0x0F)
        self.motoron1.clear_reset_flag()
        self.motoron2.clear_reset_flag()

        # -------- State --------
        self.max_speed = int(self.get_parameter('max_speed').value)
        self.linear_scale = float(self.get_parameter('linear_scale').value)
        self.lateral_scale = float(self.get_parameter('lateral_scale').value)
        self.rot_scale = float(self.get_parameter('rot_scale').value)
        self.invert_forward = bool(self.get_parameter('invert_forward_for_cmdvel').value)
        self.timeout = float(self.get_parameter('command_timeout_sec').value)

        self.lidar_start_deg = float(self.get_parameter('lidar_forward_start_deg').value)
        self.lidar_end_deg   = float(self.get_parameter('lidar_forward_end_deg').value)
        self.lidar_flipped   = bool(self.get_parameter('lidar_flipped').value)

        # last command (x,y,rot) in “motor units”
        self._last_cmd = (0.0, 0.0, 0.0)
        self._last_stamp = self.get_clock().now()

        # -------- Subscriptions --------
        self.create_subscription(Twist, '/cmd_vel', self.cmdvel_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_cb, 10)

        # 50 Hz control loop & timeout stop
        self.timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info('motor_tel_node initialized (teleop-only, LiDAR logging)')

    # ---------------- LiDAR logging ----------------
    def _normalize_angle(self, a):
        while a > math.pi:  a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
        return a

    def lidar_cb(self, msg: LaserScan):
        # Front window in radians, optionally flipped by +pi if sensor is reversed
        start = math.radians(self.lidar_start_deg)
        end   = math.radians(self.lidar_end_deg)
        if self.lidar_flipped:
            start = self._normalize_angle(start + math.pi)
            end   = self._normalize_angle(end   + math.pi)

        # Map angles to indices (handle wrap-around)
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        n = len(msg.ranges)

        def idx_for_angle(a):
            return int((a - angle_min) / angle_inc)

        i_start = idx_for_angle(start)
        i_end   = idx_for_angle(end)
        i_start = max(0, min(n - 1, i_start))
        i_end   = max(0, min(n - 1, i_end))

        indices = []
        if i_start <= i_end:
            indices = range(i_start, i_end + 1)
        else:
            # wrapped window
            indices = list(range(i_start, n)) + list(range(0, i_end + 1))

        vals = []
        for i in indices:
            d = msg.ranges[i]
            if d is not None and d == d and d != float('inf'):
                vals.append(d)

        if vals:
            farthest = max(vals)   # <— farthest point in the front sector
            self.get_logger().info(f'[LiDAR] front sector farthest: {farthest:.2f} m (count={len(vals)})')
        else:
            self.get_logger().info('[LiDAR] front sector: no valid returns')

    # ---------------- Teleop /cmd_vel ----------------
    def cmdvel_cb(self, msg: Twist):
        # teleop_twist_keyboard: forward “i” -> linear.x > 0
        lin_x = float(msg.linear.x)   # forward/back
        lin_y = float(msg.linear.y)   # strafe
        ang_z = float(msg.angular.z)  # yaw

        y = (-lin_x if self.invert_forward else lin_x) * self.linear_scale
        x = lin_y * self.lateral_scale
        rot = ang_z * self.rot_scale

        self._last_cmd = (x, y, rot)
        self._last_stamp = self.get_clock().now()

    # ---------------- Control loop ----------------
    def control_loop(self):
        # Stop if command is stale
        dt = (self.get_clock().now() - self._last_stamp).nanoseconds / 1e9
        if dt > self.timeout:
            x = y = rot = 0.0
        else:
            x, y, rot = self._last_cmd

        # Mecanum mix (FL, FR, BR, BL)
        m1 = int(-x - y - rot)   # Front Left
        m2 = int( x - y + rot)   # Front Right
        m3 = int( x + y - rot)   # Back Right
        m4 = int(-x + y + rot)   # Back Left

        m1 = clamp(m1, -self.max_speed, self.max_speed)
        m2 = clamp(m2, -self.max_speed, self.max_speed)
        m3 = clamp(m3, -self.max_speed, self.max_speed)
        m4 = clamp(m4, -self.max_speed, self.max_speed)

        self.motoron1.set_speed(1, m1)
        self.motoron1.set_speed(2, m2)
        self.motoron2.set_speed(1, m3)
        self.motoron2.set_speed(2, m4)

    # ---------------- Shutdown ----------------
    def destroy_node(self):
        try:
            self.motoron1.set_speed(1, 0)
            self.motoron1.set_speed(2, 0)
            self.motoron2.set_speed(1, 0)
            self.motoron2.set_speed(2, 0)
        finally:
            super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = MotorTelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
